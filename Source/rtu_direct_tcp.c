/**
 * @file rtu_direct_tcp.c
 * @brief RTU<->DRIVE 独立TCP通道（参考借用断面工程实现）
 *
 * 与WEB的TCP通道完全独立：独立socket、独立端口、独立线程、独立KFIFO。
 * 帧格式：4字节网络序长度 + 内部通信完整帧（INNER_COMMUNICATION 头+数据+尾）。
 *
 * RTU_DEVICE  : TCP服务端(监听 RTU_TCP_PORT) + 接收线程 + KFIFO
 * DRIVE_DEVICE: TCP客户端(连接 RTU_TCP_IP:RTU_TCP_PORT) + 发送函数 + 接收线程 + KFIFO
 *
 * 配置项(tyls.conf):
 *   RTU_TCP_PORT = 5002          RTU 监听端口（RTU/DRIVE 两侧都要配置,缺省 5002）
 *   RTU_TCP_IP   = 192.168.0.232 DRIVE 侧配置,指 RTU 的 IP
 *
 * 串口(ZigBee_down / ZigBee_up) 仍保留：TCP 不可用时 send_queue 自动回落到串口。
 */

#include "Common.h"
#include "WebSeriver.h"
#include "log.h"
#include "send_queue.h"
#include "zigbee_Data_proc.h"
#include "ringfifo.h"
#include <string.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <dirent.h>
#include <signal.h>
#include <sys/types.h>
#include <sys/time.h>
#include <errno.h>
#include <netinet/tcp.h>

#define RTU_DIRECT_BUF_SIZE  8192
#define RTU_DIRECT_FIFO_SIZE 65536
#define RTU_DIRECT_DEF_PORT  5002

#if defined(RTU_DEVICE) || defined(DRIVE_DEVICE)
/* ===== 半开连接防护参数 ===== */
#define RTU_DIRECT_KEEPIDLE_S        10      /* 空闲多久开始探测(秒) */
#define RTU_DIRECT_KEEPINTVL_S       3       /* 探测间隔(秒) */
#define RTU_DIRECT_KEEPCNT           3       /* 探测失败次数 */
#define RTU_DIRECT_USER_TIMEOUT_MS   10000   /* 未确认数据最长保留(毫秒),TCP_USER_TIMEOUT */
#define RTU_DIRECT_RECV_TIMEOUT_S    1       /* recv 超时(秒),用于周期性检查存活 */
#define RTU_DIRECT_HB_INTERVAL_MS    5000    /* 应用层心跳间隔(毫秒) */
#define RTU_DIRECT_PEER_SILENCE_MS   15000   /* 对端静默超过该值判定断链(毫秒) */
#define RTU_DIRECT_HDR_DEADLINE_MS   10000   /* 读长度头的总超时 */
#define RTU_DIRECT_BODY_DEADLINE_MS  15000   /* 读帧体的总超时 */

/* 应用层心跳帧（4字节长度+4字节magic,接收端拦截,不进业务FIFO） */
static const uint8_t RTU_DIRECT_HB_MAGIC[4] = { 0xA5, 0x5A, 0x01, 0x7E };

static uint64_t rtu_direct_now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)(tv.tv_usec / 1000);
}

/**
 * @brief 统一设置链路存活相关选项（keepalive + 用户超时 + 收发超时）
 */
static void rtu_direct_tune_socket(int fd, const char *who)
{
    int on = 1;
    int idle = RTU_DIRECT_KEEPIDLE_S;
    int intvl = RTU_DIRECT_KEEPINTVL_S;
    int cnt = RTU_DIRECT_KEEPCNT;
    struct timeval tv;

    tv.tv_sec = RTU_DIRECT_RECV_TIMEOUT_S;
    tv.tv_usec = 0;

    setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
#ifdef TCP_USER_TIMEOUT
    {
        unsigned int uto = RTU_DIRECT_USER_TIMEOUT_MS;
        if (setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &uto, sizeof(uto)) != 0)
            LOG(LOG_WARNING, "%s: set TCP_USER_TIMEOUT failed: %s", who, strerror(errno));
    }
#endif
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    LOG(LOG_INFO, "%s: keepalive %d/%d/%d, user_timeout %dms, rcv/snd timeout %ds",
        who, idle, intvl, cnt, RTU_DIRECT_USER_TIMEOUT_MS, RTU_DIRECT_RECV_TIMEOUT_S);
}

/**
 * @brief 读满 len 字节；返回 len=成功 0=对端关闭 -1=超时/错误
 */
static int rtu_direct_recv_exact(int fd, uint8_t *buf, int len, int deadline_ms)
{
    int got = 0;
    uint64_t start = rtu_direct_now_ms();

    while (got < len)
    {
        ssize_t r = recv(fd, buf + got, (size_t)(len - got), 0);

        if (r > 0) { got += (int)r; continue; }
        if (r == 0) return 0;
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
        {
            if ((int)(rtu_direct_now_ms() - start) > deadline_ms) return -1;
            continue;
        }
        return -1;
    }
    return len;
}

/* 只在 RTU/DRIVE 侧使用：CAR/FISH 版本不编译,避免未使用函数告警 */
#if defined(RTU_DEVICE) || defined(DRIVE_DEVICE)
/**
 * @brief 毫秒级休眠
 * usleep 在部分工具链(如新版 glibc + -std=c11 + _POSIX_C_SOURCE=200809L)下不声明,
 * 这里统一用 POSIX 的 nanosleep,保证各工具链都不产生隐式声明告警。
 */
static void rtu_direct_sleep_ms(unsigned int ms)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000U);
    ts.tv_nsec = (long)(ms % 1000U) * 1000000L;
    nanosleep(&ts, NULL);
}

/**
 * @brief 带 4 字节长度前缀发送一帧（内部通信完整帧）
 * 使用 MSG_NOSIGNAL,避免对端断开时 SIGPIPE 杀死进程；处理短写。
 * @return 成功返回发送的数据字节数(len),失败返回 -1
 */
static int rtu_direct_write_frame(int fd, const void *data, int len)
{
    if (fd <= 0 || data == NULL || len <= 0) return -1;

    uint32_t net_len = htonl((uint32_t)len);
    if (send(fd, &net_len, sizeof(net_len), MSG_NOSIGNAL) != (ssize_t)sizeof(net_len))
        return -1;

    const uint8_t *p = (const uint8_t *)data;
    int left = len;
    while (left > 0)
    {
        ssize_t n = send(fd, p, (size_t)left, MSG_NOSIGNAL);
        if (n <= 0) return -1;
        p += n;
        left -= (int)n;
    }
    return len;
}
#endif /* RTU_DEVICE || DRIVE_DEVICE */

#endif

/* ============================
 *  RTU侧
 * ============================ */
#ifdef RTU_DEVICE
static int g_rtu_server_fd = -1;          // 监听socket
static int g_rtu_client_fd = -1;          // DRIVE连接socket
static pthread_t g_rtu_server_thread;
static bool g_rtu_server_running = false;
static pthread_mutex_t g_rtu_send_mutex = PTHREAD_MUTEX_INITIALIZER;
static volatile uint64_t g_rtu_last_rx_ms = 0;     // 最近一次收到对端数据时刻
static pthread_t g_rtu_hb_thread;
static bool g_rtu_hb_running = false;

/* RTU侧：TCP接收KFIFO + 处理线程 */
static KFIFO_ID g_rtu_recv_fifo = NULL;
static pthread_t g_rtu_proc_thread;
static bool g_rtu_proc_running = false;

int get_rtu_client_fd(void)
{
    int fd;
    pthread_mutex_lock(&g_rtu_send_mutex);
    fd = g_rtu_client_fd;
    pthread_mutex_unlock(&g_rtu_send_mutex);
    return fd;
}

/**
 * @brief RTU侧：向当前已连接的 DRIVE 发送一帧（send_queue 调用）
 * @return 成功返回len,无连接/失败返回-1
 */
int rtu_client_send(const uint8_t *data, int len)
{
    int ret = -1;

    if (data == NULL || len <= 0) return -1;

    pthread_mutex_lock(&g_rtu_send_mutex);
    if (g_rtu_client_fd > 0)
    {
        ret = rtu_direct_write_frame(g_rtu_client_fd, data, len);
        if (ret <= 0)
        {
            /* 写失败：丢弃连接,等 DRIVE 重连 */
            LOG(LOG_WARNING, "RTU direct TCP: send to DRIVE failed, drop connection");
            close(g_rtu_client_fd);
            g_rtu_client_fd = -1;
            ret = -1;
        }
    }
    pthread_mutex_unlock(&g_rtu_send_mutex);

    return ret;
}

/**
 * @brief RTU侧：TCP接收数据处理线程
 * 从KFIFO取数据 -> 交给 Zigbee_Down_RecDataProc_InnerCmuc（与串口同一处理入口）
 */
static void *rtu_recv_data_proc_thread(void *arg)
{
    (void)arg;
    LOG(LOG_INFO, "RTU direct TCP: recv data proc thread started");

    while (g_rtu_proc_running)
    {
        if (g_rtu_recv_fifo != NULL && kfifo_len(g_rtu_recv_fifo) > 0)
        {
            Zigbee_Down_RecDataProc_InnerCmuc(g_rtu_recv_fifo);
        }
        else
        {
            rtu_direct_sleep_ms(50); /* 50ms */
        }
    }
    return NULL;
}

/**
 * @brief RTU侧：心跳/存活线程
 * 每 5s 发一次心跳帧；若对端静默超过 15s（拔线/掉电,收不到任何数据）,
 * 主动关闭连接,让 DRIVE 重连,同时 send_queue 自动回落到串口。
 */
static void *rtu_direct_hb_thread(void *arg)
{
    (void)arg;
    while (g_rtu_hb_running)
    {
        int fd = get_rtu_client_fd();

        if (fd > 0)
        {
            /* 心跳发送：受 RTU_TCP_HEARTBEAT 开关控制（未升级对端时可关闭,只靠 keepalive） */
            if (g_stTyls_config.u8RtuTcpHeartbeat &&
                rtu_direct_write_frame(fd, RTU_DIRECT_HB_MAGIC, sizeof(RTU_DIRECT_HB_MAGIC)) <= 0)
            {
                LOG(LOG_WARNING, "RTU direct TCP: heartbeat send failed, drop connection");
                pthread_mutex_lock(&g_rtu_send_mutex);
                if (g_rtu_client_fd == fd) { close(fd); g_rtu_client_fd = -1; }
                pthread_mutex_unlock(&g_rtu_send_mutex);
            }
            /* 静默判定：无论心跳是否开启都生效 */
            else if (g_rtu_last_rx_ms != 0 &&
                     (rtu_direct_now_ms() - g_rtu_last_rx_ms) > RTU_DIRECT_PEER_SILENCE_MS)
            {
                LOG(LOG_WARNING, "RTU direct TCP: peer silent %llu ms (>%d), drop connection",
                    (unsigned long long)(rtu_direct_now_ms() - g_rtu_last_rx_ms),
                    RTU_DIRECT_PEER_SILENCE_MS);
                pthread_mutex_lock(&g_rtu_send_mutex);
                if (g_rtu_client_fd == fd) { close(fd); g_rtu_client_fd = -1; }
                pthread_mutex_unlock(&g_rtu_send_mutex);
            }
        }
        rtu_direct_sleep_ms(RTU_DIRECT_HB_INTERVAL_MS);
    }
    return NULL;
}

/**
 * @brief RTU侧：TCP服务端线程,accept DRIVE 连接并接收数据入KFIFO
 */
static void *rtu_tcp_server_thread(void *arg)
{
    (void)arg;
    struct sockaddr_in addr;
    socklen_t addr_len = sizeof(addr);

    LOG(LOG_DEBUG, "RTU direct TCP server starting on port %u",
        g_stTyls_config.u16RtuTcpPort);

    while (g_rtu_server_running)
    {
        int client_fd = accept(g_rtu_server_fd, (struct sockaddr *)&addr, &addr_len);
        if (client_fd < 0)
        {
            if (g_rtu_server_running) rtu_direct_sleep_ms(100);
            continue;
        }
        LOG(LOG_DEBUG, "RTU direct TCP: DRIVE connected (%s)", inet_ntoa(addr.sin_addr));

        rtu_direct_tune_socket(client_fd, "RTU<->DRIVE server");

        pthread_mutex_lock(&g_rtu_send_mutex);
        if (g_rtu_client_fd > 0) close(g_rtu_client_fd);
        g_rtu_client_fd = client_fd;
        g_rtu_last_rx_ms = rtu_direct_now_ms();
        pthread_mutex_unlock(&g_rtu_send_mutex);

        /* 接收数据循环 */
        uint8_t buf[RTU_DIRECT_BUF_SIZE];
        while (1)
        {
            /* 先读4字节长度头（带总超时,配合心跳检查存活） */
            uint32_t net_len = 0;
            int rr = rtu_direct_recv_exact(client_fd, (uint8_t *)&net_len, sizeof(net_len),
                                           RTU_DIRECT_HDR_DEADLINE_MS);
            if (rr <= 0) break;

            uint32_t data_len = ntohl(net_len);
            if (data_len == 0 || data_len > RTU_DIRECT_BUF_SIZE) break;

            rr = rtu_direct_recv_exact(client_fd, buf, (int)data_len, RTU_DIRECT_BODY_DEADLINE_MS);
            if (rr != (int)data_len) break;

            g_rtu_last_rx_ms = rtu_direct_now_ms();

            /* 应用层心跳：只刷新存活时间,不进业务FIFO */
            if (data_len == sizeof(RTU_DIRECT_HB_MAGIC) &&
                memcmp(buf, RTU_DIRECT_HB_MAGIC, sizeof(RTU_DIRECT_HB_MAGIC)) == 0)
            {
                continue;
            }

            /* 短帧保护：不足最小内部帧长度直接丢弃,避免解析越界 */
            if (data_len < (uint32_t)(sizeof(SeriverCommandHead) + sizeof(SeriverCommandTail)))
            {
                LOG(LOG_WARNING, "RTU direct TCP: short frame %u bytes dropped", data_len);
                continue;
            }

            /* 放入KFIFO供处理线程取用 */
            if (g_rtu_recv_fifo != NULL)
            {
                if (kfifo_put(g_rtu_recv_fifo, buf, data_len) != data_len)
                {
                    LOG(LOG_WARNING, "RTU recv FIFO full, dropping packet");
                }
            }
        }

        LOG(LOG_WARNING, "RTU direct TCP: DRIVE disconnected");
        close(client_fd);
        pthread_mutex_lock(&g_rtu_send_mutex);
        if (g_rtu_client_fd == client_fd) g_rtu_client_fd = -1;
        pthread_mutex_unlock(&g_rtu_send_mutex);
    }
    return NULL;
}

/**
 * @brief 释放被"残留旧进程"占用的监听端口
 * 遍历 /proc/net/tcp 找出 LISTEN 状态的 socket,再按 inode 在 /proc/[pid]/fd
 * 中找到对应进程（跳过本进程）并 kill,解决重启后旧进程占端口导致 bind 失败。
 */
static void rtu_release_listen_port(uint16_t port)
{
    FILE *fp = fopen("/proc/net/tcp", "r");
    if (!fp) return;

    char line[256];
    while (fgets(line, sizeof(line), fp))
    {
        unsigned int sl = 0, uid = 0, timeout = 0;
        char local[64] = {0}, rem[64] = {0}, st[8] = {0};
        unsigned long inode = 0;
        /* 字段: sl local_address rem_address st tx:rx tr:tm->when retrnsmt uid timeout inode */
        int n = sscanf(line, "%u: %63s %63s %7s %*s %*s %*s %u %u %lu",
                       &sl, local, rem, st, &uid, &timeout, &inode);
        if (n != 7) continue;

        /* 仅处理 LISTEN(0A) */
        if (strcmp(st, "0A") != 0) continue;
        if (strcmp(rem, "00000000:0000") != 0) continue;

        /* /proc/net/tcp 中端口以十六进制显示（主机序,如 5002=0x1388 显示 1388） */
        char *colon = strrchr(local, ':');
        if (!colon) continue;
        unsigned int local_port = 0;
        sscanf(colon + 1, "%x", &local_port);
        if (local_port != (unsigned int)port) continue;

        /* 遍历所有进程 fd,找到持有该 inode 的进程（跳过自己） */
        DIR *proc = opendir("/proc");
        if (!proc) break;
        struct dirent *e;
        while ((e = readdir(proc)))
        {
            if (e->d_name[0] < '0' || e->d_name[0] > '9') continue;
            long pid = atol(e->d_name);
            if (pid == (long)getpid()) continue;

            char fdpath[320];
            char link[256];
            for (int i = 0; i < 1024; i++)
            {
                snprintf(fdpath, sizeof(fdpath), "/proc/%s/fd/%d", e->d_name, i);
                ssize_t r = readlink(fdpath, link, sizeof(link) - 1);
                if (r < 0) continue;
                link[r] = '\0';
                if (strncmp(link, "socket:[", 8) != 0) continue;
                if (strtoul(link + 8, NULL, 10) == inode)
                {
                    LOG(LOG_WARNING, "RTU direct TCP: port %u held by pid %ld (inode %lu), killing it",
                        port, pid, inode);
                    kill((pid_t)pid, SIGKILL);
                    break;
                }
            }
        }
        closedir(proc);
    }
    fclose(fp);
}

/**
 * @brief 初始化RTU侧独立TCP服务端（RTU↔DRIVE 主通道）
 */
int init_rtu_direct_tcp_server(void)
{
    if (g_rtu_server_running) return 0;

    uint16_t port = g_stTyls_config.u16RtuTcpPort;
    if (port == 0) port = RTU_DIRECT_DEF_PORT;

    /* 关闭本进程残留的服务端/客户端 fd */
    if (g_rtu_server_fd > 0) { close(g_rtu_server_fd); g_rtu_server_fd = -1; }
    if (g_rtu_client_fd > 0) { close(g_rtu_client_fd); g_rtu_client_fd = -1; }

    /* 先释放被残留旧进程占用的端口,再重新绑定 */
    rtu_release_listen_port(port);
    rtu_direct_sleep_ms(200); /* 等系统回收端口 */

    /* 创建KFIFO */
    g_rtu_recv_fifo = kfifo_init(RTU_DIRECT_FIFO_SIZE);
    if (g_rtu_recv_fifo == NULL)
    {
        LOG(LOG_ERROR, "RTU direct TCP: kfifo init failed");
        return -1;
    }

    /* 启动数据处理线程 */
    g_rtu_proc_running = true;
    if (pthread_create(&g_rtu_proc_thread, NULL, rtu_recv_data_proc_thread, NULL) == 0)
        pthread_detach(g_rtu_proc_thread);
    else
        LOG(LOG_ERROR, "RTU direct TCP: create proc thread failed");

    /* 创建socket */
    g_rtu_server_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (g_rtu_server_fd < 0)
    {
        LOG(LOG_ERROR, "RTU direct TCP: socket failed");
        return -1;
    }

    int opt = 1;
    setsockopt(g_rtu_server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#ifdef SO_REUSEPORT
    setsockopt(g_rtu_server_fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
#endif

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    addr.sin_addr.s_addr = INADDR_ANY;

    /* 第一次 bind：若仍失败（残留进程未死净）,再释放一次并重试 */
    if (bind(g_rtu_server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        LOG(LOG_WARNING, "RTU direct TCP: bind port %u failed (%s), retry once", port, strerror(errno));
        close(g_rtu_server_fd);
        g_rtu_server_fd = -1;

        rtu_release_listen_port(port);
        rtu_direct_sleep_ms(300);

        g_rtu_server_fd = socket(AF_INET, SOCK_STREAM, 0);
        if (g_rtu_server_fd < 0)
        {
            LOG(LOG_ERROR, "RTU direct TCP: socket failed on retry");
            return -1;
        }
        setsockopt(g_rtu_server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
#ifdef SO_REUSEPORT
        setsockopt(g_rtu_server_fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt));
#endif

        if (bind(g_rtu_server_fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        {
            LOG(LOG_ERROR, "RTU direct TCP: bind port %u failed again (%s)", port, strerror(errno));
            close(g_rtu_server_fd);
            g_rtu_server_fd = -1;
            return -1;
        }
    }

    if (listen(g_rtu_server_fd, 1) < 0)
    {
        LOG(LOG_ERROR, "RTU direct TCP: listen port %u failed (%s)", port, strerror(errno));
        close(g_rtu_server_fd);
        g_rtu_server_fd = -1;
        return -1;
    }

    g_rtu_server_running = true;
    if (pthread_create(&g_rtu_server_thread, NULL, rtu_tcp_server_thread, NULL) == 0)
        pthread_detach(g_rtu_server_thread);
    else
    {
        LOG(LOG_ERROR, "RTU direct TCP: create server thread failed");
        g_rtu_server_running = false;
        close(g_rtu_server_fd);
        g_rtu_server_fd = -1;
        return -1;
    }

    /* 启动心跳/存活线程 */
    g_rtu_hb_running = true;
    if (pthread_create(&g_rtu_hb_thread, NULL, rtu_direct_hb_thread, NULL) == 0)
        pthread_detach(g_rtu_hb_thread);
    else
        LOG(LOG_ERROR, "RTU direct TCP: create heartbeat thread failed");

    LOG(LOG_DEBUG, "RTU direct TCP server ready on port %u (independent from WEB TCP)", port);
    return 0;
}
#endif /* RTU_DEVICE */

/* ============================
 *  DRIVE侧
 * ============================ */
#ifdef DRIVE_DEVICE
static int g_drive_rtu_fd = -1;           // 连接RTU的socket
static pthread_t g_drive_rtu_recv_thread;
static bool g_drive_rtu_running = false;
static pthread_mutex_t g_drive_rtu_mutex = PTHREAD_MUTEX_INITIALIZER;
static volatile uint64_t g_drive_last_rx_ms = 0;   // 最近一次收到 RTU 数据时刻
static pthread_t g_drive_hb_thread;
static bool g_drive_hb_running = false;

/* DRIVE侧：TCP接收KFIFO + 处理线程 */
static KFIFO_ID g_drive_recv_fifo = NULL;
static pthread_t g_drive_proc_thread;
static bool g_drive_proc_running = false;

/**
 * @brief DRIVE侧：TCP接收数据处理线程
 * 从KFIFO取数据 -> 交给 Zigbee_Up_RecDataProc_InnerCmuc（与串口同一处理入口）
 */
static void *drive_recv_data_proc_thread(void *arg)
{
    (void)arg;
    LOG(LOG_DEBUG, "DRIVE direct TCP: recv data proc thread started");

    while (g_drive_proc_running)
    {
        if (g_drive_recv_fifo != NULL && kfifo_len(g_drive_recv_fifo) > 0)
        {
            Zigbee_Up_RecDataProc_InnerCmuc(g_drive_recv_fifo);
        }
        else
        {
            rtu_direct_sleep_ms(50); /* 50ms */
        }
    }
    return NULL;
}

/**
 * @brief DRIVE侧：建立到RTU的TCP连接（供发送与保活线程共用）
 * @return 成功返回socket fd,失败返回-1
 */
static int drive_rtu_connect_fd(void)
{
    int fd = socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return -1;

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(g_stTyls_config.u16RtuTcpPort ? g_stTyls_config.u16RtuTcpPort : RTU_DIRECT_DEF_PORT);
    addr.sin_addr.s_addr = g_stTyls_config.u32RtuTcpIP;

    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
    {
        LOG(LOG_WARNING, "RTU direct TCP: connect to RTU(%s:%u) failed",
            inet_ntoa(addr.sin_addr), g_stTyls_config.u16RtuTcpPort ? g_stTyls_config.u16RtuTcpPort : RTU_DIRECT_DEF_PORT);
        close(fd);
        return -1;
    }

    /* 连接成功后再设置存活相关选项 */
    rtu_direct_tune_socket(fd, "DRIVE<->RTU client");
    return fd;
}

/**
 * @brief DRIVE侧：心跳/存活线程
 * 每 5s 发心跳；RTU 静默超过 15s 则关闭连接并重连。
 */
static void *drive_rtu_hb_thread(void *arg)
{
    (void)arg;
    while (g_drive_hb_running)
    {
        pthread_mutex_lock(&g_drive_rtu_mutex);
        int fd = g_drive_rtu_fd;
        pthread_mutex_unlock(&g_drive_rtu_mutex);

        if (fd > 0)
        {
            /* 心跳发送：受 RTU_TCP_HEARTBEAT 开关控制 */
            if (g_stTyls_config.u8RtuTcpHeartbeat &&
                rtu_direct_write_frame(fd, RTU_DIRECT_HB_MAGIC, sizeof(RTU_DIRECT_HB_MAGIC)) <= 0)
            {
                LOG(LOG_WARNING, "DRIVE direct TCP: heartbeat send failed, drop connection");
                pthread_mutex_lock(&g_drive_rtu_mutex);
                if (g_drive_rtu_fd == fd) { close(fd); g_drive_rtu_fd = -1; }
                pthread_mutex_unlock(&g_drive_rtu_mutex);
            }
            /* 静默判定：无论心跳是否开启都生效 */
            else if (g_drive_last_rx_ms != 0 &&
                     (rtu_direct_now_ms() - g_drive_last_rx_ms) > RTU_DIRECT_PEER_SILENCE_MS)
            {
                LOG(LOG_WARNING, "DRIVE direct TCP: RTU silent %llu ms (>%d), reconnect",
                    (unsigned long long)(rtu_direct_now_ms() - g_drive_last_rx_ms),
                    RTU_DIRECT_PEER_SILENCE_MS);
                pthread_mutex_lock(&g_drive_rtu_mutex);
                if (g_drive_rtu_fd == fd) { close(fd); g_drive_rtu_fd = -1; }
                pthread_mutex_unlock(&g_drive_rtu_mutex);
            }
        }
        rtu_direct_sleep_ms(RTU_DIRECT_HB_INTERVAL_MS);
    }
    return NULL;
}

/**
 * @brief DRIVE侧：接收线程,从TCP读取RTU发来的数据；断线自动重连
 */
static void *drive_rtu_recv_thread(void *arg)
{
    (void)arg;
    uint8_t buf[RTU_DIRECT_BUF_SIZE];

    LOG(LOG_INFO, "DRIVE direct TCP: recv thread started");

    while (g_drive_rtu_running)
    {
        pthread_mutex_lock(&g_drive_rtu_mutex);
        int fd = g_drive_rtu_fd;
        pthread_mutex_unlock(&g_drive_rtu_mutex);

        if (fd <= 0)
        {
            /* 未连接：主动连接RTU并保持在线 */
            int new_fd = drive_rtu_connect_fd();
            if (new_fd <= 0)
            {
                sleep(1);
                continue;
            }
            pthread_mutex_lock(&g_drive_rtu_mutex);
            if (g_drive_rtu_fd > 0) close(g_drive_rtu_fd);
            g_drive_rtu_fd = new_fd;
            fd = new_fd;
            pthread_mutex_unlock(&g_drive_rtu_mutex);
            LOG(LOG_DEBUG, "RTU direct TCP: connected to RTU (keep-alive)");
        }

        /* 读4字节长度头（带总超时,配合心跳检查存活） */
        uint32_t net_len = 0;
        int rr = rtu_direct_recv_exact(fd, (uint8_t *)&net_len, sizeof(net_len),
                                       RTU_DIRECT_HDR_DEADLINE_MS);
        if (rr <= 0)
        {
            LOG(LOG_WARNING, "DRIVE direct TCP: recv failed(%d), reconnecting", rr);
            pthread_mutex_lock(&g_drive_rtu_mutex);
            if (g_drive_rtu_fd == fd)
            {
                close(g_drive_rtu_fd);
                g_drive_rtu_fd = -1;
            }
            pthread_mutex_unlock(&g_drive_rtu_mutex);
            continue;
        }

        uint32_t data_len = ntohl(net_len);
        if (data_len == 0 || data_len > RTU_DIRECT_BUF_SIZE) continue;

        rr = rtu_direct_recv_exact(fd, buf, (int)data_len, RTU_DIRECT_BODY_DEADLINE_MS);
        if (rr != (int)data_len)
        {
            pthread_mutex_lock(&g_drive_rtu_mutex);
            if (g_drive_rtu_fd == fd)
            {
                close(g_drive_rtu_fd);
                g_drive_rtu_fd = -1;
            }
            pthread_mutex_unlock(&g_drive_rtu_mutex);
            continue;
        }

        g_drive_last_rx_ms = rtu_direct_now_ms();

        /* 应用层心跳：只刷新存活时间,不进业务FIFO */
        if (data_len == sizeof(RTU_DIRECT_HB_MAGIC) &&
            memcmp(buf, RTU_DIRECT_HB_MAGIC, sizeof(RTU_DIRECT_HB_MAGIC)) == 0)
        {
            continue;
        }

        /* 短帧保护：不足最小内部帧长度直接丢弃,避免解析越界 */
        if (data_len < (uint32_t)(sizeof(SeriverCommandHead) + sizeof(SeriverCommandTail)))
        {
            LOG(LOG_WARNING, "DRIVE direct TCP: short frame %u bytes dropped", data_len);
            continue;
        }

        /* 放入KFIFO供处理线程取用 */
        if (g_drive_recv_fifo != NULL)
        {
            if (kfifo_put(g_drive_recv_fifo, buf, data_len) != data_len)
            {
                LOG(LOG_WARNING, "DRIVE recv FIFO full, dropping packet");
            }
        }
    }
    return NULL;
}

/**
 * @brief DRIVE侧：发送数据到RTU（独立TCP）
 * @return 成功返回len,失败返回-1
 */
int rtu_direct_send(const uint8_t *data, int len)
{
    int ret = -1;

    if (data == NULL || len <= 0) return -1;

    pthread_mutex_lock(&g_drive_rtu_mutex);

    /* 检查并连接 */
    if (g_drive_rtu_fd <= 0)
    {
        int fd = drive_rtu_connect_fd();
        if (fd <= 0)
        {
            pthread_mutex_unlock(&g_drive_rtu_mutex);
            return -1;
        }
        g_drive_rtu_fd = fd;
        LOG(LOG_DEBUG, "RTU direct TCP: connected to RTU");
    }

    ret = rtu_direct_write_frame(g_drive_rtu_fd, data, len);
    if (ret <= 0)
    {
        close(g_drive_rtu_fd);
        g_drive_rtu_fd = -1;
        ret = -1;
    }

    pthread_mutex_unlock(&g_drive_rtu_mutex);
    return ret;
}

/**
 * @brief 初始化DRIVE侧RTU独立TCP客户端+接收线程
 * 未配置 RTU_TCP_IP 时不启动（可只用串口,避免刷屏 connect failed）
 */
int init_drive_rtu_direct_tcp(void)
{
    if (g_drive_rtu_running) return 0;

    if (g_stTyls_config.u32RtuTcpIP == 0)
    {
        LOG(LOG_DEBUG, "DRIVE direct TCP skipped (RTU_TCP_IP not configured)");
        return 0;
    }

    /* 创建KFIFO */
    g_drive_recv_fifo = kfifo_init(RTU_DIRECT_FIFO_SIZE);
    if (g_drive_recv_fifo == NULL)
    {
        LOG(LOG_ERROR, "DRIVE direct TCP: kfifo init failed");
        return -1;
    }

    /* 启动数据处理线程 */
    g_drive_proc_running = true;
    if (pthread_create(&g_drive_proc_thread, NULL, drive_recv_data_proc_thread, NULL) == 0)
        pthread_detach(g_drive_proc_thread);
    else
        LOG(LOG_ERROR, "DRIVE direct TCP: create proc thread failed");

    /* 启动接收/保活线程 */
    g_drive_rtu_running = true;
    if (pthread_create(&g_drive_rtu_recv_thread, NULL, drive_rtu_recv_thread, NULL) == 0)
        pthread_detach(g_drive_rtu_recv_thread);
    else
        LOG(LOG_ERROR, "DRIVE direct TCP: create recv thread failed");

    /* 启动心跳/存活线程 */
    g_drive_hb_running = true;
    if (pthread_create(&g_drive_hb_thread, NULL, drive_rtu_hb_thread, NULL) == 0)
        pthread_detach(g_drive_hb_thread);
    else
        LOG(LOG_ERROR, "DRIVE direct TCP: create heartbeat thread failed");

    LOG(LOG_DEBUG, "DRIVE direct TCP client+recv ready (RTU: %s:%u)",
        inet_ntoa(*(struct in_addr *)&g_stTyls_config.u32RtuTcpIP),
        g_stTyls_config.u16RtuTcpPort ? g_stTyls_config.u16RtuTcpPort : RTU_DIRECT_DEF_PORT);
    return 0;
}
#endif /* DRIVE_DEVICE */
