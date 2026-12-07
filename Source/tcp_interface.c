#include "tcp_interface.h"
#include "log.h"
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/select.h>
#include <netinet/tcp.h>
#include <unistd.h>
#include <string.h>
#include <errno.h>
#include "WebSeriver.h"
#include "send_queue.h"
#include "SL651_2014.h"
#include <fcntl.h>
#include "ringfifo.h"
#include <netdb.h>

/* 老工具链（Linaro 4.8 / glibc 2.19 的内核头）把该常量注释掉了，补一个与 Linux 一致的默认值 */
#ifndef SO_REUSEPORT
#define SO_REUSEPORT 15
#endif
   // 添加在文件开头
// 全局TCP配置
TCP_CONFIG g_stTcpConfig = {0};
CLIENT_RESTART_DETECTOR g_client_restart_detector = {0};

// 客户端重启记录函数
void RecordClientRestartCrash(void)
{
    time_t current_time = time(NULL);
    g_client_restart_detector.last_crash_time = current_time;
    g_client_restart_detector.crash_count++;
    
    LOG(LOG_ERROR, "Client restart crash recorded: time=%ld, count=%u", 
        current_time, g_client_restart_detector.crash_count);
}

/**
 * @brief 检查TCP连接是否超时 - 改进版本
 */
int CheckTcpTimeout(void)
{
    // 在多连接模式下,超时检测由多连接线程自身完成,此处不再处理。
    static time_t last_log_time = 0;
    time_t current_time = time(NULL);
    if (current_time - last_log_time >= 60) {
        LOG(LOG_DEBUG, "CheckTcpTimeout: ignored (handled by multi-client thread)");
        last_log_time = current_time;
    }
    return 0;
}

void ResetLastRecvTime(void)
{
    // 多连接模式下,由每个连接独立管理接收时间,无需操作全局变量
    // 保留函数以兼容调用,但不做任何事
}

void UpdateLastRecvTime(void)
{
    // 多连接模式下,由每个连接独立管理接收时间
}

void CheckAndHandleTimeout(void)
{
    // 多连接模式下,超时检测已由多连接线程处理,无需额外操作
}

/**
 * @brief 根据IP地址查找对应的客户端socket
 */
int FindClientSocketByIP(const char *client_ip)
{
    if (client_ip == NULL || g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) 
    {
        LOG(LOG_ERROR, "Invalid parameters for FindClientSocketByIP");
        return -1;
    }
    
    int sockfd = -1;
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
    {
        if (g_stTcpConfig.clients[i].active && 
            g_stTcpConfig.clients[i].sockfd > 0 &&
            strcmp(g_stTcpConfig.clients[i].client_ip, client_ip) == 0) 
        {
            
            sockfd = g_stTcpConfig.clients[i].sockfd;
            break;
        }
    }
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    
    if (sockfd > 0) 
    {
        //LOG(LOG_DEBUG, "Found socket %d for IP %s", sockfd, client_ip);
    }
    
    return sockfd;
}


/**
 * @brief 添加TCP客户端到服务器配置中
 * 
 * 该函数将新的TCP客户端连接信息添加到全局TCP配置结构中。如果当前活跃客户端数量
 * 已达到最大限制,则会尝试替换最久未活动的客户端。
 * 
 * @param sockfd 客户端的套接字文件描述符
 * @param client_ip 客户端IP地址字符串
 * @param client_port 客户端端口号
 * 
 * @return 成功时返回分配给客户端的唯一ID,失败时返回ERROR
 */
int TcpAddClient(int sockfd, const char *client_ip, uint16_t client_port)
{
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) {
        return ERROR;
    }
    
    uint8_t device_id = GetDeviceIDByIP(client_ip);
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    // 第一步：查找并断开相同IP的旧客户端
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) {
        if (g_stTcpConfig.clients[i].active && 
            strcmp(g_stTcpConfig.clients[i].client_ip, client_ip) == 0) {
            
            uint32_t old_id = g_stTcpConfig.clients[i].client_id;
            int old_fd = g_stTcpConfig.clients[i].sockfd;
            LOG(LOG_WARNING, "Found existing active client with same IP %s (id=%u, fd=%d), disconnecting old one",
                client_ip, old_id, old_fd);
            
            // 标记为不活跃,并减少当前客户端计数
            g_stTcpConfig.clients[i].active = false;
            g_stTcpConfig.current_clients--;
            
            // 释放全局锁,然后关闭旧socket（避免在锁内阻塞）
            pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
            if (old_fd > 0) {
                shutdown(old_fd, SHUT_RDWR);
                close(old_fd);
                LOG(LOG_DEBUG, "Closed old socket %d for IP %s", old_fd, client_ip);
            }
            // 重新加锁,继续后面的操作
            pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
            break; // 已清理一个旧客户端,跳出循环,后续重新查找空闲槽
        }
    }
    
    // 第二步：查找空闲位置（重新开始,因为可能之前释放了锁）
    int index = -1;
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) {
        if (!g_stTcpConfig.clients[i].active) {
            index = i;
            break;
        }
    }
    
    if (index == -1) {
        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
        LOG(LOG_ERROR, "No free slot for new client from %s:%d", client_ip, client_port);
        return ERROR;
    }
    
    // 初始化新客户端信息
    TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
    memset(client, 0, sizeof(TCP_CLIENT_INFO));
    client->sockfd = sockfd;
    strncpy(client->client_ip, client_ip, sizeof(client->client_ip) - 1);
    client->client_port = client_port;
    client->connect_time = time(NULL);
    client->last_activity_time = client->connect_time;
    client->active = true;
    client->client_id = (device_id != 0xFF) ? (device_id << 24) | (index + 1) : (index + 1);
    
    pthread_mutex_init(&client->client_mutex, NULL);
    g_stTcpConfig.current_clients++;
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    
    LOG(LOG_DEBUG, "Client %u connected from %s:%d (device: 0x%02X, total: %d)", 
        client->client_id, client_ip, client_port, device_id, g_stTcpConfig.current_clients);
    
    return client->client_id;
}



/**
 * @brief 根据socket文件描述符查找客户端在服务器客户端数组中的索引位置
 * 
 * @param sockfd 要查找的socket文件描述符
 * @return int 成功时返回客户端在数组中的索引,失败时返回-1
 *         - 返回-1表示：不是服务器模式、客户端数组为空或未找到对应客户端
 *         - 返回>=0的值表示找到的客户端在g_stTcpConfig.clients数组中的索引
 */
int TcpFindClientBySocket(int sockfd)
{
    // 检查当前TCP配置是否为服务器模式且客户端数组有效
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) 
    {
        return -1;
    }
    
    // 加锁保护共享资源访问
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    // 遍历所有可能的客户端槽位,查找匹配的socket描述符
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
    {
        if (g_stTcpConfig.clients[i].active && g_stTcpConfig.clients[i].sockfd == sockfd) 
        {
            pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
            return i;
        }
    }
    
    // 解锁并返回未找到结果
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    return -1;
}


/**
 * @brief 根据客户端ID查找客户端在数组中的索引位置
 * 
 * @param client_id 要查找的客户端ID
 * @return int 返回找到的客户端在数组中的索引,如果未找到则返回-1
 */
int TcpFindClientById(uint32_t client_id)
{
    // 检查当前TCP配置是否为服务器模式且客户端数组有效
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) 
    {
        return -1;
    }
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    // 遍历所有可能的客户端槽位,查找匹配的客户端ID
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
    {
        if (g_stTcpConfig.clients[i].active && g_stTcpConfig.clients[i].client_id == client_id) 
        {
            pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
            return i;
        }
    }
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    return -1;
}

/**
 * @brief 清理非活跃客户端
 */
/**
 * @brief 清理非活跃TCP客户端连接
 * 
 * 该函数用于清理超过指定超时时间的非活跃TCP客户端连接。
 * 只有在服务器模式下且客户端列表存在的情况下才会执行清理操作。
 * 
 * @return void 无返回值
 */
void TcpCleanupInactiveClients(void)
{
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) 
    {
        return;
    }
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    time_t current_time = time(NULL);
    time_t timeout = g_stTcpConfig.client_timeout_seconds;
    
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
    {
        if (g_stTcpConfig.clients[i].active) 
        {
            time_t idle_time = current_time - g_stTcpConfig.clients[i].last_activity_time;
            if (idle_time > timeout) 
            {
                LOG(LOG_WARNING, "Client %s:%d idle for %ld seconds (>%ld), disconnecting", 
                    g_stTcpConfig.clients[i].client_ip,
                    g_stTcpConfig.clients[i].client_port,
                    idle_time, timeout);
                uint32_t client_id = g_stTcpConfig.clients[i].client_id;
                pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
                TcpDisconnectClient(client_id);
                pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
                // 因为断开可能修改数组,重新从头检查
                i = -1;
            }
        }
    }
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
}


/**
 * @brief 断开指定客户端的TCP连接
 * 
 * 该函数通过客户端ID查找并断开对应的TCP连接,包括关闭套接字、更新客户端状态等操作
 * 
 * @param client_id 要断开连接的客户端ID
 * @return 无返回值
 */
void TcpDisconnectClient(uint32_t client_id)
{
    int index = TcpFindClientById(client_id);
    if (index == -1) {
        LOG(LOG_WARNING, "TcpDisconnectClient: client %u not found", client_id);
        return;
    }
    
    TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
    
    // 断开前打印所有活跃客户端
    LOG(LOG_DEBUG, "Before disconnecting client %u (%s:%d), active clients:", 
        client_id, client->client_ip, client->client_port);
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) {
        if (g_stTcpConfig.clients[i].active) {
            LOG(LOG_DEBUG, "  [%d] %s:%d (fd=%d, last_activity=%ld)", i,
                g_stTcpConfig.clients[i].client_ip,
                g_stTcpConfig.clients[i].client_port,
                g_stTcpConfig.clients[i].sockfd,
                g_stTcpConfig.clients[i].last_activity_time);
        }
    }
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    
    pthread_mutex_lock(&client->client_mutex);
    
    if (client->sockfd > 0) {
        shutdown(client->sockfd, SHUT_RDWR);
        close(client->sockfd);
        LOG(LOG_DEBUG, "Closed socket %d for client %u (%s:%d)", client->sockfd, client_id, client->client_ip, client->client_port);
        client->sockfd = -1;
    }
    
    client->active = false;
    g_stTcpConfig.current_clients--;
    
    pthread_mutex_unlock(&client->client_mutex);
    /* 不要销毁 client_mutex：该槽位随后会被新连接复用，而 accept 路径不会重新 init，
       销毁后再次 lock 属于未定义行为（复审 C7 关联项）。真正的销毁放到 Stop 的 join 之后。 */
    
    // 断开后再次打印活跃客户端
    LOG(LOG_DEBUG, "After disconnecting client %u, active clients:", client_id);
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) {
        if (g_stTcpConfig.clients[i].active) {
            LOG(LOG_DEBUG, "  [%d] %s:%d (fd=%d)", i,
                g_stTcpConfig.clients[i].client_ip,
                g_stTcpConfig.clients[i].client_port,
                g_stTcpConfig.clients[i].sockfd);
        }
    }
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    
    LOG(LOG_DEBUG, "Client %u (%s:%d) disconnected", client_id, client->client_ip, client->client_port);
}

/**
 * @brief 从客户端列表中移除客户端
 */
void TcpRemoveClient(uint32_t client_id)
{
    int index = TcpFindClientById(client_id);
    if (index == -1) {
        return;
    }
    
    TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    memset(client, 0, sizeof(TCP_CLIENT_INFO));
    client->sockfd = -1;
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
}

/**
 * @brief 获取客户端信息
 */
int TcpGetClientInfo(uint32_t client_id, char *ip_buf, uint16_t *port, 
                     time_t *connect_time, time_t *last_activity)
{
    int index = TcpFindClientById(client_id);
    if (index == -1) {
        return ERROR;
    }
    
    TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
    
    pthread_mutex_lock(&client->client_mutex);
    
    if (ip_buf) strcpy(ip_buf, client->client_ip);
    if (port) *port = client->client_port;
    if (connect_time) *connect_time = client->connect_time;
    if (last_activity) *last_activity = client->last_activity_time;
    
    pthread_mutex_unlock(&client->client_mutex);
    
    return SUCCESS;
}

/**
 * @brief 检查客户端是否连接
 */
bool TcpIsClientConnected(uint32_t client_id)
{
    int index = TcpFindClientById(client_id);
    if (index == -1) {
        return false;
    }
    
    TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
    
    pthread_mutex_lock(&client->client_mutex);
    bool connected = client->active && client->sockfd > 0;
    pthread_mutex_unlock(&client->client_mutex);
    
    return connected;
}

/**
 * @brief 获取客户端数量
 */
int TcpGetClientCount(void)
{
    if (g_stTcpConfig.mode != TCP_MODE_SERVER) {
        return g_stTcpConfig.connected ? 1 : 0;
    }
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    int count = g_stTcpConfig.current_clients;
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
    
    return count;
}

/**
 * @brief 列出所有客户端
 */
void TcpListClients(void)
{
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) {
        LOG(LOG_INFO, "Not in server mode or clients not initialized");
        return;
    }
    
    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
    
    LOG(LOG_INFO, "=== Connected Clients (%d/%d) ===", 
        g_stTcpConfig.current_clients, g_stTcpConfig.max_clients);
    
    for (int i = 0; i < g_stTcpConfig.max_clients; i++) {
        if (g_stTcpConfig.clients[i].active) {
            TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[i];
            time_t idle_time = time(NULL) - client->last_activity_time;
            
            LOG(LOG_INFO, "Client %u: %s:%d (ID: %u, Idle: %lds, Connected: %lds)", 
                client->client_id, client->client_ip, client->client_port,
                client->client_id, idle_time, time(NULL) - client->connect_time);
        }
    }
    
    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
}

/**
 * @brief 向指定客户端发送数据
 */
int TcpSendToClient(uint32_t client_id, const uint8_t *data, uint32_t len)
{
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        // 客户端模式：直接发送到服务器
        return TcpSendData(data, len, -1); // -1表示忽略此参数
    } 
    else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        // 服务端模式：向指定客户端发送
        int index = TcpFindClientById(client_id);
        if (index == -1) 
        {
            LOG(LOG_ERROR, "Client %u not found", client_id);
            return ERROR;
        }
        
        TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[index];
        
        pthread_mutex_lock(&client->client_mutex);
        int sockfd = client->sockfd;
        pthread_mutex_unlock(&client->client_mutex);
        
        if (sockfd <= 0) 
        {
            LOG(LOG_ERROR, "Client %u not connected", client_id);
            return ERROR;
        }
        
        // 使用新的TcpSendData接口,传入客户端socket
        return TcpSendData(data, len, sockfd);
    }
    
    return ERROR;
}

/**
 * @brief 广播数据到所有客户端
 */
int TcpBroadcast(const uint8_t *data, uint32_t len)
{
    if (g_stTcpConfig.mode != TCP_MODE_SERVER || g_stTcpConfig.clients == NULL) {
        LOG(LOG_ERROR, "Broadcast only available in server mode");
        return ERROR;
    }
    
    // 使用新的TcpSendData接口,传入0表示广播
    return TcpSendData(data, len, 0);
}

/**
 * @brief 发送数据到所有客户端（包括自身）
 */
int TcpSendToAll(const uint8_t *data, uint32_t len)
{
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        return TcpSendData(data, len, -1); // 客户端模式,忽略第二个参数
    } 
    else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        return TcpSendData(data, len, 0); // 服务端模式,广播
    }
    
    return ERROR;
}


/**
 * @brief 初始化TCP服务器
 * 
 * 创建并配置一个TCP服务器套接字,设置必要的选项,绑定到指定端口并开始监听连接
 * 
 * @param port 要监听的端口号
 * @return 成功时返回服务器文件描述符,失败时返回-1
 */
int tcp_server_init(int port)
{
    int server_fd;
    struct sockaddr_in server_addr;
    int opt = 1;
    
    // 创建socket
    if ((server_fd = socket(AF_INET, SOCK_STREAM, 0)) == 0) 
    {
        LOG(LOG_ERROR, "TCP server socket creation failed");
        return -1;
    }
    
    // 设置SO_REUSEADDR和SO_REUSEPORT选项以允许端口重用
    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt))) 
    {
        LOG(LOG_ERROR, "TCP server setsockopt SO_REUSEADDR failed: %s", strerror(errno));
    }
    
    if (setsockopt(server_fd, SOL_SOCKET, SO_REUSEPORT, &opt, sizeof(opt))) 
    {
        LOG(LOG_ERROR, "TCP server setsockopt SO_REUSEPORT failed: %s", strerror(errno));
    }
    
    // 设置套接字为非阻塞模式
    int flags = fcntl(server_fd, F_GETFL, 0);
    fcntl(server_fd, F_SETFL, flags | O_NONBLOCK);
    
    // 配置服务器地址结构
    server_addr.sin_family = AF_INET;
    server_addr.sin_addr.s_addr = INADDR_ANY;
    server_addr.sin_port = htons(port);
    
    // 绑定套接字到指定地址和端口
    if (bind(server_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) 
    {
        LOG(LOG_ERROR, "TCP server bind failed: %s", strerror(errno));
        close(server_fd);
        return -1;
    }
    
    // 开始监听连接请求
    if (listen(server_fd, g_stTcpConfig.max_clients * 2) < 0) 
    {
        LOG(LOG_ERROR, "TCP server listen failed: %s", strerror(errno));
        close(server_fd);
        return -1;
    }
    
    LOG(LOG_INFO, "TCP server listening on port %d (max clients: %d)", port, g_stTcpConfig.max_clients);
    return server_fd;
}


/**
 * @brief 初始化TCP客户端连接
 * 
 * 创建一个TCP套接字并连接到指定的服务器IP和端口
 * 
 * @param server_ip 服务器IP地址字符串
 * @param server_port 服务器端口号
 * @return 成功时返回有效的套接字文件描述符,失败时返回-1
 */
int tcp_client_init(const char* server_ip, int server_port)
{
    int client_fd;
    struct sockaddr_in server_addr;
    struct timeval timeout;
    
    // 设置连接超时
    timeout.tv_sec = 10;
    timeout.tv_usec = 0;
    
    // 创建socket
    if ((client_fd = socket(AF_INET, SOCK_STREAM, 0)) < 0) 
    {
        LOG(LOG_ERROR, "TCP client socket creation failed: %s", strerror(errno));
        return -1;
    }
    
    // 设置发送和接收超时选项
    if (setsockopt(client_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) < 0) 
    {
        LOG(LOG_WARNING, "Failed to set send timeout: %s", strerror(errno));
    }
    
    if (setsockopt(client_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) < 0) 
    {
        LOG(LOG_WARNING, "Failed to set receive timeout: %s", strerror(errno));
    }
    
    // 配置服务器地址结构
    server_addr.sin_family = AF_INET;
    server_addr.sin_port = htons(server_port);
    
    if (inet_pton(AF_INET, server_ip, &server_addr.sin_addr) <= 0) 
    {
        LOG(LOG_ERROR, "TCP client invalid address: %s", server_ip);
        close(client_fd);
        return -1;
    }
    
    // 连接到服务器
    LOG(LOG_DEBUG, "Attempting to connect to %s:%d", server_ip, server_port);
    if (connect(client_fd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) 
    {
        LOG(LOG_WARNING, "TCP client connection failed to %s:%d: %s", server_ip, server_port, strerror(errno));
        close(client_fd);
        return -1;
    }
    
    LOG(LOG_INFO, "TCP client connected to %s:%d", server_ip, server_port);
    return client_fd;
}


/**
 * @brief 发送TCP数据到指定套接字
 * 
 * @param sockfd 套接字文件描述符
 * @param data 要发送的数据缓冲区指针
 * @param length 要发送的数据长度（字节数）
 * @return 成功时返回实际发送的字节数,失败时返回-1
 */
int tcp_send_data(int sockfd, const void* data, size_t length)
{
    // 参数有效性检查
    if (sockfd <= 0 || data == NULL || length == 0) 
    {
        LOG(LOG_ERROR, "tcp_send_data: invalid parameters");
        return -1;
    }
    
    // 执行TCP数据发送操作
    ssize_t bytes_sent = send(sockfd, data, length, MSG_NOSIGNAL);
    if (bytes_sent < 0) 
    {
        LOG(LOG_ERROR, "TCP send failed: %s", strerror(errno));
        return -1;
    }
    
    return bytes_sent;
}


/**
 * @brief 从TCP套接字接收数据
 * 
 * 该函数从指定的TCP套接字接收数据到缓冲区中。
 * 处理了常见的错误情况,包括无数据可读和连接关闭的情况。
 * 
 * @param sockfd TCP套接字描述符
 * @param buffer 用于存储接收到的数据的缓冲区
 * @param buffer_size 缓冲区的大小（字节数）
 * 
 * @return 成功时返回实际接收到的字节数
 *         返回0表示没有数据可读或连接被对端关闭
 *         返回-1表示发生错误
 */
int tcp_receive_data(int sockfd, void* buffer, size_t buffer_size)
{
    ssize_t bytes_received;
    
    bytes_received = recv(sockfd, buffer, buffer_size, 0);
    if (bytes_received < 0) 
    {
        // 处理接收错误,区分临时性错误和其他错误
        if (errno == EAGAIN || errno == EWOULDBLOCK) 
        {
            return 0; // 没有数据可读
        }
        LOG(LOG_ERROR, "TCP recv failed: %s", strerror(errno));
        return -1;
    } 
    else if (bytes_received == 0) 
    {
        // 对端关闭连接
        LOG(LOG_INFO, "TCP connection closed by peer");
        return 0;
    }
    
    return bytes_received;
}


/**
 * @brief 检查TCP连接状态
 * 
 * 该函数检查当前TCP连接是否处于有效连接状态,包括线程运行状态、
 * socket文件描述符有效性、连接标志以及实际的网络连接状态。
 * 
 * @return int 返回连接状态,1表示连接正常,0表示连接异常或未连接
 */
int CheckTcpConnection(void)
{
    // 获取TCP配置信息,使用互斥锁保护共享数据访问
    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
    int sockfd = g_stTcpConfig.sockfd;
    bool connected = g_stTcpConfig.connected;
    bool running = g_stTcpConfig.running;
    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
    
    if (!running) 
    {
        LOG(LOG_DEBUG,"tcp_thread is not running");
        return 0;
    }
    
    if (sockfd <= 0 || !connected) 
    {
        LOG(LOG_DEBUG,"tcp_thread is not connected");
        return 0;
    }
    
    // 使用getsockopt检查socket错误状态
    int error = 0;
    socklen_t error_len = sizeof(error);
    
    if (getsockopt(sockfd, SOL_SOCKET, SO_ERROR, &error, &error_len) == 0) 
    {
        if (error != 0) 
        {
            LOG(LOG_DEBUG, "Socket error: %s", strerror(error));
            return 0;
        }
    } 
    else 
    {
        LOG(LOG_DEBUG, "getsockopt failed: %s", strerror(errno));
        return 0;
    }
    
    // 网桥环境下增加额外检查：尝试发送0字节数据测试连接
    ssize_t test_result = send(sockfd, NULL, 0, MSG_DONTWAIT | MSG_NOSIGNAL);
    if (test_result < 0 && (errno == EPIPE || errno == ECONNRESET || errno == EBADF)) 
    {
        LOG(LOG_DEBUG, "Connection test failed: %s", strerror(errno));
        return 0;
    }
    
    return 1;
}


/**
 * @brief TCP重连处理器函数
 * 
 * 该函数负责处理TCP连接断开后的重连逻辑,包括频率控制、状态重置、
 * socket关闭以及指数退避重连策略。
 * 
 * 功能特点：
 * - 防止过于频繁的重连尝试（最小间隔2秒）
 * - 实现指数退避算法以避免网络拥塞
 * - 安全地关闭旧连接并重置连接状态
 * - 支持服务端和客户端两种模式的重连处理
 * 
 * @param void 无参数
 * @return void 无返回值
 */
void TcpReconnectHandler(void)
{
    static time_t last_reconnect_time = 0;
    time_t current_time = time(NULL);
    
    // 防止过于频繁的重连（至少间隔2秒）
    if (last_reconnect_time > 0 && (current_time - last_reconnect_time) < 2) 
    {
        LOG(LOG_DEBUG, "Reconnect too frequent, skipping");
        return;
    }
    
    last_reconnect_time = current_time;
    
    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
    
    // 记录当前连接状态
    bool was_connected = g_stTcpConfig.connected;
    int old_fd = g_stTcpConfig.sockfd;
    
    LOG(LOG_WARNING, "TCP reconnection handler triggered (was_connected=%d, retry count: %u)", 
        was_connected, g_stTcpConfig.retry_count);
    
    // 原子性地获取并重置socket
    g_stTcpConfig.sockfd = -1;
    g_stTcpConfig.connected = false;
    g_stTcpConfig.state = TCP_STATE_DISCONNECTED;
    g_stTcpConfig.retry_count++;
    
    // 重要：不要在这里清空FIFO,让数据线程自己处理残留数据
    // 只标记为断开连接状态,tcp_data_thread会检测到这个状态
    
    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
    
    // 在锁外安全关闭socket
    if (old_fd > 0) 
    {
        // 使用更安全的关闭方式
        shutdown(old_fd, SHUT_RDWR);
        close(old_fd);
        LOG(LOG_INFO, "TCP connection closed for reconnection, fd: %d", old_fd);
    }
    
    // 根据重试次数调整重连间隔（指数退避）
    unsigned int backoff_delay = g_stTcpConfig.reconnect_interval;
    if (g_stTcpConfig.retry_count > 3) 
    {
        backoff_delay = backoff_delay * (1 << (g_stTcpConfig.retry_count - 3));
        backoff_delay = (backoff_delay > 300) ? 300 : backoff_delay; // 最大5分钟
        LOG(LOG_INFO, "Using exponential backoff: %u seconds", backoff_delay);
    }
    
    // 如果是服务端模式,记录客户端断开日志
    if (g_stTcpConfig.mode == TCP_MODE_SERVER && was_connected) 
    {
        LOG(LOG_WARNING, "TCP server: client disconnected (timeout or error)");
    }
}


/**
 * @brief TCP发送数据函数
 * 
 * 该函数用于通过TCP连接发送数据,支持客户端和服务端两种模式。
 * 在客户端模式下,直接发送到服务器；在服务端模式下,广播到所有连接的客户端。
 * 函数会进行参数验证、线程同步、连接状态检查等操作。
 * 
 * @param data 指向要发送的数据缓冲区的指针
 * @param len 要发送的数据长度（字节数）
 * 
 * @return 成功时返回实际发送的字节数,失败时返回-1
 *         - 返回-1表示发送失败或参数无效
 *         - 返回正值表示成功发送的字节数
 */
/*
*函数名称:TcpSendData
*函数功能:统一TCP数据发送接口
*输   入:const uint8_t *data - 数据指针, uint32_t len - 数据长度, int client_fd - 客户端socket描述符
*输   出:无
*返   回:成功发送的字节数,失败返回-1
*说   明:服务端模式下：client_fd>0 发送到指定客户端,client_fd=0 广播到所有客户端
*        客户端模式下：忽略client_fd参数,发送到服务器
*/
int TcpSendData(const uint8_t *data, uint32_t len, int client_fd)
{
    if (data == NULL || len == 0) 
    {
        LOG(LOG_ERROR, "TcpSendData: invalid parameters");
        return -1;
    }
    
    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
    
    if (!g_stTcpConfig.running) 
    {
        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        LOG(LOG_WARNING, "TcpSendData: TCP communication is not running");
        return -1;
    }
    
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        // 客户端模式：忽略client_fd参数,处理单个连接的数据发送
        if (!g_stTcpConfig.connected || g_stTcpConfig.sockfd <= 0) 
        {
            LOG(LOG_WARNING, "TcpSendData: not connected, caching data to send FIFO");
            if (g_stTcpConfig.Sendfifo != NULL) 
            {
                if (kfifo_put(g_stTcpConfig.Sendfifo, data, len) == 0) 
                {
                    LOG(LOG_WARNING, "TcpSendData: Send FIFO is full, dropping packet");
                }
            }
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
            return ERROR;
        }
        
        int sockfd = g_stTcpConfig.sockfd;
        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        
        // 发送数据：循环发送直到全部数据发送完成或连接中断
        ssize_t total_sent = 0;
        ssize_t bytes_sent;
        int retry_count = 0;
        
        while (total_sent < len && g_stTcpConfig.running) 
        {
            bytes_sent = send(sockfd, (char*)data + total_sent, len - total_sent, MSG_NOSIGNAL | MSG_DONTWAIT);
            
            if (bytes_sent < 0) 
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK)                            // 缓冲区已满
                {
                    /* 发送缓冲满：等可写(最多200ms)再重试,最多等 5s,避免丢帧/死循环 */
                    fd_set wfds;
                    struct timeval wtv;
                    FD_ZERO(&wfds);
                    FD_SET(sockfd, &wfds);
                    wtv.tv_sec = 0;
                    wtv.tv_usec = 200000;
                    (void)select(sockfd + 1, NULL, &wfds, NULL, &wtv);
                    if (++retry_count > 25)
                    {
                        LOG(LOG_WARNING, "TcpSendData: send buffer full >5s, drop frame");
                        return -1;   /* 注意：此处互斥量已在发送前释放，不可再 unlock */
                    }
                    continue;
                }
                else if (errno == EPIPE || errno == ECONNRESET || errno == EBADF)       // 远程主机强迫关闭了一个现有的连接
                {
                    LOG(LOG_WARNING, "TcpSendData: connection broken during send: %s", strerror(errno));
                    TcpReconnectHandler();
                    return -1;
                }
                else                                                                    // 其他错误
                {       
                    LOG(LOG_ERROR, "TcpSendData: send failed: %s", strerror(errno));
                    return -1;
                }
            }
            else if (bytes_sent == 0) 
            {
                LOG(LOG_WARNING, "TcpSendData: connection closed by peer during send");
                TcpReconnectHandler();
                return -1;
            }
            
            total_sent += bytes_sent;
        }
        
        LOG(LOG_DEBUG, "TcpSendData: successfully sent %ld bytes to server", total_sent);
        return total_sent;
    } 
    else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        // 服务端模式：根据client_fd参数决定发送方式
        if (client_fd > 0) 
        {
            // 发送到指定客户端
            int client_index = TcpFindClientBySocket(client_fd);
            if (client_index == -1) 
            {
                LOG(LOG_ERROR, "TcpSendData: client socket %d not found", client_fd);
                pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                return ERROR;
            }
            
            TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[client_index];
            
            pthread_mutex_lock(&client->client_mutex);
            
            if (!client->active || client->sockfd <= 0 || client->sockfd != client_fd) 
            {
                LOG(LOG_ERROR, "TcpSendData: client %u not connected or socket mismatch", client->client_id);
                pthread_mutex_unlock(&client->client_mutex);
                pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                return ERROR;
            }
            
            ssize_t total_sent = 0;
            ssize_t bytes_sent;
            int eagain_retry = 0;
            
            while (total_sent < len && g_stTcpConfig.running) 
            {
                bytes_sent = send(client_fd, (char*)data + total_sent, len - total_sent, MSG_NOSIGNAL | MSG_DONTWAIT);
                
                if (bytes_sent < 0) 
                {
                    if (errno == EAGAIN || errno == EWOULDBLOCK) 
                    {
                        /* 必须设上限：否则对端一直不收数据时本线程会持着
                           tcp_mutex+client_mutex 无限重试，整条 TCP 子系统（心跳/上报）都会挂死。 */
                        if (++eagain_retry > 50)      /* 50 * 10ms ≈ 500ms */
                        {
                            LOG(LOG_WARNING, "TcpSendData: client %u not draining, drop frame", client->client_id);
                            pthread_mutex_unlock(&client->client_mutex);
                            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                            return ERROR;
                        }
                        usleep(10000);
                        continue;
                    }
                    else if (errno == EPIPE || errno == ECONNRESET || errno == EBADF) 
                    {
                        LOG(LOG_WARNING, "TcpSendData: connection broken to client %u: %s", 
                            client->client_id, strerror(errno));
                        pthread_mutex_unlock(&client->client_mutex);
                        TcpDisconnectClient(client->client_id);
                        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                        return -1;
                    }
                    else 
                    {
                        LOG(LOG_ERROR, "TcpSendData: send failed to client %u: %s", 
                            client->client_id, strerror(errno));
                        pthread_mutex_unlock(&client->client_mutex);
                        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                        return -1;
                    }
                }
                else if (bytes_sent == 0) 
                {
                    LOG(LOG_WARNING, "TcpSendData: connection closed by client %u", client->client_id);
                    pthread_mutex_unlock(&client->client_mutex);
                    TcpDisconnectClient(client->client_id);
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    return -1;
                }
                
                total_sent += bytes_sent;
            }
            
            pthread_mutex_unlock(&client->client_mutex);
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
            
            //LOG(LOG_DEBUG, "TcpSendData: successfully sent %ld bytes to client %u (fd: %d)",  total_sent, client->client_id, client_fd);
            return total_sent;
        }
        else 
        {
            // client_fd = 0：广播到所有客户端
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
            
            int sent_count = 0;
            int total_clients = 0;
            
            pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
            
            for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
            {
                TCP_CLIENT_INFO *client = &g_stTcpConfig.clients[i];
                if (!client->active || client->sockfd <= 0) continue;

                total_clients++;
                uint32_t cid = client->client_id;
                int      need_disconnect = 0;
                
                pthread_mutex_lock(&client->client_mutex);
                
                LOG(LOG_DEBUG, "Broadcast: attempting to send %u bytes to client %s:%d (fd=%d)", 
                    len, client->client_ip, client->client_port, client->sockfd);
                
                ssize_t total_sent = 0;
                ssize_t bytes_sent;
                int retry = 0;
                
                while (total_sent < len && g_stTcpConfig.running && retry < 3) 
                {
                    bytes_sent = send(client->sockfd, (char*)data + total_sent, len - total_sent, 
                                    MSG_NOSIGNAL | MSG_DONTWAIT);
                    
                    if (bytes_sent < 0) 
                    {
                        if (errno == EAGAIN || errno == EWOULDBLOCK) 
                        {
                            usleep(10000);
                            retry++;
                            continue;
                        }
                        else if (errno == EPIPE || errno == ECONNRESET || errno == EBADF) 
                        {
                            LOG(LOG_WARNING, "Broadcast: send failed to client %s:%d, disconnecting: %s", 
                                client->client_ip, client->client_port, strerror(errno));
                            need_disconnect = 1;
                            break;
                        }
                        else 
                        {
                            LOG(LOG_ERROR, "Broadcast: send failed to client %s:%d: %s", 
                                client->client_ip, client->client_port, strerror(errno));
                            break;
                        }
                    }
                    else if (bytes_sent == 0) 
                    {
                        LOG(LOG_WARNING, "Broadcast: connection closed by client %s:%d", 
                            client->client_ip, client->client_port);
                        need_disconnect = 1;
                        break;
                    }
                    
                    total_sent += bytes_sent;
                    retry = 0;
                }
                
                if (total_sent == (ssize_t)len) 
                {
                    sent_count++;
                    LOG(LOG_DEBUG, "Broadcast: successfully sent to %s:%d", client->client_ip, client->client_port);
                }
                
                /* 成功路径也必须解锁：原来只在 trylock 成功时才解锁，
                   正常发送成功的客户端会把 client_mutex 永久占住（复审 C7） */
                pthread_mutex_unlock(&client->client_mutex);
                
                if (need_disconnect)
                {
                    /* 不能持有 clients_mutex 调用 TcpDisconnectClient（内部会再锁同一把 → 自死锁） */
                    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
                    TcpDisconnectClient(cid);
                    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
                }
            }
            
            pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
            
            LOG(LOG_INFO, "Broadcast: sent to %d/%d clients successfully", sent_count, total_clients);
            
            if (sent_count == 0 && total_clients > 0) 
            {
                return ERROR;
            }
            return sent_count > 0 ? SUCCESS : ERROR;
        }
    }
    
    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
    return -1;
}


/**
 * @brief 兼容性函数：保持原有TcpSendData调用方式（广播）
 * @note 此函数用于兼容现有代码,新代码应使用带client_fd参数的版本
 */
int TcpSendDataBroadcast(const uint8_t *data, uint32_t len)
{
    return TcpSendData(data, len, 0);
}

/**
 * @brief 兼容性函数：保持原有TcpSendData调用方式（服务端模式广播,客户端模式正常发送）
 * @note 此函数用于兼容现有代码,新代码应使用带client_fd参数的版本
 */
int TcpSendDataCompat(const uint8_t *data, uint32_t len)
{
    // 客户端模式：发送到服务器
    // 服务端模式：广播到所有客户端
    return TcpSendData(data, len, 0);
}






/*
*函数名称:SendCachedData
*函数功能:发送缓存在FIFO中的数据
*/
/**
 * @brief 发送缓存中的数据
 * 
 * 该函数从TCP配置的发送FIFO中获取缓存的数据并尝试发送,
 * 如果发送失败则将数据重新放回FIFO中等待下次发送机会。
 * 
 * @param void 无参数
 * @return void 无返回值
 */
void SendCachedData(void)
{
    if (g_stTcpConfig.Sendfifo == NULL) {
        return;
    }
    
    uint32_t fifo_len = kfifo_len(g_stTcpConfig.Sendfifo);
    if (fifo_len == 0) {
        return;
    }
    
    uint8_t *temp_buffer = malloc(fifo_len);
    if (temp_buffer == NULL) {
        LOG(LOG_ERROR, "SendCachedData: malloc failed");
        return;
    }
    
    kfifo_get(g_stTcpConfig.Sendfifo, temp_buffer, fifo_len);
    
    // 使用 SafeTcpSendData 发送（支持多目标）
    int sent = SafeTcpSendData(temp_buffer, fifo_len);
    if (sent < 0) {
        // 发送失败,重新放回 FIFO
        kfifo_put(g_stTcpConfig.Sendfifo, temp_buffer, fifo_len);
        LOG(LOG_WARNING, "SendCachedData: failed to send cached data, keeping in FIFO");
    } else {
        LOG(LOG_INFO, "SendCachedData: successfully sent %d bytes of cached data", sent);
    }
    
    free(temp_buffer);
}


/**
 * @brief TCP心跳检测线程函数
 * @param arg 线程参数（未使用）
 * @return 返回NULL
 */
void* tcp_heartbeat_thread(void* arg)
{
    LOG(LOG_INFO, "TCP heartbeat thread started");
    
    time_t last_heartbeat_send = 0;
    
    while (g_stTcpConfig.running) 
    {
        sleep(1);
        
        time_t now = time(NULL);
        
        // 仅在客户端模式发送心跳
        if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
        {
            // 检查是否有任何连接在线（通过多连接线程状态）
            bool any_connected = TcpHasAnyConnection();
            
            if (any_connected && (now - last_heartbeat_send >= g_stTcpConfig.heartbeat_interval))
            {
                SendHeartbeatToServer();  // 该函数内部应使用 SafeTcpSendData 发送
                last_heartbeat_send = now;
                LOG(LOG_DEBUG, "Heartbeat packet sent to server(s)");
            }
        }
        else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
        {

            if (now - last_heartbeat_send >= g_stTcpConfig.heartbeat_interval)
            {
                int client_count = TcpGetClientCount();
                LOG(LOG_DEBUG, "Sending heartbeat to %d client(s)", client_count);
                SendHeartbeatToClient();  // 服务端广播心跳
                last_heartbeat_send = now;
                LOG(LOG_DEBUG, "Heartbeat packet sent to clients");
            }

        }
    }
    
    LOG(LOG_INFO, "TCP heartbeat thread stopped");
    return NULL;
}


/**
 * @brief TCP服务器连接处理线程函数
 * 
 * 该函数负责处理TCP服务器的所有连接相关操作,包括接受新连接、
 * 监听客户端数据、管理客户端连接状态等。使用select模型来实现
 * I/O多路复用,支持多个并发客户端连接。
 * 
 * @param arg 线程参数（未使用）
 * @return void* 线程退出状态（固定返回NULL）
 */
void* tcp_server_connection_thread(void* arg)
{
    int server_fd = -1;
    fd_set readfds;
    struct timeval timeout;
    char client_ip[INET_ADDRSTRLEN];
    int max_fd;
    int activity;
    struct sockaddr_in client_addr;
    socklen_t addr_len;
    int client_fd;
    int i;
    TCP_CLIENT_INFO *client;
    uint8_t buffer[MAX_INNER_FRAME_SIZE];
    ssize_t bytes_read;
    uint8_t packet[MAX_INNER_FRAME_SIZE + 4]; // 用于添加客户端ID前缀
    time_t current_time;
    static time_t last_list_time = 0;
    
    LOG(LOG_INFO, "TCP server connection thread started");
    
    // 获取服务端socket
    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
    server_fd = g_stTcpConfig.sockfd;
    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
    
    if (server_fd <= 0) {
        LOG(LOG_ERROR, "TCP server: invalid server socket");
        return NULL;
    }
    
    while (g_stTcpConfig.running) 
    {
        FD_ZERO(&readfds);
        FD_SET(server_fd, &readfds);
        max_fd = server_fd;
        
        // 添加所有客户端socket到读集合
        pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
        for (i = 0; i < g_stTcpConfig.max_clients; i++) 
        {
            if (g_stTcpConfig.clients[i].active && g_stTcpConfig.clients[i].sockfd > 0) 
            {
                FD_SET(g_stTcpConfig.clients[i].sockfd, &readfds);
                if (g_stTcpConfig.clients[i].sockfd > max_fd) 
                {
                    max_fd = g_stTcpConfig.clients[i].sockfd;
                }
            }
        }
        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
        
        // 设置select超时（1秒）
        timeout.tv_sec = 1;
        timeout.tv_usec = 0;
        
        activity = select(max_fd + 1, &readfds, NULL, NULL, &timeout);
        
        if (activity < 0) 
        {
            if (errno != EINTR) 
            {
                LOG(LOG_ERROR, "Select error: %s", strerror(errno));
            }
            continue;
        }
        
        if (activity == 0) 
        {
            // 超时,检查客户端超时
            TcpCleanupInactiveClients();
            continue;
        }
        
        // 检查新连接
        if (FD_ISSET(server_fd, &readfds)) 
        {
            addr_len = sizeof(client_addr);
            client_fd = accept(server_fd, (struct sockaddr*)&client_addr, &addr_len);
            if (client_fd < 0) 
            {
                if (errno != EAGAIN && errno != EWOULDBLOCK) 
                {
                    LOG(LOG_ERROR, "Accept failed: %s", strerror(errno));
                }
                continue;
            }
            
            // 获取客户端IP地址
            inet_ntop(AF_INET, &client_addr.sin_addr, client_ip, INET_ADDRSTRLEN);
            
            // 设置socket为非阻塞
            int flags = fcntl(client_fd, F_GETFL, 0);
            fcntl(client_fd, F_SETFL, flags | O_NONBLOCK);
            
            // 设置socket选项（启用keepalive等）
            SetSocketBridgeOptions(client_fd);
            
            // 添加到客户端列表（此函数已修改为处理相同IP的旧连接）
            uint32_t client_id = TcpAddClient(client_fd, client_ip, ntohs(client_addr.sin_port));
            if (client_id == ERROR) 
            {
                LOG(LOG_WARNING, "Failed to add client %s:%d, closing connection", 
                    client_ip, ntohs(client_addr.sin_port));
                close(client_fd);
                continue;
            }
            
            LOG(LOG_DEBUG, "New client %u connected from %s:%d", client_id, client_ip, ntohs(client_addr.sin_port));
        }
        
        // 检查客户端数据
        pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
        for (i = 0; i < g_stTcpConfig.max_clients; i++) 
        {
            if (!g_stTcpConfig.clients[i].active || g_stTcpConfig.clients[i].sockfd <= 0)
                continue;
                
            if (FD_ISSET(g_stTcpConfig.clients[i].sockfd, &readfds)) 
            {
                client = &g_stTcpConfig.clients[i];
                
                // 读取数据
                bytes_read = recv(client->sockfd, buffer, sizeof(buffer), 0);
                
                if (bytes_read > 0) 
                {
                    //LOG(LOG_DEBUG, "Received %zd bytes from client %u", bytes_read, client->client_id);
                    // 更新活动时间
                    time_t now = time(NULL);
                    client->last_activity_time = now;
                    
                    // 将数据放入接收FIFO（添加客户端ID作为前缀）
                    if (g_stTcpConfig.Recfifo != NULL) 
                    {
                        /* 记录"FIFO 开始保持满"的时刻，用于识别消费线程卡死 */
                        static time_t s_fifo_full_since = 0;

                        memcpy(packet, &client->client_id, sizeof(client->client_id));
                        memcpy(packet + 4, buffer, bytes_read);
                        
                        uint32_t fifo_free = kfifo_lenLeft(g_stTcpConfig.Recfifo);
                        if (fifo_free >= bytes_read + 4) 
                        {
                            #ifdef RTU_DEVICE
                            /* RTU: 协议帧由 DTU_RecDataProc 解析, 不能带 4 字节 client_id 前缀,
                               否则帧跨多个 TCP 分片时前缀会插进帧中间, 造成数据错位 4 字节 */
                            kfifo_put(g_stTcpConfig.Recfifo, buffer, bytes_read);
#else
                            kfifo_put(g_stTcpConfig.Recfifo, packet, bytes_read + 4);
#endif
                            s_fifo_full_since = 0;      /* 有空间写入 → 消费者仍在工作 */
                        } 
                        else 
                        {
                            time_t now_full = time(NULL);
                            if (s_fifo_full_since == 0) s_fifo_full_since = now_full;

                            LOG(LOG_WARNING, "Receive FIFO full, dropping packet from client %u (fifo=%u, full for %lds)",
                                client->client_id, kfifo_len(g_stTcpConfig.Recfifo),
                                (long)(now_full - s_fifo_full_since));

                            /* 持续满 5 秒且没有腾出任何空间：消费线程很可能已经卡死，
                               清空 FIFO 让链路恢复，否则之后所有命令都会被永久丢弃 */
                            if (now_full - s_fifo_full_since >= 5) 
                            {
                                LOG(LOG_ERROR, "Receive FIFO stalled for %lds, clearing to recover (consumer thread blocked?)",
                                    (long)(now_full - s_fifo_full_since));
                                kfifo_clear(g_stTcpConfig.Recfifo);
                                s_fifo_full_since = 0;
                            }
                        }
                    }
                    
                    LOG(LOG_DEBUG, "Received %ld bytes from %s:%d", bytes_read, client->client_ip, client->client_port);
                } 
                else if (bytes_read == 0) 
                {
                    // 客户端主动断开连接
                    LOG(LOG_INFO, "Client %u disconnected (recv returned 0)", client->client_id);
                    // 断开客户端（此函数内部会修改clients数组,可能影响遍历）
                    uint32_t disconnected_id = client->client_id;
                    pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
                    TcpDisconnectClient(disconnected_id);
                    // 重新加锁并重新开始循环（因为数组可能已变）
                    pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
                    // 由于我们改变了循环,简单的做法是重新从0开始
                    i = -1; // 循环结束后i++会变成0
                    continue;
                } 
                else 
                {
                    // 接收错误
                    if (errno != EAGAIN && errno != EWOULDBLOCK) 
                    {
                        LOG(LOG_ERROR, "Receive error from client %u: %s (errno=%d)", 
                            client->client_id, strerror(errno), errno);
                        uint32_t error_id = client->client_id;
                        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
                        TcpDisconnectClient(error_id);
                        pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
                        i = -1; // 重新开始
                        continue;
                    }
                }
            }
        }
        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
        
        // 定期列出客户端（每分钟一次）
        current_time = time(NULL);
        if (current_time - last_list_time > 60)
        {
            TcpListClients();
            last_list_time = current_time;
        }
    }
    
    LOG(LOG_INFO, "TCP server connection thread stopped");
    return NULL;
}

/*
*函数名称:tcp_client_connection_thread
// 已废弃,由 tcp_multi_client_thread 替代
*函数功能:TCP客户端连接管理线程
*/
/**
 * @brief TCP客户端连接线程函数
 * @param arg 线程参数（未使用）
 * @return void* 线程退出状态（始终返回NULL）
 */
void* tcp_client_connection_thread(void* arg)
{
    LOG(LOG_INFO, "TCP client connection thread started");
    
    // 初始等待时间
    if (g_stTcpConfig.retry_count == 0) 
    {
        LOG(LOG_INFO, "Initial delay for stability");
        sleep(2);
    }
    
    while (g_stTcpConfig.running) 
    {
        pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
        bool need_reconnect = !g_stTcpConfig.connected;
        uint32_t current_retry_count = g_stTcpConfig.retry_count;
        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        
        if (need_reconnect) 
        {
            // 指数退避算法
            unsigned int backoff_delay = g_stTcpConfig.reconnect_interval;
            if (current_retry_count > 0) 
            {
                backoff_delay = backoff_delay * (1 << (current_retry_count - 1));
                backoff_delay = (backoff_delay > 300) ? 300 : backoff_delay;
                LOG(LOG_INFO, "Reconnect attempt %u, backoff delay: %u seconds", current_retry_count, backoff_delay);
                
                sleep(backoff_delay);
            }
            
            pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
            g_stTcpConfig.state = TCP_STATE_CONNECTING;
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
            
            LOG(LOG_INFO, "TCP client attempting to connect to %s:%d (mode: %s)", 
                g_stTcpConfig.server_ip, g_stTcpConfig.server_port,
                g_stTcpConfig.connect_ip_mode == 1 ? "IP" : "DOMAIN");
            
            int new_sockfd = -1;
            
            // 根据配置选择连接方式
            if (g_stTcpConfig.connect_ip_mode == 1) 
            {
                // 方式1：直接使用IP地址（原方式）
                new_sockfd = socket(AF_INET, SOCK_STREAM, 0);
                if (new_sockfd < 0) 
                {
                    LOG(LOG_ERROR, "TCP client socket creation failed: %s", strerror(errno));
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.retry_count++;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    continue;
                }
                
                // 设置socket选项
                int keepalive = 1;
                setsockopt(new_sockfd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
                
                struct timeval timeout;
                timeout.tv_sec = 10;
                timeout.tv_usec = 0;
                setsockopt(new_sockfd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
                setsockopt(new_sockfd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
                
                // 连接服务器
                struct sockaddr_in server_addr;
                server_addr.sin_family = AF_INET;
                server_addr.sin_port = htons(g_stTcpConfig.server_port);
                
                if (inet_pton(AF_INET, g_stTcpConfig.server_ip, &server_addr.sin_addr) <= 0) 
                {
                    LOG(LOG_ERROR, "TCP client invalid address: %s", g_stTcpConfig.server_ip);
                    close(new_sockfd);
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.retry_count++;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    continue;
                }
                
                if (connect(new_sockfd, (struct sockaddr *)&server_addr, sizeof(server_addr)) < 0) 
                {
                    LOG(LOG_WARNING, "TCP client connection failed to %s:%d: %s", 
                        g_stTcpConfig.server_ip, g_stTcpConfig.server_port, strerror(errno));
                    close(new_sockfd);
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.retry_count++;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    continue;
                }
            } 
            else 
            {
                // 方式2：使用域名解析
                struct addrinfo hints, *res, *rp;
                char port_str[8];
                
                memset(&hints, 0, sizeof(hints));
                hints.ai_family = AF_UNSPEC;      // 允许 IPv4 或 IPv6
                hints.ai_socktype = SOCK_STREAM;  // TCP 流式套接字
                hints.ai_flags = 0;
                hints.ai_protocol = 0;
                
                snprintf(port_str, sizeof(port_str), "%d", g_stTcpConfig.server_port);
                
                int err = getaddrinfo(g_stTcpConfig.server_ip, port_str, &hints, &res);
                if (err != 0) 
                {
                    LOG(LOG_ERROR, "TCP client getaddrinfo failed for %s: %s", 
                        g_stTcpConfig.server_ip, gai_strerror(err));
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.retry_count++;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    continue;
                }
                
                // 遍历返回的地址列表,尝试连接
                for (rp = res; rp != NULL; rp = rp->ai_next) 
                {
                    new_sockfd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
                    if (new_sockfd < 0) 
                    {
                        continue;   // 创建失败,尝试下一个地址
                    }
                    
                    // 设置 socket 选项
                    int keepalive = 1;
                    setsockopt(new_sockfd, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
                    
                    struct timeval timeout;
                    timeout.tv_sec = 10;
                    timeout.tv_usec = 0;
                    setsockopt(new_sockfd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
                    setsockopt(new_sockfd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
                    
                    // 尝试连接
                    if (connect(new_sockfd, rp->ai_addr, rp->ai_addrlen) == 0) 
                    {
                        break;  // 连接成功,跳出循环
                    }
                    
                    // 连接失败,关闭 socket 继续尝试下一个地址
                    close(new_sockfd);
                    new_sockfd = -1;
                }
                
                freeaddrinfo(res);  // 释放地址信息
                
                if (new_sockfd < 0) 
                {
                    LOG(LOG_WARNING, "TCP client connection failed to %s:%d (all addresses tried)", 
                        g_stTcpConfig.server_ip, g_stTcpConfig.server_port);
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.retry_count++;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    continue;
                }
            }
            
            // 连接成功,设置桥接选项
            if (SetSocketBridgeOptions(new_sockfd) != SUCCESS) 
            {
                LOG(LOG_WARNING, "Failed to set bridge options, but continuing...");
            }
            
            // 更新连接状态
            pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
            
            if (g_stTcpConfig.sockfd > 0) 
            {
                int old_fd = g_stTcpConfig.sockfd;
                g_stTcpConfig.sockfd = -1;
                pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                
                close(old_fd);
                
                pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
            }
            
            g_stTcpConfig.sockfd = new_sockfd;
            g_stTcpConfig.connected = true;
            g_stTcpConfig.state = TCP_STATE_CONNECTED;
            g_stTcpConfig.last_connect_time = time(NULL);
            g_stTcpConfig.retry_count = 0;
            
            // 清空发送FIFO
            if (g_stTcpConfig.Sendfifo != NULL) 
            {
                kfifo_clear(g_stTcpConfig.Sendfifo);
                LOG(LOG_INFO, "Cleared send FIFO for new connection");
            }
            
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
            
            LOG(LOG_DEBUG, "TCP client connected successfully to %s:%d", 
                g_stTcpConfig.server_ip, g_stTcpConfig.server_port);
            ResetLastRecvTime();
            
            // 短暂等待
            usleep(100000);
            
            // 发送缓存的数据
            SendCachedData();
        } 
        else 
        {
            // 检查连接状态
            int conn_status = CheckTcpConnection();
            if (conn_status <= 0) 
            {
                LOG(LOG_WARNING, "TCP client connection lost");
                TcpReconnectHandler();
            }
            usleep(500000);
        }
    }
    
    LOG(LOG_INFO, "TCP client connection thread stopped");
    return NULL;
}


/**
 * @brief TCP数据接收线程函数
 * // 已废弃,由 tcp_multi_client_thread 替代
 * 该线程负责在客户端模式下接收TCP连接的数据,处理数据接收、错误处理、
 * 连接状态监控和自动重连等功能。仅在TCP_MODE_CLIENT模式下工作。
 * 
 * @param arg 线程参数（未使用）
 * @return void* 线程退出状态（固定返回NULL）
 */
/**
 * @brief TCP数据接收线程（客户端模式）
 */
void* tcp_data_thread(void* arg)
{
    uint8_t buffer[4096];
    ssize_t bytes_received;
    
    LOG(LOG_INFO, "TCP data thread started (client mode)");
    
    while (g_stTcpConfig.running) 
    {
        if (g_stTcpConfig.mode != TCP_MODE_CLIENT) 
        {
            usleep(1000000);
            continue;
        }
        
        pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
        int current_sockfd = g_stTcpConfig.sockfd;
        bool current_connected = g_stTcpConfig.connected;
        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        
        if (!current_connected || current_sockfd <= 0) 
        {
            usleep(200000);
            continue;
        }
        
        // 接收数据
        bytes_received = recv(current_sockfd, buffer, sizeof(buffer) - 1, MSG_DONTWAIT);
        
        if (bytes_received > 0) 
        {
            //LOG(LOG_DEBUG, "Received %zd bytes from TCP server", bytes_received);
            //LOG_ARRAY(LOG_DEBUG, buffer, bytes_received, "%02x");
            UpdateLastRecvTime();
            
            // 将数据放入接收FIFO（添加0作为客户端ID,表示来自服务器）
            if (g_stTcpConfig.Recfifo != NULL) 
            {
                uint8_t packet[4096 + 4];
                uint32_t client_id = 0; // 来自服务器
                memcpy(packet, &client_id, sizeof(client_id));
                memcpy(packet + 4, buffer, bytes_received);
                
                if (kfifo_lenLeft(g_stTcpConfig.Recfifo) >= bytes_received + 4) 
                {
                    #ifdef RTU_DEVICE
                /* RTU: 不带 client_id 前缀（同上） */
                kfifo_put(g_stTcpConfig.Recfifo, buffer, bytes_received);
#else
                kfifo_put(g_stTcpConfig.Recfifo, packet, bytes_received + 4);
#endif
                } 
                else 
                {
                    LOG(LOG_WARNING, "Receive FIFO full, dropping packet");
                }
            }
        } 
        else if (bytes_received == 0) 
        {
            LOG(LOG_WARNING, "TCP connection closed by server");
            TcpReconnectHandler();
        } 
        else if (errno != EAGAIN && errno != EWOULDBLOCK) 
        {
            LOG(LOG_WARNING, "TCP receive error: %s", strerror(errno));
        }
        
        // 检查超时
        CheckAndHandleTimeout();
        usleep(10000);
    }
    
    LOG(LOG_INFO, "TCP data thread stopped");
    return NULL;
}

/*
*函数名称:InitTcpCommunication
*函数功能:改进的TCP通信初始化
*/
int InitTcpCommunication(void)
{
    int ret = 0;

    // 检查TCP模式
    if (g_stTcpConfig.mode == TCP_MODE_NONE) 
    {
        LOG(LOG_INFO, "TCP communication disabled by configuration");
        return SUCCESS;
    }

    // 初始化互斥锁
    if (!g_stTcpConfig.tcp_mutex_initialized) 
    {
        pthread_mutexattr_t attr;
        pthread_mutexattr_init(&attr);
        pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ERRORCHECK);
        
        if (pthread_mutex_init(&g_stTcpConfig.tcp_mutex, &attr) != 0) 
        {
            LOG(LOG_ERROR, "TCP mutex initialization failed: %s", strerror(errno));
            pthread_mutexattr_destroy(&attr);
            return ERROR;
        }
        pthread_mutexattr_destroy(&attr);
        g_stTcpConfig.tcp_mutex_initialized = true;
        LOG(LOG_DEBUG, "TCP mutex initialized");
    }
    
    // 初始化客户端列表互斥锁
    if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        pthread_mutex_init(&g_stTcpConfig.clients_mutex, NULL);
    }
    
    // 创建FIFO
    if (g_stTcpConfig.Recfifo == NULL) 
    {
        g_stTcpConfig.Recfifo = kfifo_init(MAX_FIFO_LEN);
        if (g_stTcpConfig.Recfifo == NULL) 
        {
            LOG(LOG_ERROR, "TCP Recfifo initialization failed");
            return ERROR;
        }
        LOG(LOG_DEBUG, "TCP Recfifo initialized");
    } 
    else 
    {
        kfifo_clear(g_stTcpConfig.Recfifo);
        LOG(LOG_DEBUG, "TCP Recfifo cleared for reuse");
    }
    
    if (g_stTcpConfig.Sendfifo == NULL) 
    {
        g_stTcpConfig.Sendfifo = kfifo_init(MAX_FIFO_LEN);
        if (g_stTcpConfig.Sendfifo == NULL) 
        {
            LOG(LOG_ERROR, "TCP Sendfifo initialization failed");
            if (g_stTcpConfig.Recfifo != NULL) 
            {
                kfifo_free(g_stTcpConfig.Recfifo);
                g_stTcpConfig.Recfifo = NULL;
            }
            return ERROR;
        }
        LOG(LOG_DEBUG, "TCP Sendfifo initialized");
    } 
    else 
    {
        kfifo_clear(g_stTcpConfig.Sendfifo);
        LOG(LOG_DEBUG, "TCP Sendfifo cleared for reuse");
    }
    
    // 设置默认参数
    if (g_stTcpConfig.reconnect_interval == 0) 
    {
        g_stTcpConfig.reconnect_interval = 5;
    }
    if (g_stTcpConfig.heartbeat_interval == 0) 
    {
        g_stTcpConfig.heartbeat_interval = 5;
    }
    if (g_stTcpConfig.bridge_timeout_ms == 0) 
    {
        g_stTcpConfig.bridge_timeout_ms = 5000;
    }
    if (g_stTcpConfig.max_retry_count == 0) 
    {
        g_stTcpConfig.max_retry_count = 10;
    }
    // 新增：连接模式默认值
    if (g_stTcpConfig.connect_ip_mode == 0) 
    {
        g_stTcpConfig.connect_ip_mode = 1;   // 默认为IP模式
    }
    
    // 服务端多客户端配置
    if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        if (g_stTcpConfig.max_clients == 0) 
        {
            g_stTcpConfig.max_clients = 1;   /* 单客户端模式 */
        }
        if (g_stTcpConfig.client_timeout_seconds == 0) 
        {
            g_stTcpConfig.client_timeout_seconds = 300;
        }
        
        // 分配客户端数组
        g_stTcpConfig.clients = calloc(g_stTcpConfig.max_clients, sizeof(TCP_CLIENT_INFO));
        if (g_stTcpConfig.clients == NULL) 
        {
            LOG(LOG_ERROR, "Failed to allocate client array");
            return ERROR;
        }
        
        // 初始化客户端数组
        for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
        {
            g_stTcpConfig.clients[i].sockfd = -1;
            g_stTcpConfig.clients[i].active = false;
        }
        
        g_stTcpConfig.current_clients = 0;
        g_stTcpConfig.next_client_id = 1;
        
        LOG(LOG_DEBUG, "Server mode: max_clients=%d, client_timeout=%d", 
            g_stTcpConfig.max_clients, g_stTcpConfig.client_timeout_seconds);
    }
    
    // 初始化5秒超时机制参数
    if (g_stTcpConfig.timeout_seconds == 0) 
    {
        g_stTcpConfig.timeout_seconds = 5;
    }
    g_stTcpConfig.last_recv_time = 0;
    g_stTcpConfig.total_bytes_received = 0;
    g_stTcpConfig.total_packets_received = 0;
    g_stTcpConfig.error_count = 0;
    
    g_stTcpConfig.running = true;
    g_stTcpConfig.connected = false;
    g_stTcpConfig.state = TCP_STATE_DISCONNECTED;
    g_stTcpConfig.sockfd = -1;
    g_stTcpConfig.retry_count = 0;
    
    // 重置线程ID
    g_stTcpConfig.thread_id = 0;
    g_stTcpConfig.data_thread_id = 0;
    g_stTcpConfig.heartbeat_thread_id = 0;
    g_stTcpConfig.dataprocthread_id = 0;
    
    // 初始化客户端重启检测器
    memset(&g_client_restart_detector, 0, sizeof(g_client_restart_detector));
    g_client_restart_detector.client_recently_restarted = false;
    g_client_restart_detector.packets_discarded = 0;
    g_client_restart_detector.last_valid_data_time = 0;
    g_client_restart_detector.last_crash_time = 0;
    g_client_restart_detector.crash_count = 0;

    // 根据模式初始化
    if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        // 服务端模式
        LOG(LOG_INFO, "Initializing TCP server on port %d", g_stTcpConfig.local_port);
        
        // 确保客户端相关结构不被使用
        g_stTcpConfig.target_count = 0;
        if (g_stTcpConfig.conn_mutex_initialized) 
        {
            pthread_mutex_destroy(&g_stTcpConfig.conn_mutex);
            g_stTcpConfig.conn_mutex_initialized = false;
        }
        
        g_stTcpConfig.sockfd = tcp_server_init(g_stTcpConfig.local_port);
        if (g_stTcpConfig.sockfd < 0) 
        {
            LOG(LOG_ERROR, "TCP server initialization failed");
            goto error_cleanup;
        }
        
        LOG(LOG_DEBUG, "TCP server socket created, fd: %d", g_stTcpConfig.sockfd);
        
        // 设置服务端socket选项
        SetSocketBridgeOptions(g_stTcpConfig.sockfd);
        
        // 创建服务端连接线程
        ret = pthread_create(&g_stTcpConfig.thread_id, NULL, tcp_server_connection_thread, NULL);
        if (ret != 0) 
        {
            LOG(LOG_ERROR, "TCP server connection thread creation failed: %s", strerror(ret));
            goto error_cleanup;
        }
        
        LOG(LOG_DEBUG, "TCP server connection thread created, ID: %lu", g_stTcpConfig.thread_id);
        
    } 
    else if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        if (g_stTcpConfig.target_count == 0) {
            LOG(LOG_ERROR, "TCP client mode but no targets configured");
            goto error_cleanup;
        }
        // 客户端模式
        LOG(LOG_INFO, "Initializing TCP client with %d target(s)", g_stTcpConfig.target_count);
        g_stTcpConfig.sockfd = -1;  // 主socket不再使用
        
        // 初始化连接状态数组
        for (int i = 0; i < g_stTcpConfig.target_count; i++) {
            g_stTcpConfig.conn_state[i].sockfd = -1;
            g_stTcpConfig.conn_state[i].connected = false;
            g_stTcpConfig.conn_state[i].last_recv_time = 0;
            g_stTcpConfig.conn_state[i].retry_count = 0;
            g_stTcpConfig.conn_state[i].last_connect_attempt = 0;
        }
        
        // 初始化连接互斥锁
        pthread_mutex_init(&g_stTcpConfig.conn_mutex, NULL);
        g_stTcpConfig.conn_mutex_initialized = true;
        
        // 创建多客户端连接/数据线程
        ret = pthread_create(&g_stTcpConfig.thread_id, NULL, tcp_multi_client_thread, NULL);
        if (ret != 0) {
            LOG(LOG_ERROR, "TCP multi-client thread creation failed: %s", strerror(ret));
            goto error_cleanup;
        }
        LOG(LOG_DEBUG, "TCP multi-client thread created, ID: %lu", g_stTcpConfig.thread_id);
    }
    
    // // 创建数据接收线程（仅客户端需要）
    // if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    // {
    //     ret = pthread_create(&g_stTcpConfig.data_thread_id, NULL, tcp_data_thread, NULL);
    //     if (ret != 0) 
    //     {
    //         LOG(LOG_ERROR, "TCP data thread creation failed: %s", strerror(ret));
    //         goto error_cleanup;
    //     }
    //     LOG(LOG_DEBUG, "TCP data thread created, ID: %lu", g_stTcpConfig.data_thread_id);
    // }
    
    // 创建心跳线程
    if (g_stTcpConfig.heartbeat_interval > 0) 
    {
        ret = pthread_create(&g_stTcpConfig.heartbeat_thread_id, NULL, tcp_heartbeat_thread, NULL);
        if (ret != 0) 
        {
            LOG(LOG_WARNING, "TCP heartbeat thread creation failed: %s", strerror(ret));
        } 
        else 
        {
            LOG(LOG_DEBUG, "TCP heartbeat thread created, ID: %lu", g_stTcpConfig.heartbeat_thread_id);
        }
    }
    
    // 创建数据处理线程
    ret = pthread_create(&g_stTcpConfig.dataprocthread_id, NULL, (void*)tcp_recData_task, (void*)g_stTcpConfig.Recfifo);
    if (ret != 0) 
    {
        LOG(LOG_ERROR, "TCP data processing thread creation failed: %s", strerror(ret));
        goto error_cleanup;
    }
    
    LOG(LOG_DEBUG, "TCP data processing thread created, ID: %lu", g_stTcpConfig.dataprocthread_id);
    
    LOG(LOG_INFO, "TCP communication initialized successfully in %s mode", g_stTcpConfig.mode == TCP_MODE_SERVER ? "SERVER" : "CLIENT");
    
    // 记录初始化参数
    LOG(LOG_DEBUG, "=== TCP Configuration ===");
    LOG(LOG_DEBUG, "  Mode: %s", g_stTcpConfig.mode == TCP_MODE_SERVER ? "SERVER" : "CLIENT");
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        LOG(LOG_DEBUG, "  Server IP: %s", g_stTcpConfig.server_ip);
        LOG(LOG_DEBUG, "  Server Port: %d", g_stTcpConfig.server_port);
    }
    LOG(LOG_DEBUG, "  Local Port: %d", g_stTcpConfig.local_port);
    if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
    {
        LOG(LOG_DEBUG, "  Max Clients: %d", g_stTcpConfig.max_clients);
        LOG(LOG_DEBUG, "  Client Timeout: %d seconds", g_stTcpConfig.client_timeout_seconds);
    }
    LOG(LOG_DEBUG, "  Reconnect interval: %u seconds", g_stTcpConfig.reconnect_interval);
    LOG(LOG_DEBUG, "  Heartbeat interval: %u seconds", g_stTcpConfig.heartbeat_interval);
    LOG(LOG_DEBUG, "  Bridge timeout: %u ms", g_stTcpConfig.bridge_timeout_ms);
    LOG(LOG_DEBUG, "  Max retry count: %u", g_stTcpConfig.max_retry_count);
    LOG(LOG_DEBUG, "  Data timeout: %u seconds", g_stTcpConfig.timeout_seconds);
    LOG(LOG_DEBUG, "  Keepalive: %s", g_stTcpConfig.enable_keepalive ? "enabled" : "disabled");
    LOG(LOG_DEBUG, "  Quick ACK: %s", g_stTcpConfig.enable_quick_ack ? "enabled" : "disabled");
    LOG(LOG_DEBUG, "  Socket FD: %d", g_stTcpConfig.sockfd);
    LOG(LOG_DEBUG, "  Connected: %s", g_stTcpConfig.connected ? "true" : "false");
    LOG(LOG_DEBUG, "  Running: %s", g_stTcpConfig.running ? "true" : "false");
    LOG(LOG_DEBUG, "==========================");
    
    return SUCCESS;
    
error_cleanup:
    LOG(LOG_ERROR, "TCP communication initialization failed");
    g_stTcpConfig.running = false;
    StopTcpCommunication();
    return ERROR;
}


/**
 * @brief 停止TCP通信功能
 * 
 * 该函数负责安全地停止TCP通信,包括关闭socket连接、停止相关线程、
 * 清理资源等操作。使用静态变量防止重复执行。
 * 
 * @return void 无返回值
 */
void StopTcpCommunication(void)
{
    static bool stopping = false;
    
    if (stopping) 
    {
        return;
    }
    stopping = true;
    
    LOG(LOG_INFO, "Stopping TCP communication...");
    
    // 设置运行标志为false
    g_stTcpConfig.running = false;
    
    usleep(100000);
    
    // 安全关闭主socket连接
    int sockfd_to_close = -1;
    
    if (g_stTcpConfig.tcp_mutex_initialized) 
    {
        pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
        sockfd_to_close = g_stTcpConfig.sockfd;
        g_stTcpConfig.sockfd = -1;
        g_stTcpConfig.connected = false;
        g_stTcpConfig.state = TCP_STATE_DISCONNECTED;
        pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
    } 
    else 
    {
        sockfd_to_close = g_stTcpConfig.sockfd;
        g_stTcpConfig.sockfd = -1;
        g_stTcpConfig.connected = false;
        g_stTcpConfig.state = TCP_STATE_DISCONNECTED;
    }
    
    // 关闭服务端监听socket
    if (sockfd_to_close > 0) 
    {
        shutdown(sockfd_to_close, SHUT_RDWR);
        close(sockfd_to_close);
        LOG(LOG_DEBUG, "TCP socket closed: %d", sockfd_to_close);
    }
    
    // 关闭所有客户端连接（服务端模式）
    if (g_stTcpConfig.mode == TCP_MODE_SERVER && g_stTcpConfig.clients != NULL) 
    {
        pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
        for (int i = 0; i < g_stTcpConfig.max_clients; i++) 
        {
            if (g_stTcpConfig.clients[i].active && g_stTcpConfig.clients[i].sockfd > 0) 
            {
                shutdown(g_stTcpConfig.clients[i].sockfd, SHUT_RDWR);
                close(g_stTcpConfig.clients[i].sockfd);
                g_stTcpConfig.clients[i].sockfd = -1;
                g_stTcpConfig.clients[i].active = false;
            }
        }
        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
        /* 数组和互斥锁不能在这里释放/销毁：下面 join 之前线程可能仍在访问（复审 C7） */
    }
    
    // 等待并停止所有TCP相关线程
    struct timespec timeout;
    clock_gettime(CLOCK_REALTIME, &timeout);
    timeout.tv_sec += 2;
    
    if (g_stTcpConfig.thread_id != 0) 
    {
        pthread_timedjoin_np(g_stTcpConfig.thread_id, NULL, &timeout);
        g_stTcpConfig.thread_id = 0;
    }
    
    if (g_stTcpConfig.data_thread_id != 0) 
    {
        pthread_timedjoin_np(g_stTcpConfig.data_thread_id, NULL, &timeout);
        g_stTcpConfig.data_thread_id = 0;
    }
    
    if (g_stTcpConfig.heartbeat_thread_id != 0) 
    {
        pthread_timedjoin_np(g_stTcpConfig.heartbeat_thread_id, NULL, &timeout);
        g_stTcpConfig.heartbeat_thread_id = 0;
    }
    
    if (g_stTcpConfig.dataprocthread_id != 0) 
    {
        pthread_timedjoin_np(g_stTcpConfig.dataprocthread_id, NULL, &timeout);
        g_stTcpConfig.dataprocthread_id = 0;
    }
    
    /* 所有 TCP 线程都 join 完之后再释放客户端数组、销毁客户端互斥锁 */
    if (g_stTcpConfig.mode == TCP_MODE_SERVER && g_stTcpConfig.clients != NULL)
    {
        for (int i = 0; i < g_stTcpConfig.max_clients; i++)
        {
            pthread_mutex_destroy(&g_stTcpConfig.clients[i].client_mutex);
        }
        pthread_mutex_lock(&g_stTcpConfig.clients_mutex);
        free(g_stTcpConfig.clients);
        g_stTcpConfig.clients = NULL;
        pthread_mutex_unlock(&g_stTcpConfig.clients_mutex);
        pthread_mutex_destroy(&g_stTcpConfig.clients_mutex);
    }

    // 销毁TCP互斥锁资源
    if (g_stTcpConfig.tcp_mutex_initialized) 
    {
        int trylock_result = pthread_mutex_trylock(&g_stTcpConfig.tcp_mutex);
        if (trylock_result == 0) 
        {
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        }
        pthread_mutex_destroy(&g_stTcpConfig.tcp_mutex);
        g_stTcpConfig.tcp_mutex_initialized = false;
        LOG(LOG_DEBUG, "TCP mutex destroyed");
    }
    
    stopping = false;
    LOG(LOG_INFO, "TCP communication stopped");

    // 销毁连接互斥锁
    if (g_stTcpConfig.conn_mutex_initialized) {
        pthread_mutex_destroy(&g_stTcpConfig.conn_mutex);
        g_stTcpConfig.conn_mutex_initialized = false;
    }
}


/**
 * @brief 设置套接字桥接选项,配置TCP连接的各种参数以优化网络通信
 * 
 * 该函数为指定的套接字设置TCP_NODELAY、SO_KEEPALIVE、TCP_KEEPIDLE、
 * TCP_KEEPINTVL和TCP_KEEPCNT等选项,以提高网络连接的性能和稳定性。
 * 
 * @param sockfd 套接字文件描述符
 * @return int 成功返回SUCCESS,失败返回ERROR
 *         当至少有一个选项设置成功时返回SUCCESS,否则返回ERROR
 */
int SetSocketBridgeOptions(int sockfd)
{
    int optval;
    socklen_t optlen = sizeof(optval);
    
    // 更严格的socket验证
    if (sockfd <= 0) 
    {
        LOG(LOG_ERROR, "SetSocketBridgeOptions: invalid socket fd %d", sockfd);
        return ERROR;
    }
    
    // 检查socket是否仍然有效
    struct sockaddr_in test_addr;
    socklen_t test_len = sizeof(test_addr);
    if (getpeername(sockfd, (struct sockaddr*)&test_addr, &test_len) < 0) 
    {
        LOG(LOG_ERROR, "SetSocketBridgeOptions: socket not connected, getpeername failed: %s", strerror(errno));
        return ERROR;
    }
    
    // 设置选项时逐个检查,避免在无效socket上操作
    int options_set = 0;
    
    // 1. 设置TCP_NODELAY - 禁用Nagle算法,减少小数据包延迟
    optval = 1;
    if (setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &optval, optlen) == 0) 
    {
        options_set++;
    } 
    else 
    {
        LOG(LOG_WARNING, "Set TCP_NODELAY failed: %s", strerror(errno));
    }
    
    // 2. 设置SO_KEEPALIVE - 启用TCP保活机制
    optval = 1;
    if (setsockopt(sockfd, SOL_SOCKET, SO_KEEPALIVE, &optval, optlen) == 0) 
    {
        options_set++;
    } 
    else 
    {
        LOG(LOG_WARNING, "Set SO_KEEPALIVE failed: %s", strerror(errno));
    }
    
    // 3. 设置TCP_KEEPIDLE - 连接空闲多长时间后开始发送保活探测包
    optval = 30;
    if (setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPIDLE, &optval, optlen) == 0) 
    {
        options_set++;
    } 
    else 
    {
        LOG(LOG_WARNING, "Set TCP_KEEPIDLE failed: %s", strerror(errno));
    }
    
    // 4. 设置TCP_KEEPINTVL - 保活探测包发送间隔时间
    optval = 5;
    if (setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPINTVL, &optval, optlen) == 0) 
    {
        options_set++;
    } 
    else 
    {
        LOG(LOG_WARNING, "Set TCP_KEEPINTVL failed: %s", strerror(errno));
    }
    
    // 5. 设置TCP_KEEPCNT - 保活探测包最大重试次数
    optval = 3;
    if (setsockopt(sockfd, IPPROTO_TCP, TCP_KEEPCNT, &optval, optlen) == 0) 
    {
        options_set++;
    } 
    else 
    {
        LOG(LOG_WARNING, "Set TCP_KEEPCNT failed: %s", strerror(errno));
    }

    // 6. 设置 TCP_USER_TIMEOUT - 未确认数据最长保留时间,半开连接快速失败
    optval = 15000;   /* 15 秒 */
#ifdef TCP_USER_TIMEOUT
    if (setsockopt(sockfd, IPPROTO_TCP, TCP_USER_TIMEOUT, &optval, optlen) == 0)
    {
        options_set++;
    }
    else
    {
        LOG(LOG_WARNING, "Set TCP_USER_TIMEOUT failed: %s", strerror(errno));
    }
#endif
    
    LOG(LOG_DEBUG, "Socket bridge options set successfully for fd %d (%d options applied)", sockfd, options_set);
    return (options_set > 0) ? SUCCESS : ERROR;
}

/**
 * @brief 重置重试计数器
 */
void ResetRetryCount(void)
{
    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
    g_stTcpConfig.retry_count = 0;
    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
}

/**
 * @brief 安全的TCP数据发送函数,针对网桥环境优化
 */
int SafeTcpSendData(const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0) {
        LOG(LOG_ERROR, "SafeTcpSendData: invalid parameters");
        return ERROR;
    }
    
    // 快速检查运行状态
    if (!g_stTcpConfig.running) {
        return ERROR;
    }
    
    // 客户端模式
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) {
        pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
        
        // 检查是否有任何连接在线
        bool any_connected = false;
        for (int i = 0; i < g_stTcpConfig.target_count; i++) {
            if (g_stTcpConfig.conn_state[i].connected) {
                any_connected = true;
                break;
            }
        }
        
        if (!any_connected) {
            // 无连接,缓存数据
            LOG(LOG_WARNING, "SafeTcpSendData: no connected targets, caching data");
            if (g_stTcpConfig.Sendfifo != NULL) {
                if (kfifo_put(g_stTcpConfig.Sendfifo, data, len) == 0) {
                    LOG(LOG_WARNING, "SafeTcpSendData: Send FIFO is full, dropping packet");
                } else {
                    LOG(LOG_DEBUG, "SafeTcpSendData: %u bytes cached in FIFO", len);
                }
            }
            pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
            return ERROR;
        }
        
        // 向所有在线目标发送
        int success_count = 0;
        int total_sent_to_all = 0;
        
        for (int i = 0; i < g_stTcpConfig.target_count; i++) {
            if (!g_stTcpConfig.conn_state[i].connected) continue;
            
            int fd = g_stTcpConfig.conn_state[i].sockfd;
            ssize_t total_sent = 0;
            int retry_count = 0;
            const int max_retry = 3;
            
            while (total_sent < len && g_stTcpConfig.running && retry_count < max_retry) {
                ssize_t bytes_sent = send(fd, (char*)data + total_sent, len - total_sent, 
                                         MSG_NOSIGNAL | MSG_DONTWAIT);
                
                if (bytes_sent < 0) {
                    if (errno == EAGAIN || errno == EWOULDBLOCK) {
                        /* 发送缓冲满：等可写(最多200ms)后重试,累计最多 5s,避免丢帧 */
                        fd_set wfds;
                        struct timeval wtv;
                        FD_ZERO(&wfds);
                        FD_SET(fd, &wfds);
                        wtv.tv_sec = 0;
                        wtv.tv_usec = 200000;
                        (void)select(fd + 1, NULL, &wfds, NULL, &wtv);
                        if (++retry_count > 25) {
                            LOG(LOG_WARNING, "SafeTcpSendData: target %d send buffer full >5s, dropping frame", i);
                            break;
                        }
                        continue;
                    }
                    else if (errno == EPIPE || errno == ECONNRESET || errno == EBADF) {
                        LOG(LOG_WARNING, "SafeTcpSendData: connection broken to target %d: %s", i, strerror(errno));
                        // 标记该连接为断开（由连接线程处理）
                        close(fd);
                        g_stTcpConfig.conn_state[i].sockfd = -1;
                        g_stTcpConfig.conn_state[i].connected = false;
                        g_stTcpConfig.conn_state[i].last_connect_attempt = time(NULL);
                        break;
                    }
                    else {
                        LOG(LOG_ERROR, "SafeTcpSendData: send failed to target %d: %s", i, strerror(errno));
                        break;
                    }
                }
                else if (bytes_sent == 0) {
                    LOG(LOG_WARNING, "SafeTcpSendData: connection closed by peer (target %d)", i);
                    close(fd);
                    g_stTcpConfig.conn_state[i].sockfd = -1;
                    g_stTcpConfig.conn_state[i].connected = false;
                    g_stTcpConfig.conn_state[i].last_connect_attempt = time(NULL);
                    break;
                }
                
                total_sent += bytes_sent;
                retry_count = 0; // 重置重试计数
            }
            
            if (total_sent == len) {
                success_count++;
                total_sent_to_all += total_sent;
            }
        }
        
        pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
        
        // 只要至少有一个目标发送成功,就返回发送长度
        if (success_count > 0) {
            LOG(LOG_DEBUG, "SafeTcpSendData: successfully sent to %d target(s)", success_count);
            return len;
        } else {
            LOG(LOG_WARNING, "SafeTcpSendData: failed to send to any target");
            return ERROR;
        }
    } 
    else if (g_stTcpConfig.mode == TCP_MODE_SERVER) {
        // 服务端模式保持不变（广播）
        return TcpBroadcast(data, len);
    }
    
    return ERROR;
}


// TCP心跳包发送
void SendHeartbeatToServer(void)
{
    #ifdef DRIVE_DEVICE
    uint8_t buffer[4] = {0};
    SendDataToDes(buffer, 4, SD_DRIVE_ID, SD_CAR_ID);  
    #endif
}

// TCP服务端心跳包发送至客户端
void SendHeartbeatToClient(void)
{
    /* 本工程(CAR/DRIVE/RTU 三设备)没有 FISH 设备：
       原来每 5s 向 192.168.0.235(SD_FISH_ID) 发心跳会刷
       "Device 192.168.0.235 not connected via TCP / falling back to UART" 告警。
       这里只保留链路自身的 TCP keepalive，不再向 FISH 发送。 */
    (void)0;
}


/**
 * @brief TCP多客户端连接管理线程（支持同时连接多个服务器）
 */
void* tcp_multi_client_thread(void* arg) 
{
    if (g_stTcpConfig.mode != TCP_MODE_CLIENT) 
    {
        LOG(LOG_ERROR, "tcp_multi_client_thread: not in client mode, exiting");
        return NULL;
    }
    LOG(LOG_INFO, "TCP client thread started, targets: %d", g_stTcpConfig.target_count);
    
    fd_set readfds;
    struct timeval tv;
    int max_fd;
    uint8_t recv_buf[4096];
    time_t now;
    
    while (g_stTcpConfig.running) 
    {
        pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
        
        // 1. 尝试连接未连接的 target
        now = time(NULL);
        for (int i = 0; i < g_stTcpConfig.target_count; i++) 
        {
            if (!g_stTcpConfig.targets[i].enabled) continue;
            
            if (!g_stTcpConfig.conn_state[i].connected) 
            {
                // 检查是否需要重连（指数退避）
                uint32_t retry = g_stTcpConfig.conn_state[i].retry_count;
                uint32_t delay = g_stTcpConfig.reconnect_interval;
                if (retry > 0) 
                {
                    delay = delay * (1 << (retry - 1));
                    if (delay > 300) delay = 300;
                }
                if (now - g_stTcpConfig.conn_state[i].last_connect_attempt >= delay) 
                {
                    // 尝试连接
                    int new_fd = -1;
                    TcpTarget *tgt = &g_stTcpConfig.targets[i];
                    
                    LOG(LOG_DEBUG, "Attempting to connect to target %d: %s:%d (mode=%d)", 
                        i, tgt->server_addr, tgt->server_port, tgt->addr_mode);
                        
                    if (tgt->addr_mode == ADDR_MODE_IP) 
                    {  // IP直接连接
                        new_fd = socket(AF_INET, SOCK_STREAM, 0);
                        if (new_fd >= 0) 
                        {
                            // 获取当前 flags
                            int flags = fcntl(new_fd, F_GETFL, 0);
                            LOG(LOG_DEBUG, "Target %d socket flags before: 0x%x", i, flags);
                            // 强制清除 O_NONBLOCK 位（确保阻塞模式）
                            flags = fcntl(new_fd, F_SETFL, flags & ~O_NONBLOCK);
                            flags = fcntl(new_fd, F_GETFL, 0);
                            LOG(LOG_DEBUG, "Target %d socket flags after clearing O_NONBLOCK: 0x%x", i, flags);
                            
                            struct sockaddr_in addr;
                            addr.sin_family = AF_INET;
                            addr.sin_port = htons(tgt->server_port);
                            if (inet_pton(AF_INET, tgt->server_addr, &addr.sin_addr) > 0) 
                            {
                                // 设置发送超时（即连接超时）为10秒
                                struct timeval timeout;
                                timeout.tv_sec = 10;
                                timeout.tv_usec = 0;
                                setsockopt(new_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
                                setsockopt(new_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
                                
                                // 阻塞连接
                                int connect_ret = connect(new_fd, (struct sockaddr*)&addr, sizeof(addr));
                                if (connect_ret == 0) 
                                {
                                    // 连接成功,设置非阻塞供后续select使用
                                    flags = fcntl(new_fd, F_GETFL, 0);
                                    fcntl(new_fd, F_SETFL, flags | O_NONBLOCK);
                                    SetSocketBridgeOptions(new_fd);
                                    
                                    g_stTcpConfig.conn_state[i].sockfd = new_fd;
                                    g_stTcpConfig.conn_state[i].connected = true;
                                    g_stTcpConfig.conn_state[i].last_recv_time = now;
                                    g_stTcpConfig.conn_state[i].retry_count = 0;
                                    LOG(LOG_INFO, "Connected to target %d: %s:%d", i, tgt->server_addr, tgt->server_port);
                                    
                                    // 连接成功后尝试发送缓存数据
                                    pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
                                    SendCachedData();
                                    pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
                                } 
                                else 
                                {
                                    // 连接失败
                                    LOG(LOG_WARNING, "Connect to target %d failed: %s", i, strerror(errno));
                                    close(new_fd);
                                    new_fd = -1;
                                }
                            } 
                            else 
                            {
                                LOG(LOG_WARNING, "Invalid IP address: %s", tgt->server_addr);
                                close(new_fd);
                                new_fd = -1;
                            }
                        }
                    } 
                    if (tgt->addr_mode == ADDR_MODE_DOMAIN) 
                    {  // 域名解析
                        struct addrinfo hints, *res, *rp;
                        char port_str[8];
                        snprintf(port_str, sizeof(port_str), "%d", tgt->server_port);
                        memset(&hints, 0, sizeof(hints));
                        hints.ai_family = AF_INET;  // 强制 IPv4
                        hints.ai_socktype = SOCK_STREAM;
                        int gai_ret = getaddrinfo(tgt->server_addr, port_str, &hints, &res);
                        if (gai_ret == 0) 
                        {
                            for (rp = res; rp != NULL; rp = rp->ai_next) 
                            {
                                new_fd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
                                if (new_fd < 0) continue;
                                
                                // 强制清除 O_NONBLOCK
                                int flags = fcntl(new_fd, F_GETFL, 0);
                                LOG(LOG_DEBUG, "Target %d socket flags before: 0x%x", i, flags);
                                fcntl(new_fd, F_SETFL, flags & ~O_NONBLOCK);
                                flags = fcntl(new_fd, F_GETFL, 0);
                                LOG(LOG_DEBUG, "Target %d socket flags after clearing O_NONBLOCK: 0x%x", i, flags);
                                
                                // 设置发送超时
                                struct timeval timeout;
                                timeout.tv_sec = 10;
                                timeout.tv_usec = 0;
                                setsockopt(new_fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));
                                setsockopt(new_fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
                                
                                // 阻塞连接
                                int connect_ret = connect(new_fd, rp->ai_addr, rp->ai_addrlen);
                                if (connect_ret == 0) 
                                {
                                    // 连接成功
                                    flags = fcntl(new_fd, F_GETFL, 0);
                                    fcntl(new_fd, F_SETFL, flags | O_NONBLOCK);
                                    SetSocketBridgeOptions(new_fd);
                                    
                                    g_stTcpConfig.conn_state[i].sockfd = new_fd;
                                    g_stTcpConfig.conn_state[i].connected = true;
                                    g_stTcpConfig.conn_state[i].last_recv_time = now;
                                    g_stTcpConfig.conn_state[i].retry_count = 0;
                                    LOG(LOG_INFO, "Connected to target %d: %s:%d", i, tgt->server_addr, tgt->server_port);
                                    
                                    // 连接成功后尝试发送缓存数据
                                    pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
                                    SendCachedData();
                                    pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
                                    
                                    break;  // 成功跳出循环,不要释放 res
                                } 
                                else 
                                {
                                    // 连接失败
                                    LOG(LOG_WARNING, "Connect to target %d (address %s) failed: %s", 
                                        i, tgt->server_addr, strerror(errno));
                                    close(new_fd);
                                    new_fd = -1;
                                }
                            }
                            freeaddrinfo(res);  // 统一释放
                        } 
                        else 
                        {
                            LOG(LOG_ERROR, "TCP client getaddrinfo failed for %s: %s", tgt->server_addr, gai_strerror(gai_ret));
                        }
                    }
                    
                    if (!g_stTcpConfig.conn_state[i].connected) 
                    {
                        // 连接失败
                        g_stTcpConfig.conn_state[i].retry_count++;
                        g_stTcpConfig.conn_state[i].last_connect_attempt = now;
                        if (new_fd > 0) close(new_fd);
                        LOG(LOG_WARNING, "Failed to connect to target %d, retry count: %u", i, g_stTcpConfig.conn_state[i].retry_count);
                    }
                }
            }
        }
        
        // 2. 构建 fd_set
        FD_ZERO(&readfds);
        max_fd = -1;
        for (int i = 0; i < g_stTcpConfig.target_count; i++) 
        {
            if (g_stTcpConfig.conn_state[i].connected) 
            {
                int fd = g_stTcpConfig.conn_state[i].sockfd;
                FD_SET(fd, &readfds);
                if (fd > max_fd) max_fd = fd;
            }
        }
        
        pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
        
        if (max_fd == -1) 
        {
            sleep(1);
            continue;
        }
        
        // 3. select 等待数据
        tv.tv_sec = 1;
        tv.tv_usec = 0;
        int activity = select(max_fd + 1, &readfds, NULL, NULL, &tv);
        
        now = time(NULL);
        pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
        
        // 4. 处理可读事件
        if (activity > 0) 
        {
            for (int i = 0; i < g_stTcpConfig.target_count; i++) 
            {
                if (g_stTcpConfig.conn_state[i].connected && FD_ISSET(g_stTcpConfig.conn_state[i].sockfd, &readfds)) 
                {
                    int fd = g_stTcpConfig.conn_state[i].sockfd;
                    ssize_t n = recv(fd, recv_buf, sizeof(recv_buf), 0);
                    if (n > 0) 
                    {
                        g_stTcpConfig.conn_state[i].last_recv_time = now;
                        #ifdef RTU_DEVICE
                        LOG(LOG_DEBUG, "Received %ld bytes from target %s", n, g_stTcpConfig.targets[i].server_addr);
                        #endif
                        // 方案1：剥离 client_id 前缀，纯帧字节流写入 Recfifo
                        if (g_stTcpConfig.Recfifo != NULL) 
                        {
                            if (kfifo_lenLeft(g_stTcpConfig.Recfifo) >= n) 
                            {
                                kfifo_put(g_stTcpConfig.Recfifo, recv_buf, n);
                            } 
                            else 
                            {
                                LOG(LOG_WARNING, "Recfifo full, drop data from target %d", i);
                            }
                        }
                    } 
                    else 
                    {
                        if (n == 0) 
                        {
                            LOG(LOG_INFO, "Target %d closed connection", i);
                        } 
                        else 
                        {
                            LOG(LOG_WARNING, "Target %d recv error: %s", i, strerror(errno));
                        }
                        close(fd);
                        g_stTcpConfig.conn_state[i].sockfd = -1;
                        g_stTcpConfig.conn_state[i].connected = false;
                        g_stTcpConfig.conn_state[i].last_connect_attempt = now;
                    }
                }
            }
        }
        
        // 5. 检查超时
        for (int i = 0; i < g_stTcpConfig.target_count; i++) 
        {
            if (g_stTcpConfig.conn_state[i].connected) 
            {
                time_t idle = now - g_stTcpConfig.conn_state[i].last_recv_time;
                if (idle >= g_stTcpConfig.timeout_seconds) 
                {
                    LOG(LOG_WARNING, "Target %d timeout (idle %lds), closing", i, idle);
                    close(g_stTcpConfig.conn_state[i].sockfd);
                    g_stTcpConfig.conn_state[i].sockfd = -1;
                    g_stTcpConfig.conn_state[i].connected = false;
                    g_stTcpConfig.conn_state[i].last_connect_attempt = now;
                }
            }
        }
        
        pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
    }
    
    // 清理所有socket
    pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
    for (int i = 0; i < g_stTcpConfig.target_count; i++) 
    {
        if (g_stTcpConfig.conn_state[i].sockfd > 0) 
        {
            close(g_stTcpConfig.conn_state[i].sockfd);
        }
    }
    pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
    
    LOG(LOG_INFO, "TCP multi-client thread stopped");
    return NULL;

}