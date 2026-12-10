/**
 * @file sichuan_ams_link.c
 * @brief 四川 AMS 规约：接收通道(TCP客户端+重连) + 命令落地 + 主动上报
 *        纯帧解析部分见 sichuan_ams.c
 */

#include "sichuan_ams.h"
#include "Common.h"
#include "log.h"
#include "WebSeriver.h"
#include "SL651_2014.h"
#include "MeasureStateMachine.h"
#include "send_queue.h"
#include "task_queue.h"
#include "Delta_Motor.h"
#include "simple_measure.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <math.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include <arpa/inet.h>
static int SichuanGetSock(void);
static int SichuanEnabled(void);

/* ============================================================
 *  七、组帧与发送
 * ============================================================ */
static int  g_sc_sock = -1;
static KFIFO_ID g_sc_fifo = NULL;
static pthread_t g_sc_recv_tid;
static pthread_t g_sc_proc_tid;
static bool  g_sc_recv_started = false;
static bool  g_sc_proc_started = false;
static bool  g_sc_running = false;
static bool  g_sc_inited = false;
static pthread_mutex_t g_sc_mutex = PTHREAD_MUTEX_INITIALIZER;   /* 保护 socket */
static pthread_mutex_t g_sc_send_mutex = PTHREAD_MUTEX_INITIALIZER;
static uint64_t g_sc_last_rnp_ms = 0;   /* 上次 RNP 上报时刻(ms)，便于做到运动时 1 秒 1 次 */
static volatile uint64_t g_sc_last_rx_ms = 0;   /* 最近一次收到平台数据时刻 */
static uint64_t sc_now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)(tv.tv_usec / 1000);
}

/* 发送一帧原始报文 */
static int SichuanSendRaw(const char *frame, uint32_t len)
{
    int fd, ret = ERROR;
    uint32_t sent = 0;

    pthread_mutex_lock(&g_sc_send_mutex);
    pthread_mutex_lock(&g_sc_mutex);
    fd = g_sc_sock;
    pthread_mutex_unlock(&g_sc_mutex);

    if (fd < 0)
    {
        pthread_mutex_unlock(&g_sc_send_mutex);
        LOG(LOG_WARNING, "[四川] 未连接平台,丢弃待发报文: %s", frame);
        return ERROR;
    }

    while (sent < len)
    {
        ssize_t n = send(fd, frame + sent, len - sent, MSG_NOSIGNAL);
        if (n <= 0)
        {
            LOG(LOG_ERROR, "[四川] 发送失败(%s),关闭连接等待重连", strerror(errno));
            pthread_mutex_lock(&g_sc_mutex);
            if (g_sc_sock == fd) { close(fd); g_sc_sock = -1; }
            pthread_mutex_unlock(&g_sc_mutex);
            break;
        }
        sent += (uint32_t)n;
    }
    if (sent == len) ret = SUCCESS;

    pthread_mutex_unlock(&g_sc_send_mutex);
    return ret;
}

/* 组帧并发送：body 形如 "ST 6006676841 NWL 230.45 CN 102"（不含尾部空格/校验/NN） */
static int SichuanSendBody(const char *body)
{
    char frame[SICHUAN_AMS_FRAME_MAX];
    char ck[2];
    int n;

    n = snprintf(frame, sizeof(frame) - 4, "%s ", body);
    if (n <= 0 || (n + 4) >= (int)sizeof(frame)) return ERROR;

    SichuanAmsCalcCheck(frame, (uint32_t)n, ck);   /* 含结尾空格,与规约示例一致 */

    frame[n]     = ck[0];
    frame[n + 1] = ck[1];
    frame[n + 2] = 'N';
    frame[n + 3] = 'N';

    LOG(LOG_DEBUG, "[四川] TX: %.*s", n + 4, frame);
    return SichuanSendRaw(frame, (uint32_t)(n + 4));
}

/* 供上行报文模块使用的包装 */
int SichuanAmsSendBodyExternal(const char *body)
{
    return SichuanSendBody(body);
}

/* 四川协议是否启用 */
static int SichuanEnabled(void)
{
    return g_stTyls_config.u8SichuanEnable ? 1 : 0;
}

/* 当前是否已连接平台（可发送） */
int SichuanAmsIsReady(void)
{
    return (SichuanEnabled() && SichuanGetSock() >= 0) ? 1 : 0;
}

static int SichuanSendAck(void)
{
    char st[11];
    char body[64];

    SichuanAmsLocalStation(st);
    snprintf(body, sizeof(body), "ST %s CN 102", st);
    return SichuanSendBody(body);
}

static int SichuanSendIDE(void)
{
    char st[11];
    char body[64];

    SichuanAmsLocalStation(st);
    snprintf(body, sizeof(body), "ST %s IDE CN 102", st);
    return SichuanSendBody(body);
}

/* 当前行车状态（0停车 1上提 2下降 3出车 4回车）与是否在运动。
   RTU 本身没有电机，不能用本地转速判断，必须依据 DRIVE 上报的基本状态
   （g_stReportState.u8HoriCtrlState / u8VeriCtrlState / 速度 / 位置变化趋势）。 */
static uint8_t g_sc_bridge_state = 0;
static bool    g_sc_moving       = false;

/* 由处理线程周期性调用（约 100ms 一次），更新行车状态缓存。
   方向优先取位置变化趋势（起点距变大=出车，变小=回车；入水深变大=下降，变小=上提），
   位置暂时没变化时沿用上一次的运动方向，避免刚起步/刚停时误报"停车"。 */
static void SichuanUpdateMotionState(void)
{
    static int32_t s_last_car = 0;
    static int32_t s_last_dep = 0;
    static bool    s_first    = true;

    int32_t car  = g_stReportState.i32CarHoriDist;              /* 起点距，cm */
    /* 垂直方向必须用"铅鱼相对小车高度"判断：
       u16FishInwaterDeep 在没有检测到水面时恒为 0（例如刚上电/未入水），
       拿它算变化量永远得到 0，行车状态就会一直是"停车"。
       i16FishToCarhight 随铅鱼升降连续变化：变大=下降，变小=上提。 */
    int32_t dep  = (int32_t)g_stReportState.i16FishToCarhight;  /* 铅鱼高度，cm */
    int32_t dcar = car - s_last_car;
    int32_t ddep = dep - s_last_dep;

    bool veri_moving;
    bool hori_moving;

#if defined(RTU_DEVICE)
    veri_moving = (g_stReportState.u8VeriCtrlState == IS_RUNNING_STATE) ||
                  (g_stReportState.u16VeriUpSpeed > 0) || (ddep != 0);
    hori_moving = (g_stReportState.u8HoriCtrlState == IS_RUNNING_STATE) ||
                  (g_stReportState.u16HoriCarSpeed > 0) || (dcar != 0);
#else
    veri_moving = (GetFishMotorRpm() != 0) || (ddep != 0);
    hori_moving = (GetCarMotorRpm()  != 0) || (dcar != 0);
#endif

    uint8_t st = 0;

    if (!s_first)
    {
        if (veri_moving)
        {
            if (ddep > 0)      st = 2;                                   /* 下降 */
            else if (ddep < 0) st = 1;                                   /* 上提 */
            else               st = (g_sc_bridge_state == 1 || g_sc_bridge_state == 2)
                                        ? g_sc_bridge_state : 0;
        }
        else if (hori_moving)
        {
            if (dcar > 0)      st = 3;                                   /* 出车 */
            else if (dcar < 0) st = 4;                                   /* 回车 */
            else               st = (g_sc_bridge_state == 3 || g_sc_bridge_state == 4)
                                        ? g_sc_bridge_state : 0;
        }
    }

    g_sc_moving = veri_moving || hori_moving;

    if (st != 0)
    {
        g_sc_bridge_state = st;
    }
    else if (!g_sc_moving)
    {
        g_sc_bridge_state = 0;      /* 完全静止：停车 */
    }

    s_last_car = car;
    s_last_dep = dep;
    s_first    = false;
}

/* 行进报告（RNP）：时间(mmddhhnn) + 起点距(m) + 入水深(m) + 行车状态 + 测量状态 */
static int SichuanSendRnp(int8_t i8BridgeState /* -1=按现场状态 */, int8_t i8MeasureState)
{
    char  st[11];
    char  body[128];
    char  tm[32];
    time_t now = time(NULL);
    struct tm tmv;

    localtime_r(&now, &tmv);
    snprintf(tm, sizeof(tm), "%02u%02u%02u%02u",
             (unsigned)(tmv.tm_mon + 1), (unsigned)tmv.tm_mday,
             (unsigned)tmv.tm_hour, (unsigned)tmv.tm_min);

    SichuanAmsLocalStation(st);

    if (i8BridgeState < 0)
    {
        /* 0停车 1上提 2下降 3出车 4回车：
           用处理线程根据 DRIVE 上报的基本状态维护的缓存值（RTU 本地没有电机，
           不能再用 GetCarMotorRpm/GetFishMotorRpm 判断，那里永远是 0）。 */
        i8BridgeState = (int8_t)g_sc_bridge_state;
    }
    if (i8MeasureState < 0)
    {
        i8MeasureState = 0;
    }

    snprintf(body, sizeof(body), "ST %s RNP %s %.2f %.2f %d %d CN 102",
             st, tm,
             (double)(g_stReportState.i32CarHoriDist / 100.0f),
             (double)(g_stReportState.u16FishInwaterDeep / 100.0f),
             i8BridgeState, i8MeasureState);
    return SichuanSendBody(body);
}

/* 建设: 当前是否处于测量中 */
static bool SichuanIsMeasuring(void)
{
    if (g_measureCtx.is_StartedFlag) return true;
    if (g_stReportState.u8Measuretate == MEASURE_RUNNING) return true;
#if defined(RTU_DEVICE)
    if (g_b8IsmeasureingFlag) return true;
#endif
    return false;
}

/* 建设: 当前是否处于运动状态（依据 DRIVE 上报的基本状态，见 SichuanUpdateMotionState） */
static bool SichuanIsMoving(void)
{
    return g_sc_moving;
}

/* ============================================================
 *  八、业务落地：四川命令 -> 工程内部命令
 * ============================================================ */
typedef struct
{
    bool     valid;
    uint32_t water_level_cm;
    uint8_t  sensor_mode;           /* SM_SENSOR_*：1只转子 2只雷达 3一起测（默认2只雷达） */

    uint16_t depth_cnt;
    int32_t  depth_cm[SICHUAN_AMS_MAX_DEPTH_LINE];

    uint16_t vel_cnt;
    struct
    {
        int32_t start_cm;
        uint8_t n;
        uint8_t pct[SICHUAN_AMS_MAX_SEP_POINT];
    } vel[SICHUAN_AMS_MAX_SEP_LINE];
} SICHUAN_AMS_JOB;

static SICHUAN_AMS_JOB s_job;

/* 向 DRIVE 发一条工程内部命令（head + body） */
static int SichuanSendVendor(uint32_t u32Cmd, const void *pBody, uint16_t u16BodyLen)
{
    uint8_t buf[128];
    SeriverCommandHead stHead;

    if ((uint16_t)(sizeof(stHead) + u16BodyLen) > sizeof(buf)) return ERROR;

    memset(&stHead, 0, sizeof(stHead));
    stHead.u32Command = u32Cmd;
    stHead.u32CommandSeri = g_u32CommansSeri++;
    stHead.u32CommandLen = (uint32_t)(sizeof(stHead) + u16BodyLen);
    memcpy(stHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    memcpy(buf, &stHead, sizeof(stHead));
    if (u16BodyLen > 0 && pBody != NULL) memcpy(buf + sizeof(stHead), pBody, u16BodyLen);

    LOG(LOG_DEBUG, "[四川] 转发内部命令 0x%08X 给 DRIVE, body %u 字节", u32Cmd, u16BodyLen);
    return SendDataToDes(buf, (uint16_t)(sizeof(stHead) + u16BodyLen), SD_RTU_ID, SD_DRIVE_ID);
}

/* SEC 断面：起点距/河底高程(m) -> SectionPara_new(cm),本地保存并下发 DRIVE */
static int SichuanApplySection(const SICHUAN_AMS_SEC *sec)
{
    uint32_t i, n;
    SetSection_new *pSec;
    size_t sz = sizeof(SetSection_new);

    n = sec->point_count;
    if (n == 0) return ERROR;
    if (n > MAX_LINE_NUM) n = MAX_LINE_NUM;

    pSec = (SetSection_new *)calloc(1, sz);
    if (pSec == NULL) return ERROR;

    pSec->stCommandHead.u32Command = SET_SECTION_NEW;
    pSec->stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    pSec->stCommandHead.u32CommandLen = (uint32_t)sz;
    memcpy(pSec->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    pSec->u16SectionSeri = 1;
    pSec->u16SectionNum = (uint16_t)n;

    for (i = 0; i < n; i++)
    {
        int32_t dist_cm = (int32_t)(sec->dist[i] * 100.0f + ((sec->dist[i] >= 0) ? 0.5f : -0.5f));

        /* 缆长与 SendStatusFrame_drive 上报的水平位置同一约定：
           水平位置 = fCarTotalSpace - i16StartPointDes  =>  缆长 = 起点距 + i16StartPointDes */
        int32_t cable_cm = dist_cm + g_stSetCableway.stSetCablewayBody.i16StartPointDes;

        pSec->stSection[i].u32StartDestence = dist_cm;
        pSec->stSection[i].i32CableLength = cable_cm;
        pSec->stSection[i].u32RiverBedElevation =
            (int32_t)(sec->height[i] * 100.0f + ((sec->height[i] >= 0) ? 0.5f : -0.5f));
    }

    /* 本地保存 + 重新加载：
       注意 SetSectionPara_new()/ReadSectionPara_new() 的文件格式是"从 u16SectionSeri 开始"（不含 24 字节命令头），
       与 DRIVE 侧 SetSectionPara_new(pData + sizeof(head), dwLength - sizeof(head)) 一致；
       所以这里必须跳过命令头，否则本地回读会错位（日志表现为 SectionNum is 0000）。 */
    SetSectionPara_new((uint8_t *)pSec + sizeof(SeriverCommandHead),
                       &g_stSection_new,
                       (uint16_t)(sz - sizeof(SeriverCommandHead)));
    ReadSectionPara_new(&g_stSection_new);

    /* 下发 DRIVE 执行 */
    SendDataToDes((uint8_t *)pSec, (uint16_t)sz, SD_RTU_ID, SD_DRIVE_ID);

    LOG(LOG_INFO, "[四川] SEC 断面已保存并下发: %u 点", n);
    free(pSec);
    return SUCCESS;
}

/* 把 Q/SEL/SEP 转成简化状态机方案(SM_PLAN)并下发 DRIVE */
static int SichuanSendPlanToDrive(void)
{
    SICHUAN_MEA_PLAN_PKT *pkt;
    uint16_t lineNum = 0;
    int ret;

    pkt = (SICHUAN_MEA_PLAN_PKT *)calloc(1, sizeof(SICHUAN_MEA_PLAN_PKT));
    if (pkt == NULL) return ERROR;

    pkt->stCommandHead.u32Command = SICHUAN_MEA_PLAN_INNER;
    pkt->stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    pkt->stCommandHead.u32CommandLen = sizeof(SICHUAN_MEA_PLAN_PKT) + 4;
    memcpy(pkt->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    pkt->plan.water_level_cm = s_job.water_level_cm ? s_job.water_level_cm : g_u32waterLevel;
    pkt->plan.measure_sec = 100;                    /* 默认单点测速历时 */
    pkt->plan.sensor_mode = (s_job.sensor_mode >= SM_SENSOR_ROTATOR &&
                             s_job.sensor_mode <= SM_SENSOR_BOTH)
                            ? s_job.sensor_mode : SM_SENSOR_NCS;

    /* 测深垂线 */
    for (uint16_t i = 0; i < s_job.depth_cnt && lineNum < SM_MAX_LINES; i++)
    {
        SM_LINE *pLine = &pkt->plan.lines[lineNum++];
        pLine->start_cm = s_job.depth_cm[i];
        pLine->is_depth_only = 1;
    }
    /* 测速垂线 */
    for (uint16_t i = 0; i < s_job.vel_cnt && lineNum < SM_MAX_LINES; i++)
    {
        SM_LINE *pLine = &pkt->plan.lines[lineNum++];
        pLine->start_cm = s_job.vel[i].start_cm;
        pLine->is_depth_only = 0;
        pLine->point_num = s_job.vel[i].n;
        if (pLine->point_num > SM_MAX_POINTS) pLine->point_num = SM_MAX_POINTS;
        memcpy(pLine->pct, s_job.vel[i].pct, pLine->point_num);
    }
    pkt->plan.line_num = lineNum;

    if (lineNum == 0)
    {
        LOG(LOG_WARNING, "[四川] 测流方案为空(未收到 SEL/SEP),不下发 DRIVE");
        free(pkt);
        return ERROR;
    }

    ret = SendDataToDes((uint8_t *)pkt, sizeof(SICHUAN_MEA_PLAN_PKT), SD_RTU_ID, SD_DRIVE_ID);
    if (ret != SUCCESS)     /* 注意：SendDataToDes 成功返回 SUCCESS(0)，失败返回 ERROR(-1) */
    {
        LOG(LOG_ERROR, "[四川] 测流方案入队失败(size=%u, ret=%d)",
            (unsigned)sizeof(SICHUAN_MEA_PLAN_PKT), ret);
    }
    LOG(LOG_INFO, "[四川] 测流方案已同步 DRIVE: %u 条测线(测深%u/测速%u)",
        lineNum, s_job.depth_cnt, s_job.vel_cnt);
    free(pkt);
    return ret;
}

/* 把 SM(测流要素)单独同步给 DRIVE：触摸屏加测时按此选择测哪些要素 */
static void SichuanSendSmToDrive(uint8_t mode)
{
    SICHUAN_MEA_SM_PKT stSm;

    memset(&stSm, 0, sizeof(stSm));
    stSm.stCommandHead.u32Command     = SICHUAN_MEA_SM_INNER;
    stSm.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stSm.stCommandHead.u32CommandLen  = sizeof(SICHUAN_MEA_SM_PKT) + 4;
    memcpy(stSm.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    stSm.sensor_mode = mode;

    if (SendDataToDes((uint8_t *)&stSm, sizeof(stSm), SD_RTU_ID, SD_DRIVE_ID) != SUCCESS)
    {
        LOG(LOG_ERROR, "[四川] SM 要素下发 DRIVE 失败");
    }
    else
    {
        LOG(LOG_INFO, "[四川] SM 要素已同步 DRIVE: %s",
            mode == SM_SENSOR_ROTATOR ? "只转子" : (mode == SM_SENSOR_NCS ? "只雷达" : "转子+雷达"));
    }
}

/* 查询回显 */
/* 把拼接长度钳制在缓冲区尾部仍留有 16 字节余量的范围内，
 * 避免 snprintf 返回"本应写入长度"导致 n 超出缓冲区、sizeof(body)-n 下溢。 */
static int SichuanClampN(int n, int size)
{
    if (n < 0) return 0;
    if (n > size - 16) return size - 16;
    return n;
}

static void SichuanEchoSel(void)
{
    char body[512];
    char st[11];
    int n;

    SichuanAmsLocalStation(st);
    n = snprintf(body, sizeof(body), "ST %s SEL", st);
    for (uint16_t i = 0; i < s_job.depth_cnt && n > 0 && n < (int)sizeof(body) - 16; i++)
    {
        n += snprintf(body + n, sizeof(body) - n, " %.2f", (double)(s_job.depth_cm[i] / 100.0f));
    }
    n = SichuanClampN(n, (int)sizeof(body));
    snprintf(body + n, sizeof(body) - n, " CN 102");
    SichuanSendBody(body);
}

static void SichuanEchoSep(void)
{
    char body[1024];
    char st[11];
    int n;

    SichuanAmsLocalStation(st);
    n = snprintf(body, sizeof(body), "ST %s SEP", st);
    for (uint16_t i = 0; i < s_job.vel_cnt && n > 0 && n < (int)sizeof(body) - 64; i++)
    {
        n += snprintf(body + n, sizeof(body) - n, " %.2f %u",
                      (double)(s_job.vel[i].start_cm / 100.0f), s_job.vel[i].n);
        for (uint8_t d = 0; d < s_job.vel[i].n && n > 0 && n < (int)sizeof(body) - 16; d++)
        {
            n += snprintf(body + n, sizeof(body) - n, " %.2f", s_job.vel[i].pct[d] / 100.0f);
        }
    }
    n = SichuanClampN(n, (int)sizeof(body));
    snprintf(body + n, sizeof(body) - n, " CN 102");
    SichuanSendBody(body);
}

static void SichuanEchoSec(void)
{
    char body[1024];
    char st[11];
    int n;

    SichuanAmsLocalStation(st);
    n = snprintf(body, sizeof(body), "ST %s SEC", st);
    for (uint16_t i = 0; i < g_stSection_new.u16SectionNum &&
                         n > 0 && n < (int)sizeof(body) - 64; i++)
    {
        n += snprintf(body + n, sizeof(body) - n, " %.2f %.2f",
                      (double)(g_stSection_new.stSection[i].u32StartDestence / 100.0f),
                      (double)(g_stSection_new.stSection[i].u32RiverBedElevation / 100.0f));
    }
    n = SichuanClampN(n, (int)sizeof(body));
    snprintf(body + n, sizeof(body) - n, " CN 102");
    SichuanSendBody(body);
}

static void SichuanEchoTT(void)
{
    char body[64];
    char st[11];
    char tm[32];
    time_t now = time(NULL);
    struct tm tmv;

    localtime_r(&now, &tmv);
    snprintf(tm, sizeof(tm), "%02u%02u%02u%02u%02u%02u",
             (unsigned)((tmv.tm_year + 1900) % 100), (unsigned)(tmv.tm_mon + 1),
             (unsigned)tmv.tm_mday, (unsigned)tmv.tm_hour,
             (unsigned)tmv.tm_min, (unsigned)tmv.tm_sec);
    SichuanAmsLocalStation(st);
    snprintf(body, sizeof(body), "ST %s TT %s CN 102", st, tm);
    SichuanSendBody(body);
}

/* TT 校时：把 yymmddhhmmss 写进系统时间 */
static void SichuanApplyTime(const char *time12)
{
    BCD_TIME bcd;

    if (time12 == NULL || strlen(time12) != 12) return;
    for (int i = 0; i < 12; i++)
    {
        if (!isdigit((unsigned char)time12[i])) return;
    }

    memset(&bcd, 0, sizeof(bcd));
    bcd.u8Year    = (uint8_t)(((time12[0] - '0') << 4) | (time12[1] - '0'));
    bcd.u8Month   = (uint8_t)(((time12[2] - '0') << 4) | (time12[3] - '0'));
    bcd.u8Day     = (uint8_t)(((time12[4] - '0') << 4) | (time12[5] - '0'));
    bcd.u8Hour    = (uint8_t)(((time12[6] - '0') << 4) | (time12[7] - '0'));
    bcd.u8Minutes = (uint8_t)(((time12[8] - '0') << 4) | (time12[9] - '0'));
    bcd.u8Second  = (uint8_t)(((time12[10] - '0') << 4) | (time12[11] - '0'));

    if (set_system_time(&bcd) == SUCCESS)
    {
        LOG(LOG_INFO, "[四川] 校时成功: %s", time12);
    }
    else
    {
        LOG(LOG_WARNING, "[四川] 校时失败: %s", time12);
    }
}

/* 动作类命令（测量中拒绝执行）
 *
 * 只列"会与测流状态机抢电机/改方案"的命令：
 *   SEL/SEP/SEC 改方案、RNFB 铅鱼出回、RNUD 铅鱼升降、Q_TASK 重建测流任务。
 *
 * 不在本清单里的（由 SichuanAmsDispatch 的门控单独处理）：
 *   RNE 停车/急停 —— 安全命令，任何状态都必须执行；
 *   GO 0 继续     —— 暂停后从平台恢复的唯一入口，必须放行（GO 1 拒绝）；
 *   V / TB / TE / 各种 '?' 查询 —— 只读，不动电机。 */
static bool SichuanIsActionCmd(SICHUAN_AMS_CMD cmd)
{
    switch (cmd)
    {
        case SICHUAN_AMS_CMD_Q_TASK:
        case SICHUAN_AMS_CMD_SEL:
        case SICHUAN_AMS_CMD_SEP:
        case SICHUAN_AMS_CMD_SEC:
        case SICHUAN_AMS_CMD_RNFB:
        case SICHUAN_AMS_CMD_RNUD:
            return true;
        default:
            return false;
    }
}

/* 四川命令派发（业务落地） */
static void SichuanAmsDispatch(const SICHUAN_AMS_FRAME *f)
{
    bool busy = SichuanIsMeasuring();

    /* 上行帧（流量/历史/RNP 上报等）只记录,不处理 */
    if (f->dir == SICHUAN_AMS_DIR_UP &&
        (f->cmd == SICHUAN_AMS_CMD_FLOW || f->cmd == SICHUAN_AMS_CMD_HISTORY_DATA))
    {
        return;
    }

    /* 测量中命令门控（复审 N2）：
       - RNE(停车/急停)：安全命令，任何状态都必须立即执行，否则测流中无法急停；
       - GO 0(继续)：暂停后从平台恢复的唯一入口，必须放行；GO 1(重新开始) 仍拒绝；
       - f->is_query：SEL/SEP/SEC/V 等 '?' 查询只读、不动电机，放行；
       - 其余动作类命令（改方案/动铅鱼/重建任务）继续拒绝，回一条 RNP(测量中)。 */
    if (busy)
    {
        bool reject;

        if (f->is_query || f->cmd == SICHUAN_AMS_CMD_RNE)
        {
            reject = false;
        }
        else if (f->cmd == SICHUAN_AMS_CMD_GO)
        {
            /* GO 0=继续(放行)；GO 1=重新开始(拒绝) */
            reject = (f->body.go.start != 0);
        }
        else
        {
            reject = SichuanIsActionCmd(f->cmd);
        }

        if (reject)
        {
            LOG(LOG_WARNING, "[四川] 测量中,拒绝命令 %s,回 RNP(测量中)", SichuanAmsCmdName(f->cmd));
            SichuanSendRnp(-1, 1);
            return;
        }
    }

    switch (f->cmd)
    {
        case SICHUAN_AMS_CMD_IDE:
            SichuanSendAck();
            break;

        case SICHUAN_AMS_CMD_TT:
            if (f->body.tt.is_query) SichuanEchoTT();
            else
            {
                SichuanApplyTime(f->body.tt.time);
                SichuanSendAck();
            }
            break;

        case SICHUAN_AMS_CMD_Q_TASK:
            s_job.valid = true;
            s_job.water_level_cm = (uint32_t)(f->body.qtask.water_level * 100.0f + 0.5f);
            if (s_job.water_level_cm > 100000) s_job.water_level_cm = 100000;
            LOG(LOG_INFO, "[四川] 建立测流任务: 水位 %u cm, ADD=%u, 天气=%c 风力%.1f 断面=%s",
                s_job.water_level_cm, f->body.qtask.has_add,
                f->body.qtask.weather ? f->body.qtask.weather : '-',
                f->body.qtask.wind_power, f->body.qtask.section);
            SichuanSendAck();
            break;

        case SICHUAN_AMS_CMD_NWL:
            g_u32waterLevel = (uint32_t)(f->body.nwl.water_level * 100.0f + 0.5f);
            g_WebSendWaterLevel = g_u32waterLevel;
            {
                SendWaterLevel_INNER stLevel;
                memset(&stLevel, 0, sizeof(stLevel));
                stLevel.stCommandHead.u32Command = SEND_WATER_LEVEL_INNER;
                stLevel.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
                stLevel.stCommandHead.u32CommandLen = sizeof(SendWaterLevel_INNER) + 4;
                memcpy(stLevel.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
                stLevel.u32waterLevel = g_u32waterLevel;
                SendDataToDes((uint8_t *)&stLevel, sizeof(stLevel), SD_RTU_ID, SD_DRIVE_ID);
            }
            LOG(LOG_INFO, "[四川] 最新水位更新为 %u cm 并下发 DRIVE", g_u32waterLevel);
            SichuanSendAck();
            break;

        case SICHUAN_AMS_CMD_SEL:
            if (f->body.sel.is_query)
            {
                SichuanEchoSel();
                break;
            }
            s_job.depth_cnt = 0;
            for (uint16_t i = 0; i < f->body.sel.count && i < SICHUAN_AMS_MAX_DEPTH_LINE; i++)
            {
                s_job.depth_cm[s_job.depth_cnt++] =
                    (int32_t)(f->body.sel.dist[i] * 100.0f + 0.5f);
            }
            LOG(LOG_INFO, "[四川] 测深垂线已记录 %u 条", s_job.depth_cnt);
            /* 立刻同步给 DRIVE：现场触摸屏接在 DRIVE 串口上，从触摸屏点“加测”时
               DRIVE 必须已经有方案，否则会走 automeasure 或直接报“无可用方案”。 */
            if (s_job.depth_cnt > 0 || s_job.vel_cnt > 0)
            {
                if (SichuanSendPlanToDrive() == SUCCESS)
                {
                    LOG(LOG_INFO, "[四川] 垂线已同步 DRIVE(供触摸屏加测): 测深%u/测速%u",
                        s_job.depth_cnt, s_job.vel_cnt);
                }
            }
            SichuanSendAck();
            break;

        case SICHUAN_AMS_CMD_SEP:
            if (f->body.sep.is_query)
            {
                SichuanEchoSep();
                break;
            }
            s_job.vel_cnt = 0;
            for (uint16_t i = 0; i < f->body.sep.line_count && i < SICHUAN_AMS_MAX_SEP_LINE; i++)
            {
                uint8_t d;
                s_job.vel[s_job.vel_cnt].start_cm =
                    (int32_t)(f->body.sep.lines[i].start_dist * 100.0f + 0.5f);
                s_job.vel[s_job.vel_cnt].n = f->body.sep.lines[i].point_num;
                for (d = 0; d < f->body.sep.lines[i].point_num && d < SICHUAN_AMS_MAX_SEP_POINT; d++)
                {
                    s_job.vel[s_job.vel_cnt].pct[d] =
                        (uint8_t)(f->body.sep.lines[i].rel_deep[d] * 100.0f + 0.5f);
                }
                s_job.vel_cnt++;
            }
            LOG(LOG_INFO, "[四川] 测速垂线已记录 %u 条", s_job.vel_cnt);
            /* 同上：立即把完整方案(测深+测速)同步 DRIVE */
            if (s_job.depth_cnt > 0 || s_job.vel_cnt > 0)
            {
                if (SichuanSendPlanToDrive() == SUCCESS)
                {
                    LOG(LOG_INFO, "[四川] 垂线已同步 DRIVE(供触摸屏加测): 测深%u/测速%u",
                        s_job.depth_cnt, s_job.vel_cnt);
                }
            }
            SichuanSendAck();
            break;

        case SICHUAN_AMS_CMD_SEC:
            if (f->body.sec.is_query)
            {
                SichuanEchoSec();
                break;
            }
            if (SichuanApplySection(&f->body.sec) == SUCCESS) SichuanSendAck();
            else LOG(LOG_ERROR, "[四川] 断面应用失败");
            break;

        case SICHUAN_AMS_CMD_RNFB:
        {
            int32_t aim_cm = (int32_t)(f->body.rnfb.start_dist * 100.0f + 0.5f);
            SichuanSendVendor(CAR_VERI_MOVE, &aim_cm, sizeof(aim_cm));
            SichuanSendAck();
            break;
        }

        case SICHUAN_AMS_CMD_RNUD:
        {
            int16_t aim_cm = (int16_t)(f->body.rnud.in_water_depth * 100.0f +
                                       ((f->body.rnud.in_water_depth >= 0) ? 0.5f : -0.5f));
            SichuanSendVendor(FISH_HERO_MOVE, &aim_cm, sizeof(aim_cm));
            SichuanSendAck();
            break;
        }

        case SICHUAN_AMS_CMD_RNE:
        {
            /* 停车/急停：不受 busy 门控，直接下发到 DRIVE。
               DRIVE 侧执行 SimpleMeasure_Abort()（立即停两台电机、不复位收尾）。 */
            uint8_t stop = 1;
            if (busy)
            {
                LOG(LOG_WARNING, "[四川] 测量中收到停车(RNE)，立即执行急停");
            }
            SichuanSendVendor(EMERGENCE_STOP, &stop, sizeof(stop));
            SichuanSendAck();
            break;
        }

        case SICHUAN_AMS_CMD_V:
        {
            uint8_t body[8];
            uint32_t dist_cm;
            uint8_t  depth_pct;

            if (f->body.v.is_query)
            {
                dist_cm = f->body.v.has_di ? (uint32_t)(f->body.v.di * 100.0f + 0.5f) : 0;
                depth_pct = f->body.v.has_p ? (uint8_t)(f->body.v.p * 100.0f + 0.5f) : 0;
                body[0] = (uint8_t)(dist_cm & 0xFF);
                body[1] = (uint8_t)((dist_cm >> 8) & 0xFF);
                body[2] = (uint8_t)((dist_cm >> 16) & 0xFF);
                body[3] = (uint8_t)((dist_cm >> 24) & 0xFF);
                body[4] = depth_pct;
                if (f->body.v.tml > 0)
                {
                    g_stMeasureTime.u16Rotator = (uint16_t)f->body.v.tml;
                }
                SichuanSendVendor(CURR_POS_NCS_SPEED, body, 5);
                SichuanSendAck();
            }
            break;
        }

        case SICHUAN_AMS_CMD_PA:
        {
            /* 暂停：给 DRIVE 下发 PAUSE_CONTINUE_MEASURE(action=PAUSE_SIGNAL)；
               继续沿用 GO 0（见 GO 分支） */
            typedef struct { SeriverCommandHead head; uint8_t action; } SICHUAN_PAUSE_PKT;
            SICHUAN_PAUSE_PKT stPause;

            memset(&stPause, 0, sizeof(stPause));
            stPause.head.u32Command     = PAUSE_CONTINUE_MEASURE;
            stPause.head.u32CommandSeri = g_u32CommansSeri++;
            stPause.head.u32CommandLen  = sizeof(SICHUAN_PAUSE_PKT) + 4;
            memcpy(stPause.head.au8StationID, g_aStationID, sizeof(g_aStationID));
            stPause.action = PAUSE_SIGNAL;

            if (SendDataToDes((uint8_t *)&stPause, sizeof(stPause), SD_RTU_ID, SD_DRIVE_ID) != SUCCESS)
            {
                LOG(LOG_ERROR, "[四川] PA 暂停指令下发 DRIVE 失败");
            }
            else
            {
                LOG(LOG_INFO, "[四川] PA 暂停指令已下发 DRIVE");
            }
            SichuanSendAck();
            break;
        }

        case SICHUAN_AMS_CMD_MP:
        {
            /* 运行到拉偏位置：参数缺省时用配置里的 Car_Adjust_Pos / Fish_Adjust_Pos */
            Goto_Mount_pos stMount;

            if (f->body.mp.is_query)
            {
                LOG(LOG_INFO, "[四川] MP 查询拉偏位置: 车 %d cm / 鱼 %d cm",
                    g_stTyls_config.i32CarAdjustPos, g_stTyls_config.u16FishAdjustPos);
                SichuanSendAck();
                break;
            }

            memset(&stMount, 0, sizeof(stMount));
            stMount.stCommandHead.u32Command    = GOTO_MOUNT_POS;
            stMount.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
            stMount.stCommandHead.u32CommandLen  = sizeof(Goto_Mount_pos) + 4;
            memcpy(stMount.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
            stMount.i32CarAimPos  = (f->body.mp.car_cm  != 0) ? f->body.mp.car_cm  : g_stTyls_config.i32CarAdjustPos;
            stMount.u16FishAimPos = (uint16_t)((f->body.mp.fish_cm != 0) ? f->body.mp.fish_cm : g_stTyls_config.u16FishAdjustPos);

            if (SendDataToDes((uint8_t *)&stMount, sizeof(stMount), SD_RTU_ID, SD_DRIVE_ID) != SUCCESS)
            {
                LOG(LOG_ERROR, "[四川] MP 下发 DRIVE 失败");
            }
            else
            {
                LOG(LOG_INFO, "[四川] MP 运行到拉偏位置: 车 %d cm / 鱼 %d cm",
                    stMount.i32CarAimPos, stMount.u16FishAimPos);
            }
            SichuanSendAck();
            break;
        }

        case SICHUAN_AMS_CMD_SM:
            if (f->body.sm.is_query)
            {
                char body[96];
                uint8_t mode = (s_job.sensor_mode >= SM_SENSOR_ROTATOR &&
                                s_job.sensor_mode <= SM_SENSOR_BOTH)
                               ? s_job.sensor_mode : SM_SENSOR_NCS;
                snprintf(body, sizeof(body), "ST %s SM %u CN 102",
                         SichuanAmsLocalStationStr(), (unsigned)mode);
                SichuanSendBody(body);
            }
            else
            {
                s_job.sensor_mode = f->body.sm.mode ? f->body.sm.mode : SM_SENSOR_NCS;
                LOG(LOG_INFO, "[四川] 测流要素设置为: %s",
                    s_job.sensor_mode == SM_SENSOR_ROTATOR ? "只转子" :
                    (s_job.sensor_mode == SM_SENSOR_NCS ? "只雷达" : "转子+雷达"));

                /* 立即同步 DRIVE：触摸屏只有“加测”按钮，必须知道测哪些要素 */
                SichuanSendSmToDrive(s_job.sensor_mode);
                /* 若已有垂线，方案里的要素也一并刷新 */
                if (s_job.depth_cnt > 0 || s_job.vel_cnt > 0)
                {
                    SichuanSendPlanToDrive();
                }
                SichuanSendAck();
            }
            break;

        case SICHUAN_AMS_CMD_GO:
            /* GO 0 在测量进行中表示"继续"(恢复)；非测量中按正常启动处理 */
            if (f->body.go.start == 0 && SichuanIsMeasuring())
            {
                typedef struct { SeriverCommandHead head; uint8_t action; } SICHUAN_PAUSE_PKT;
                SICHUAN_PAUSE_PKT stResume;

                memset(&stResume, 0, sizeof(stResume));
                stResume.head.u32Command     = PAUSE_CONTINUE_MEASURE;
                stResume.head.u32CommandSeri = g_u32CommansSeri++;
                stResume.head.u32CommandLen  = sizeof(SICHUAN_PAUSE_PKT) + 4;
                memcpy(stResume.head.au8StationID, g_aStationID, sizeof(g_aStationID));
                stResume.action = RESUME_SIGNAL;

                SendDataToDes((uint8_t *)&stResume, sizeof(stResume), SD_RTU_ID, SD_DRIVE_ID);
                LOG(LOG_INFO, "[四川] GO 0 -> 继续测流");
                SichuanSendAck();
                break;
            }
            if (f->body.go.start == 1 || f->body.go.start == 0)
            {
                /* 先把任务水位/测流方案落地 */
                if (s_job.water_level_cm == 0) s_job.water_level_cm = g_u32waterLevel;
                g_WebSendWaterLevel = s_job.water_level_cm;

                if (s_job.depth_cnt == 0 && s_job.vel_cnt == 0)
                {
                    LOG(LOG_WARNING, "[四川] GO 前未收到 SEL/SEP,测流方案使用现有配置");
                }
                /* 注意：不要再下发 AutoMeasure 结构（约 27KB，超过 MAX_INNER_FRAME_SIZE=8KB，
                   必然 SendDataToDes 失败）。测流方案统一走下面的 SM_PLAN 小结构。 */

                {
                    AddMeasureCtrl stAdd;

                    /* 先把方案下发 DRIVE,并开启一次上行会话 */
                    SichuanSendPlanToDrive();
                    SichuanAms_BeginSession(s_job.water_level_cm);
                    memset(&stAdd, 0, sizeof(stAdd));
                    stAdd.stCommandHead.u32Command = ADD_MEASURE;
                    stAdd.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
                    stAdd.stCommandHead.u32CommandLen = sizeof(AddMeasureCtrl) + 4;
                    memcpy(stAdd.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
                    stAdd.u32WaterLevel = s_job.water_level_cm;
                    stAdd.u8SpeedCtrl = 0;
                    SendDataToDes((uint8_t *)&stAdd, sizeof(stAdd), SD_RTU_ID, SD_DRIVE_ID);
                }
                LOG(LOG_INFO, "[四川] GO=%u 已启动自动测量(水位 %u cm)",
                    f->body.go.start, s_job.water_level_cm);
                SichuanSendAck();
            }
            break;

        case SICHUAN_AMS_CMD_RNP:
            if (f->body.rnp.is_query)
            {
                SichuanSendRnp(-1, SichuanIsMeasuring() ? 1 : 0);
            }
            break;

        case SICHUAN_AMS_CMD_HISTORY_REQ:
            /* 历史数据查询：从本地历史文件按时间段补发（每测次一条 ID…V） */
            if (f->body.history_req.start_time[0] != '\0' &&
                f->body.history_req.end_time[0] != '\0')
            {
                SichuanAmsReportHistory(f->body.history_req.start_time,
                                        f->body.history_req.end_time);
            }
            else
            {
                LOG(LOG_WARNING, "[四川] 历史查询缺少 TB/TE 参数");
            }
            SichuanSendAck();
            break;

        default:
            break;
    }
}

int SichuanAms_Dataproc(KFIFO_ID fifo)
{
    static char s_frame[SICHUAN_AMS_FRAME_MAX + 1];
    static SICHUAN_AMS_FRAME s_parsed;
    uint32_t len = 0;
    int handled = 0;

    if (fifo == NULL) return ERROR;

    while (SichuanAmsExtractFromFifo(fifo, s_frame, sizeof(s_frame), &len) == SUCCESS)
    {
        if (SichuanAmsParseFrame(s_frame, len, &s_parsed) == SUCCESS)
        {
            SichuanAmsLogFrame(&s_parsed);
            SichuanAmsDispatch(&s_parsed);
            handled++;
        }
        else
        {
            LOG(LOG_WARNING, "[四川] 帧解析失败(站号/校验/格式),丢弃 %u 字节", len);
        }
    }
    return handled ? SUCCESS : ERROR;
}

/* ============================================================
 *  九、接收通道（TCP 客户端 + 断线重连 + IDE/RNP 主动上报）
 * ============================================================ */
#define SICHUAN_AMS_FIFO_SIZE   16384

static void SichuanSleepMs(unsigned int ms)
{
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000U);
    ts.tv_nsec = (long)(ms % 1000U) * 1000000L;
    nanosleep(&ts, NULL);
}

static void SichuanSetSock(int fd)
{
    pthread_mutex_lock(&g_sc_mutex);
    g_sc_sock = fd;
    pthread_mutex_unlock(&g_sc_mutex);
}

static int SichuanGetSock(void)
{
    int fd;
    pthread_mutex_lock(&g_sc_mutex);
    fd = g_sc_sock;
    pthread_mutex_unlock(&g_sc_mutex);
    return fd;
}

static int SichuanConnectServer(void)
{
    struct sockaddr_in addr;
    struct timeval tv;
    int fd = -1;

    tv.tv_sec = 5;
    tv.tv_usec = 0;

    if (g_stTyls_config.u32SichuanServerIP != 0)
    {
        /* --- 方式1：点分 IPv4（配置里直接写 IP） --- */
        fd = socket(AF_INET, SOCK_STREAM, 0);
        if (fd < 0) return -1;

        memset(&addr, 0, sizeof(addr));
        addr.sin_family = AF_INET;
        addr.sin_port = htons(g_stTyls_config.u16SichuanServerPort);
        addr.sin_addr.s_addr = g_stTyls_config.u32SichuanServerIP;

        setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
        setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

        if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        {
            LOG(LOG_DEBUG, "[四川] 连接平台失败(%s),稍后重试", strerror(errno));
            close(fd);
            return -1;
        }
    }
    else if (g_stTyls_config.aSichuanServerHost[0] != '\0')
    {
        /* --- 方式2：域名（如 swjsc.scswllck.cn），每次连接前解析 --- */
        struct addrinfo hints, *res = NULL, *rp = NULL;
        char port_str[8];
        int gai;

        snprintf(port_str, sizeof(port_str), "%u", g_stTyls_config.u16SichuanServerPort);

        memset(&hints, 0, sizeof(hints));
        hints.ai_family = AF_INET;          /* 平台按 IPv4 接入 */
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;

        gai = getaddrinfo(g_stTyls_config.aSichuanServerHost, port_str, &hints, &res);
        if (gai != 0 || res == NULL)
        {
            LOG(LOG_WARNING, "[四川] 域名解析失败: %s (err=%d/%s),稍后重试",
                g_stTyls_config.aSichuanServerHost, gai, gai_strerror(gai));
            if (res != NULL) freeaddrinfo(res);
            return -1;
        }

        for (rp = res; rp != NULL; rp = rp->ai_next)
        {
            fd = socket(rp->ai_family, rp->ai_socktype, rp->ai_protocol);
            if (fd < 0) continue;

            setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

            if (connect(fd, rp->ai_addr, rp->ai_addrlen) == 0)
            {
                break;      /* 连接成功 */
            }

            close(fd);
            fd = -1;
        }

        freeaddrinfo(res);

        if (fd < 0)
        {
            LOG(LOG_WARNING, "[四川] 连接 %s:%u 失败(%s),稍后重试",
                g_stTyls_config.aSichuanServerHost,
                g_stTyls_config.u16SichuanServerPort, strerror(errno));
            return -1;
        }
    }
    else
    {
        LOG(LOG_WARNING, "[四川] 未配置服务器地址，无法连接");
        return -1;
    }

    /* 半开连接防护：keepalive + TCP_USER_TIMEOUT,避免对端静默时长期"假在线" */
    {
        int on = 1, idle = 10, intvl = 3, cnt = 3;
        setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &on, sizeof(on));
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
#ifdef TCP_USER_TIMEOUT
        {
            unsigned int uto = 15000;
            if (setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &uto, sizeof(uto)) != 0)
                LOG(LOG_WARNING, "[四川] set TCP_USER_TIMEOUT failed: %s", strerror(errno));
        }
#endif
    }
    g_sc_last_rx_ms = sc_now_ms();

    LOG(LOG_DEBUG, "[四川] 已连接四川平台(%s:%u), keepalive 10/3/3, user_timeout 15s",
        (g_stTyls_config.u32SichuanServerIP != 0 && g_stTyls_config.aSichuanServerHost[0] == '\0')
            ? "IP直连" : g_stTyls_config.aSichuanServerHost,
        g_stTyls_config.u16SichuanServerPort);
    return fd;
}

static void *SichuanRecvThread(void *arg)
{
    uint8_t buf[1024];
    (void)arg;

    while (g_sc_running)
    {
        int fd = SichuanGetSock();

        if (fd < 0)
        {
            fd = SichuanConnectServer();
            if (fd < 0)
            {
                sleep(3);
                continue;
            }
            SichuanSetSock(fd);
            g_sc_last_rnp_ms = 0;           /* 触发重连后立即补一次 RNP */
            SichuanSendIDE();               /* 连上即申报站号 */
            continue;
        }

        {
            ssize_t r = recv(fd, buf, sizeof(buf), 0);

            if (r > 0)
            {
                g_sc_last_rx_ms = sc_now_ms();
                if (g_sc_fifo != NULL)
                {
                    uint32_t put = kfifo_put(g_sc_fifo, buf, (uint32_t)r);
                    if (put != (uint32_t)r)
                    {
                        LOG(LOG_WARNING, "[四川] 接收缓存不足,丢弃 %u 字节", (uint32_t)r - put);
                    }
                }
            }
            else if (r == 0)
            {
                LOG(LOG_WARNING, "[四川] 平台关闭连接,准备重连");
                pthread_mutex_lock(&g_sc_mutex);
                if (g_sc_sock == fd) { close(fd); g_sc_sock = -1; }
                pthread_mutex_unlock(&g_sc_mutex);
                sleep(2);
            }
            else
            {
                if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
                {
                    continue;               /* 接收超时,继续等 */
                }
                LOG(LOG_WARNING, "[四川] recv 失败(%s),准备重连", strerror(errno));
                pthread_mutex_lock(&g_sc_mutex);
                if (g_sc_sock == fd) { close(fd); g_sc_sock = -1; }
                pthread_mutex_unlock(&g_sc_mutex);
                sleep(2);
            }
        }
    }
    return NULL;
}

static void *SichuanProcThread(void *arg)
{
    (void)arg;

    while (g_sc_running)
    {
        bool didWork = false;

        if (g_sc_fifo != NULL && kfifo_len(g_sc_fifo) > 0)
        {
            SichuanAms_Dataproc(g_sc_fifo);
            didWork = true;
        }

        /* 半开连接检测：平台长时间无任何数据 -> 主动断开重连
           阈值 = max(30s, 3 * RNP 上报间隔) */
        if (SichuanGetSock() >= 0 && g_sc_last_rx_ms != 0)
        {
            uint64_t silence = sc_now_ms() - g_sc_last_rx_ms;
            uint64_t limit = 30000ULL;
            if (g_stTyls_config.u16SichuanRnpInterval > 0)
            {
                uint64_t limit3 = (uint64_t)g_stTyls_config.u16SichuanRnpInterval * 3ULL * 1000ULL;
                if (limit3 > limit) limit = limit3;
            }
            if (silence > limit)
            {
                int fd = SichuanGetSock();
                LOG(LOG_WARNING, "[四川] 平台静默 %llu ms (>%llu), 主动断开重连",
                    (unsigned long long)silence, (unsigned long long)limit);
                pthread_mutex_lock(&g_sc_mutex);
                if (g_sc_sock == fd) { close(fd); g_sc_sock = -1; }
                pthread_mutex_unlock(&g_sc_mutex);
                g_sc_last_rx_ms = sc_now_ms();
            }
        }

        /* 每轮先更新"行车状态/是否运动"缓存（依据 DRIVE 上报的基本状态） */
        SichuanUpdateMotionState();

        /* RNP 定时主动上报：运动过程中固定 1 秒 1 次（平台需要连续位置），
           静止时按配置的 SICHUAN_RNP_INTERVAL */
        if (SichuanGetSock() >= 0 &&
            g_stTyls_config.u16SichuanRnpInterval > 0)
        {
            uint16_t interval = g_stTyls_config.u16SichuanRnpInterval;
            bool moving = SichuanIsMoving();

            if (moving && interval > 1)
            {
                interval = 1;       /* 移动中：1 秒 1 次 */
            }

            /* 间隔切换时打一条日志，便于现场确认（只在切换时打，不刷屏） */
            {
                static uint16_t s_rnp_interval_used = 0;
                if (interval != s_rnp_interval_used)
                {
                    s_rnp_interval_used = interval;
                    LOG(LOG_DEBUG, "[四川] RNP 上报间隔切换为 %u 秒 (moving=%d)",
                        interval, (int)moving);
                }
            }

            uint64_t now_ms = sc_now_ms();
            if (g_sc_last_rnp_ms == 0 ||
                (now_ms - g_sc_last_rnp_ms) >= (uint64_t)interval * 1000ULL)
            {
                g_sc_last_rnp_ms = now_ms;
                SichuanSendRnp(-1, SichuanIsMeasuring() ? 1 : 0);
            }
        }

        if (!didWork) SichuanSleepMs(100);
    }
    return NULL;
}

int SichuanAms_Init(void)
{
    if (g_sc_inited) return SUCCESS;

    if (!g_stTyls_config.u8SichuanEnable)
    {
        LOG(LOG_INFO, "[四川] 协议未启用(SICHUAN_ENABLE=0)");
        return SUCCESS;
    }
    if ((g_stTyls_config.u32SichuanServerIP == 0 &&
         g_stTyls_config.aSichuanServerHost[0] == '\0') ||
        g_stTyls_config.u16SichuanServerPort == 0)
    {
        LOG(LOG_WARNING, "[四川] 已启用但未配置 SICHUAN_SERVER_IP/PORT,不启动");
        return ERROR;
    }

    g_sc_fifo = kfifo_init(SICHUAN_AMS_FIFO_SIZE);
    if (g_sc_fifo == NULL)
    {
        LOG(LOG_ERROR, "[四川] 接收缓存初始化失败");
        return ERROR;
    }

    memset(&s_job, 0, sizeof(s_job));
    s_job.sensor_mode = SM_SENSOR_NCS;      /* 厂家未扩充 SM 前：默认只测雷达 */
    g_sc_last_rnp_ms = 0;
    g_sc_running = true;

    if (pthread_create(&g_sc_recv_tid, NULL, SichuanRecvThread, NULL) != 0)
    {
        LOG(LOG_ERROR, "[四川] 接收线程创建失败");
        g_sc_running = false;
        return ERROR;
    }
    g_sc_recv_started = true;

    if (pthread_create(&g_sc_proc_tid, NULL, SichuanProcThread, NULL) != 0)
    {
        LOG(LOG_ERROR, "[四川] 处理线程创建失败");
        g_sc_running = false;
        g_sc_recv_started = false;
        pthread_join(g_sc_recv_tid, NULL);
        return ERROR;
    }
    g_sc_proc_started = true;
    /* 不 detach：Stop 里要 join，避免线程还在用 fd 时被 close（复审 C10） */

    g_sc_inited = true;
    LOG(LOG_INFO, "[四川] 协议已启用：TCP客户端连接平台,断线自动重连,IDE连上即报,RNP每 %u 秒上报",
        g_stTyls_config.u16SichuanRnpInterval);
    return SUCCESS;
}

void SichuanAms_Stop(void)
{
    if (!g_sc_inited) return;

    g_sc_running = false;

    /* 先在锁内把 fd 置 -1（后续发送直接返回 ERROR），再 shutdown 唤醒阻塞的 recv，
       然后 join 两个线程，最后才 close —— 避免 fd 被关闭/复用后仍被线程使用 */
    int fd = -1;
    pthread_mutex_lock(&g_sc_mutex);
    fd = g_sc_sock;
    g_sc_sock = -1;
    pthread_mutex_unlock(&g_sc_mutex);

    if (fd >= 0) shutdown(fd, SHUT_RDWR);

    if (g_sc_recv_started)
    {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += 2;
        pthread_timedjoin_np(g_sc_recv_tid, NULL, &ts);
        g_sc_recv_started = false;
    }
    if (g_sc_proc_started)
    {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec += 2;
        pthread_timedjoin_np(g_sc_proc_tid, NULL, &ts);
        g_sc_proc_started = false;
    }

    if (fd >= 0) close(fd);

    if (g_sc_fifo != NULL)
    {
        kfifo_free(g_sc_fifo);
        g_sc_fifo = NULL;
    }
    g_sc_inited = false;
}

