/**
 * @file simple_measure.c
 * @brief 简化测流状态机：传统转子 + 雷达,实时取数,支持测深垂线/多点测速/暂停继续
 *
 * 测深原理（现场确认）：
 *   传统转子下放过程中,收到 T_ROTATOR_SURFACE 表示接触水面,收到 T_ROTATOR_BOTTOM 表示触底；
 *   两者之间的铅鱼高度差即水深。
 *   注意：T_ROTATOR_SURFACE 只要有水就会触发（波浪会重复触发、出水时也会触发）,
 *   必须结合"当前运动方向 = 下降"且"尚未记过水面"来判断,并做去抖。
 */

#include "simple_measure.h"
#include "Common.h"
#include "log.h"
#include "WebSeriver.h"
#include "Delta_Motor.h"
#include "Encoder.h"
#include "Relay.h"
#include "traditional_rotator.h"
#include "send_queue.h"
#include "task_queue.h"
#include "sensor_proc.h"
#include "timer_manager.h"
#include "dacai.h"   /* g_fCarManualInputOffset：水平手动输入偏移 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <unistd.h>
#include <time.h>
#include <pthread.h>
#include <sys/time.h>

/* ===== 可调参数 ===== */
#define SM_LOOP_MS              20          /* 历史保留 */
#define SM_TICK_MS              20          /* 状态机定时器周期(ms) */
#define SM_NULL_TASK_ID         (-1)        /* 等同 main.c 里的 NULL_TASK_ID：不绑定任务 */
#define SM_MOVE_TIMEOUT_MS      (20*60*1000)/* 单个动作超时 */
#define SM_DEPTH_TIMEOUT_MS     (10*60*1000)/* 测深超时 */
/* 水面检测：现场特性 -> 水面信号是"接触水面时的一次性信号"，不是持续电平：
   平静水面基本只来一次，有浪时会断续来几次。所以不能用"持续 N 秒"判断，
   否则铅鱼会多下沉 N 秒、水面基准偏深。改为：
   1) 检测水面标志的上升沿(0->1) = 首次接触，立刻停住并记录高度；
   2) 停住后用"转子计数是否增长"确认已经入水（入水后转子被水流带动、计数持续增加）。
   限制条件见 sm_fish_find_surface() 顶部注释。 */
#define SM_SURFACE_VERIFY_MS     8000        /* 接触水面后等转子计数增长的最长时间(超时按已接触接受) */
#define SM_SURFACE_ROTOR_DELTA    1          /* 转子计数增量达到该值即认为转子已被水流带动 */
#define SM_SURFACE_ROTOR_REQ_MS   500        /* 确认期间向 CAR 请求转子计数的间隔 */
#define SM_DEFAULT_MEASURE_SEC  100         /* 默认单点测速历时 */
#define SM_STOP_SETTLE_MS       1000        /* 停测后等待数据结算 */
#define SM_STOP_CONFIRM_MS      1500        /* 发停止后确认电机停转的超时 */
#define SM_APPROACH_SLOW_CM     200         /* 进入该范围->半速 */
#define SM_APPROACH_CREEP_CM    50          /* 进入该范围->1/4速 */
#define SM_TOTAL_TIMEOUT_MS     (90*60*1000)/* 整次测流总超时(看门狗) */
#define SM_MOUNT_RISE_CM        300         /* 拉偏位置再上升 3 米(默认值,可被 Mount_Rise_Cm 覆盖) */
#define SM_LINE_CLEAR_CM        200         /* 一条垂线测完后,只升到水面以上 2 米 */
#define SM_RADAR_SETTLE_MS      60000       /* 只测雷达：到垂线后先静置 1 分钟再起测 */
#define SM_POINT_STABLE_MS      20000       /* 下放到测点后稳定 20 秒再起测 */
#define SM_POINT_TIMEOUT_EXTRA_MS 60000     /* 等雷达数据/转子历时之外的最大额外等待 */
/* 铅鱼"收顶"目标：编码器零点即顶部；实际上提时还有上顶限位兜底
   （sm_fish_step 内部 is_Motor_UpLimited() 会停住并返回 FAIL）。
   抬升高度的使用规则：
   - 开始测量前(第一条垂线之前)：收到顶；
   - 垂线之间、以及全部测完后的收尾：只升到水面以上 2 米(sm_line_clear_height)。 */
#define SM_FISH_TOP_CM          0

/* ===== 内部状态 ===== */
static SM_PLAN   s_plan;
static uint8_t   s_sensor_mode = SM_SENSOR_NCS;   /* SM: 未收到时默认只测雷达 */
static SM_POINT  s_results[SM_MAX_RESULT_POINTS];
static uint16_t  s_result_cnt = 0;

static volatile uint8_t s_state = SM_STATE_IDLE;
/* 方案来源：SM_PLAN(四川 GO) 下发过后，本次开测直接用它；否则按自动测流参数重建 */
static bool s_plan_from_remote = false;
static volatile bool    s_running = false;
static volatile bool    s_paused  = false;
static volatile bool    s_stop_req = false;

static SM_POINT_CB  s_point_cb = NULL;

/* 雷达（NCS）实时采样：DRIVE 收到雷达上报时刷新 */
static pthread_mutex_t s_radar_mutex = PTHREAD_MUTEX_INITIALIZER;
static float   s_radar_speed = 0.0f;
static uint32_t s_radar_seq = 0;

static SM_RESULT_CB s_result_cb = NULL;

/* 当前进度（暂停后从这里恢复） */
static uint16_t s_line_idx = 0;
static uint8_t  s_point_idx = 0;
static float    s_line_depth_m = 0.0f;      /* 当前测线水深(m) */
static SM_LINE  s_cur_line;

/* 向 RTU 上报单个测点（RTU 转成四川 V 帧） */
static void sm_report_point(const SM_POINT *pt)
{
#if defined(DRIVE_DEVICE)
    SICHUAN_MEA_POINT_PKT pkt;

    memset(&pkt, 0, sizeof(pkt));
    pkt.stCommandHead.u32Command = SICHUAN_MEA_POINT_INNER;
    pkt.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    pkt.stCommandHead.u32CommandLen = sizeof(SICHUAN_MEA_POINT_PKT) + 4;
    memcpy(pkt.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    pkt.point = *pt;

    SendDataToDes((uint8_t *)&pkt, sizeof(pkt), SD_DRIVE_ID, SD_RTU_ID);
#else
    (void)pt;
#endif
}

/* 向 RTU 上报测流结束（RTU 汇总 VTD 帧） */
static void sm_report_done(uint8_t code, uint16_t cnt)
{
#if defined(DRIVE_DEVICE)
    SICHUAN_MEA_DONE_PKT pkt;

    memset(&pkt, 0, sizeof(pkt));
    pkt.stCommandHead.u32Command = SICHUAN_MEA_DONE_INNER;
    pkt.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    pkt.stCommandHead.u32CommandLen = sizeof(SICHUAN_MEA_DONE_PKT) + 4;
    memcpy(pkt.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    pkt.u8Code = code;
    pkt.u16Count = cnt;
    pkt.u32WaterLevel = s_plan.water_level_cm;

    SendDataToDes((uint8_t *)&pkt, sizeof(pkt), SD_DRIVE_ID, SD_RTU_ID);
#else
    (void)code; (void)cnt;
#endif
}


/* ============================================================
 *  测流结束后按自定义协议上报（简化引擎不写历史库，直接取本次结果）
 *   3.1.11 上报自动非接触测流数据   REPORT_AUTO_NCS_DATA
 *   3.1.23 上报转子自动流量(带层数) REPORT_AUTO_ROTATOR_VLUE
 * ============================================================ */
static void sm_send_final_reports(void)
{
#if defined(DRIVE_DEVICE)
    static ReportAutoNoTouchSpeed  ncs_rpt;
    static ReportAUTORotatorValue  rot_rpt;
    time_t   now = time(NULL);
    struct tm tmv;
    uint32_t wl = s_plan.water_level_cm ? s_plan.water_level_cm : g_u32waterLevel;

    localtime_r(&now, &tmv);

    memset(&ncs_rpt, 0, sizeof(ncs_rpt));
    memset(&rot_rpt, 0, sizeof(rot_rpt));

    /* ---------- 3.1.11 非接触（雷达）测流：每个起点距一条 ---------- */
    ncs_rpt.u16SectionSeri = g_stSection_new.u16SectionSeri;
    ncs_rpt.u16SpeedSeri   = 1;

    for (uint16_t i = 0; i < s_result_cnt && ncs_rpt.u8LineNum < MAX_LINE_NUM; i++)
    {
        const SM_POINT *pt = &s_results[i];
        uint8_t j;
        bool  same_line = false;

        if (pt->element != SM_ELEM_NCS) continue;

        /* 同一测线（起点距相同）只保留一条 */
        for (j = 0; j < ncs_rpt.u8LineNum; j++)
        {
            if (ncs_rpt.stSpeedData[j].u32StartDistance == (uint32_t)pt->start_cm)
            {
                same_line = true;
                break;
            }
        }
        if (same_line) continue;

        NotouchSpeedData *d = &ncs_rpt.stSpeedData[ncs_rpt.u8LineNum];
        memset(d, 0, sizeof(*d));
        d->u32StartDistance = (uint32_t)pt->start_cm;
        d->u32WaterLevel    = wl;
        d->stHexTime.u8Year    = (uint8_t)(tmv.tm_year % 100);
        d->stHexTime.u8Month   = (uint8_t)(tmv.tm_mon + 1);
        d->stHexTime.u8Day     = (uint8_t)tmv.tm_mday;
        d->stHexTime.u8Hour    = (uint8_t)tmv.tm_hour;
        d->stHexTime.u8Minutes = (uint8_t)tmv.tm_min;
        d->stHexTime.u8Second  = (uint8_t)tmv.tm_sec;
        d->u16Speed      = (uint16_t)(pt->speed_mps * 1000.0f);
        d->u8SingalForce = 0;      /* 简化引擎暂未采集雷达信号强度 */
        d->u16Angle      = 0;
        d->u8CV          = 0;
        ncs_rpt.u8LineNum++;
    }

    if (ncs_rpt.u8LineNum > 0)
    {
        ncs_rpt.stCommandHead.u32Command    = REPORT_AUTO_NCS_DATA;
        ncs_rpt.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        ncs_rpt.stCommandHead.u32CommandLen =
            sizeof(SeriverCommandHead) + 5 +
            sizeof(NotouchSpeedData) * ncs_rpt.u8LineNum + sizeof(SeriverCommandTail);
        memcpy(ncs_rpt.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

        SendDataToDes((uint8_t *)&ncs_rpt, ncs_rpt.stCommandHead.u32CommandLen - 4,
                      SD_DRIVE_ID, SD_RTU_ID);
        LOG(LOG_INFO, "[简化测流] 上报自动非接触测流数据: %u 条测线", ncs_rpt.u8LineNum);
    }

    /* ---------- 3.1.23 转子自动流量(带层数)：每个测点一条 ---------- */
    rot_rpt.u16SecitionSeri = g_stSection_new.u16SectionSeri;
    rot_rpt.u16MeasureSeri  = 1;

    for (uint16_t i = 0; i < s_result_cnt && rot_rpt.u8ValueNum < MAX_LINE_NUM; i++)
    {
        const SM_POINT *pt = &s_results[i];
        ReportAUTORotatorValueBody *b;

        if (pt->element != SM_ELEM_ROTATOR) continue;

        b = &rot_rpt.stSedimentValue[rot_rpt.u8ValueNum];
        memset(b, 0, sizeof(*b));
        b->u32StartDistance = (uint32_t)pt->start_cm;
        b->u32WaterLevel    = wl;
        b->stStartTime.u8Year    = (uint8_t)(tmv.tm_year % 100);
        b->stStartTime.u8Month   = (uint8_t)(tmv.tm_mon + 1);
        b->stStartTime.u8Day     = (uint8_t)tmv.tm_mday;
        b->stStartTime.u8Hour    = (uint8_t)tmv.tm_hour;
        b->stStartTime.u8Minutes = (uint8_t)tmv.tm_min;
        b->stStartTime.u8Second  = (uint8_t)tmv.tm_sec;
        b->u16Speed     = (uint16_t)(pt->speed_mps * 1000.0f);
        b->u8duration   = (uint8_t)(pt->duration_s > 255 ? 255 : pt->duration_s);
        b->u16SignalNum = pt->signal_num;
        b->u8deepth     = (uint8_t)(pt->pct / 10);   /* 相对水深十分位：20% -> 2 */
        rot_rpt.u8ValueNum++;
    }

    if (rot_rpt.u8ValueNum > 0)
    {
        rot_rpt.stCommandHead.u32Command     = REPORT_AUTO_ROTATOR_VLUE;
        rot_rpt.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        rot_rpt.stCommandHead.u32CommandLen  =
            sizeof(SeriverCommandHead) + 5 +
            sizeof(ReportAUTORotatorValueBody) * rot_rpt.u8ValueNum + sizeof(SeriverCommandTail);
        memcpy(rot_rpt.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

        SendDataToDes((uint8_t *)&rot_rpt, rot_rpt.stCommandHead.u32CommandLen - 4,
                      SD_DRIVE_ID, SD_RTU_ID);
        LOG(LOG_INFO, "[简化测流] 上报转子自动流量(带层数): %u 条", rot_rpt.u8ValueNum);
    }
#endif
}

static uint64_t sm_now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000ULL + (uint64_t)(tv.tv_usec / 1000);
}

const char *SimpleMeasure_StateName(uint8_t state)
{
    switch (state)
    {
        case SM_STATE_IDLE:            return "空闲";
        case SM_STATE_PREPARE:         return "准备";
        case SM_STATE_LINE_NEXT:       return "取下一测线";
        case SM_STATE_FISH_RETRACT:    return "铅鱼出水";
        case SM_STATE_CAR_HOME:        return "回原点校准";
        case SM_STATE_CAR_MOVE:        return "水平移动";
        case SM_STATE_LINE_SETTLE:     return "雷达静置";
        case SM_STATE_FISH_SURFACE:    return "下降找水面";
        case SM_STATE_POINT_DESCEND:   return "下放到测点";
        case SM_STATE_POINT_STABLE:    return "测点稳定";
        case SM_STATE_POINT_START:     return "测点起测";
        case SM_STATE_POINT_WAIT:      return "测点测量中";
        case SM_STATE_POINT_STOP:      return "测点停测";
        case SM_STATE_POINT_SETTLE:    return "数据结算";
        case SM_STATE_POINT_CALC:      return "测点计算";
        case SM_STATE_LINE_DONE:       return "测线完成";
        case SM_STATE_FINISH:          return "收尾";
        case SM_STATE_DONE:            return "结束";
        default:                       return "未知";
    }
}

#define SM_PLAN_FILE_MAGIC  0x534D504C   /* 'SMPL' */
#define SM_PLAN_FILE_NAME   "sichuan_plan.dat"
#define SM_MODE_FILE_MAGIC  0x534D4F44   /* 'SMOD' */
#define SM_MODE_FILE_NAME   "sichuan_sm.dat"

/* 方案落盘：断电重启后触摸屏“加测”仍能拿到方案 */
static void sm_plan_save(void)
{
    FILE *fp;
    char path[256];
    uint32_t magic = SM_PLAN_FILE_MAGIC;

    GetAppDir(path);
    strncat(path, "/" SM_PLAN_FILE_NAME, sizeof(path) - strlen(path) - 1);
    fp = fopen(path, "wb");
    if (fp == NULL) return;
    fwrite(&magic, sizeof(magic), 1, fp);
    fwrite(&s_plan, sizeof(s_plan), 1, fp);
    fclose(fp);
    LOG(LOG_DEBUG, "[简化测流] 方案已保存: %s (%u 条测线)", path, s_plan.line_num);
}

static void sm_mode_save(void)
{
    FILE *fp;
    char path[256];
    uint32_t magic = SM_MODE_FILE_MAGIC;

    GetAppDir(path);
    strncat(path, "/" SM_MODE_FILE_NAME, sizeof(path) - strlen(path) - 1);
    fp = fopen(path, "wb");
    if (fp == NULL) return;
    fwrite(&magic, sizeof(magic), 1, fp);
    fwrite(&s_sensor_mode, 1, 1, fp);
    fclose(fp);
}

static void sm_mode_load(void)
{
    FILE *fp;
    char path[256];
    uint32_t magic = 0;
    uint8_t mode = 0;

    GetAppDir(path);
    strncat(path, "/" SM_MODE_FILE_NAME, sizeof(path) - strlen(path) - 1);
    fp = fopen(path, "rb");
    if (fp == NULL) return;              /* 没保存过 -> 保持默认只测雷达 */
    if (fread(&magic, sizeof(magic), 1, fp) != 1 || magic != SM_MODE_FILE_MAGIC ||
        fread(&mode, 1, 1, fp) != 1 || mode < SM_SENSOR_ROTATOR || mode > SM_SENSOR_BOTH)
    {
        fclose(fp);
        LOG(LOG_WARNING, "[简化测流] 要素文件无效,忽略(默认只雷达)");
        return;
    }
    fclose(fp);
    s_sensor_mode = mode;
    LOG(LOG_DEBUG, "[简化测流] 已从文件恢复测流要素: %s",
        mode == SM_SENSOR_ROTATOR ? "只转子" : (mode == SM_SENSOR_NCS ? "只雷达" : "转子+雷达"));
}

static void sm_plan_load(void)
{
    FILE *fp;
    char path[256];
    uint32_t magic = 0;
    SM_PLAN tmp;

    GetAppDir(path);
    strncat(path, "/" SM_PLAN_FILE_NAME, sizeof(path) - strlen(path) - 1);
    fp = fopen(path, "rb");
    if (fp == NULL) return;
    if (fread(&magic, sizeof(magic), 1, fp) != 1 || magic != SM_PLAN_FILE_MAGIC ||
        fread(&tmp, sizeof(tmp), 1, fp) != 1 ||
        tmp.line_num == 0 || tmp.line_num > SM_MAX_LINES)
    {
        fclose(fp);
        LOG(LOG_WARNING, "[简化测流] 方案文件无效,忽略: %s", path);
        return;
    }
    fclose(fp);
    memcpy(&s_plan, &tmp, sizeof(s_plan));
    LOG(LOG_DEBUG, "[简化测流] 已从文件加载方案: %u 条测线, 水位 %u cm",
        s_plan.line_num, s_plan.water_level_cm);
        for (int i = 0;i<s_plan.line_num;i++)
        {
            LOG(LOG_DEBUG,"[简化测流] 测线 [%d] 起点距 %d 测点数 %d , %s",i,s_plan.lines[i].start_cm,
                                                                        s_plan.lines[i].point_num,
                                                                        s_plan.lines[i].is_depth_only ==1?"只测深":"测深+测速"

            );
        }
}

void SimpleMeasure_Init(void)
{
    memset(&s_plan, 0, sizeof(s_plan));
    memset(s_results, 0, sizeof(s_results));
    s_result_cnt = 0;
    s_state = SM_STATE_IDLE;
    s_running = false;
    s_paused = false;
    s_stop_req = false;
    s_point_cb = NULL;
    s_result_cb = NULL;
    s_line_idx = 0;
    s_point_idx = 0;
    s_line_depth_m = 0.0f;
    memset(&s_cur_line, 0, sizeof(s_cur_line));

    sm_mode_load();      /* 恢复测流要素(没保存过则默认只雷达) */
    sm_plan_load();      /* 恢复上次收到的测流方案（触摸屏加测用） */
}

int SimpleMeasure_SetPlan(const SM_PLAN *plan)
{
    if (plan == NULL || plan->line_num == 0 || plan->line_num > SM_MAX_LINES) return ERROR;
    memcpy(&s_plan, plan, sizeof(SM_PLAN));
    if (s_plan.measure_sec == 0) s_plan.measure_sec = SM_DEFAULT_MEASURE_SEC;
    if (s_plan.sensor_mode < SM_SENSOR_ROTATOR || s_plan.sensor_mode > SM_SENSOR_BOTH)
    {
        s_plan.sensor_mode = s_sensor_mode;      /* 方案里没带要素时用已保存的 SM，默认只雷达 */
    }
    else
    {
        s_sensor_mode = s_plan.sensor_mode;      /* 方案带了要素 -> 同步为当前要素 */
    }
    LOG(LOG_DEBUG, "[简化测流] 方案已设置: %u 条测线, 水位 %u cm, 测速历时 %u s",
        s_plan.line_num, s_plan.water_level_cm, s_plan.measure_sec);
    sm_plan_save();      /* 落盘，重启/触摸屏加测时可用 */
    return SUCCESS;
}

void SimpleMeasure_SetSensorMode(uint8_t mode)
{
    if (mode < SM_SENSOR_ROTATOR || mode > SM_SENSOR_BOTH) return;

    s_sensor_mode = mode;
    if (s_plan.line_num > 0)
    {
        s_plan.sensor_mode = mode;
        sm_plan_save();          /* 方案跟着更新，触摸屏加测时立即生效 */
    s_plan_from_remote = true;   /* 远程(SM_PLAN)方案：本次开测直接使用，不再重建 */
    }
    sm_mode_save();

    LOG(LOG_DEBUG, "[简化测流] 测流要素已保存: %s (触摸屏加测按此执行)",
        mode == SM_SENSOR_ROTATOR ? "只转子" : (mode == SM_SENSOR_NCS ? "只雷达" : "转子+雷达"));
}

uint8_t SimpleMeasure_GetSensorMode(void)
{
    return s_sensor_mode;
}

void SimpleMeasure_GetPlan(SM_PLAN *out)
{
    if (out != NULL) memcpy(out, &s_plan, sizeof(SM_PLAN));
}

/* 用当前自动测量方案的模式0生成简化方案（便于新旧引擎共用现有配置） */
int SimpleMeasure_BuildPlanFromAutoMeasure(void)
{
    SM_PLAN plan;
    MeasureMode *pMode;

    memset(&plan, 0, sizeof(plan));
    if (g_stAutoMeasure.stAutoMeaHead.u8ModeNum == 0) return ERROR;

    pMode = &g_stAutoMeasure.stMode[0];
    plan.water_level_cm = pMode->stMeaModeHead.u32StartWaterlevel;
    plan.measure_sec = SM_DEFAULT_MEASURE_SEC;
    plan.sensor_mode = SM_SENSOR_NCS;          /* 无 SM 指令时默认只测雷达 */

    for (uint16_t i = 0; i < pMode->stMeaModeHead.u16LineNum && i < SM_MAX_LINES; i++)
    {
        MeasureLine *pLine = &pMode->stLine[i];
        SM_LINE *pOut = &plan.lines[plan.line_num];

        memset(pOut, 0, sizeof(SM_LINE));
        pOut->start_cm = pLine->i32StartDistance;

        if (pLine->u32MeaElement == 0)
        {
            pOut->is_depth_only = 1;               /* 只测深 */
        }
        else
        {
            /* 转子深度是 4 字节打包,取非零字节作为测点相对水深 */
            for (uint8_t d = 0; d < 4 && pOut->point_num < SM_MAX_POINTS; d++)
            {
                uint8_t pct = (uint8_t)((pLine->u32RotatorDeepth >> (d * 8)) & 0xFF);
                if (pct != 0) pOut->pct[pOut->point_num++] = pct;
            }
            if (pOut->point_num == 0) pOut->pct[pOut->point_num++] = 20;   /* 兜底：0.6H */
        }
        plan.line_num++;
    }

    if (plan.line_num == 0) return ERROR;
    return SimpleMeasure_SetPlan(&plan);
}

void SimpleMeasure_NotifyRadarSample(float speed_mps)
{
    pthread_mutex_lock(&s_radar_mutex);
    s_radar_speed = speed_mps;
    s_radar_seq++;
    pthread_mutex_unlock(&s_radar_mutex);
}

static uint32_t sm_radar_seq(void)
{
    uint32_t v;
    pthread_mutex_lock(&s_radar_mutex);
    v = s_radar_seq;
    pthread_mutex_unlock(&s_radar_mutex);
    return v;
}

static bool sm_radar_latest(float *speed)
{
    bool ok = false;
    pthread_mutex_lock(&s_radar_mutex);
    if (s_radar_speed > 0.0f) { *speed = s_radar_speed; ok = true; }
    pthread_mutex_unlock(&s_radar_mutex);
    return ok;
}

void SimpleMeasure_SetPointCallback(SM_POINT_CB cb)  { s_point_cb = cb; }
void SimpleMeasure_SetResultCallback(SM_RESULT_CB cb) { s_result_cb = cb; }

bool SimpleMeasure_IsRunning(void) { return s_running; }

/* 当前正在测的测线目标起点距（模式里配置的值）；未选好测线时返回 -1。
   雷达/转子实时上报要用"模式起点距"，不能用水平实际停车位置。 */
int32_t SimpleMeasure_CurrentLineDist(void)
{
    if (!s_running) return -1;
    if (s_state < SM_STATE_LINE_NEXT || s_state > SM_STATE_LINE_DONE) return -1;
    return s_cur_line.start_cm;
}
bool SimpleMeasure_IsPaused(void)  { return s_paused; }
uint8_t SimpleMeasure_GetState(void) { return s_state; }

/* ============================================================
 *  非阻塞运动控制
 *  每个 Step 函数只走一步（启停电机 / 查一次到位状态），
 *  由 50ms 定时器反复调用，绝不在这里 while 等待。
 * ============================================================ */
typedef enum
{
    SM_STEP_RUN = 0,    /* 还在动 */
    SM_STEP_DONE,       /* 到位 */
    SM_STEP_FAIL        /* 超时/限位/异常 */
} SM_STEP_RES;

static int8_t   s_move_dir     = 0;     /* 0=未启动, 1/-1=当前运动方向 */
static uint64_t s_move_t0      = 0;     /* 本段运动起始时刻 */
static uint64_t s_state_t0     = 0;     /* 当前状态进入时刻 */
static int32_t  s_h_surface    = 0;     /* 水面基准高度(cm,编码器值) */
static int32_t  s_line_depth_cm = 0;    /* 当前测线水深(cm),由断面计算 */
static int      s_timer_id     = -1;    /* 状态机定时器 */
static uint64_t s_run_t0       = 0;     /* 整次测流起始时刻(总超时用) */
#define SM_LIMIT_GRACE_MS   3000        /* 起步瞬间原点限位仍在时的宽限时间 */
#define SM_HOME_SLOW_CM      300        /* 回原点前 3 米开始减速 */
#define SM_HOME_DWELL_MS    1200        /* 到原点后停留时间：等驱动器完成"原点即零点"校正 */
#define SM_HOME_POS_FALLBACK_MS 2000    /* 回原点：位置到窗口但限位不触发时的兜底时间 */
#define SM_HOME_SLOW_DIV       3        /* 减速到默认速度的 1/3 */
static int32_t  s_car_start_cm = 0;     /* 本次水平移动的起始位置（判"是否真的在后退"） */
static uint8_t  s_car_phase   = 0;      /* 0=未启动 1=运行中 2=等停止确认 */
static uint8_t  s_fish_phase  = 0;
static uint64_t s_stop_t0     = 0;
static uint8_t  s_fix_tried   = 0;      /* 过冲修正只做一次 */

/* 拉偏（Enable_mount_pos）相关 */
static bool     s_mount_on      = false;  /* 本次是否启用拉偏 */
static int32_t  s_mount_car_cm  = 0;      /* 拉偏位置：小车(cm, Car_Adjust_Pos) */
static int32_t  s_mount_fish_cm = 0;      /* 拉偏位置：铅鱼高度(cm, Fish_Adjust_Pos) */
static bool     s_goto_only     = false;  /* true=只是去拉偏位置,不算一次测流 */
static int32_t  s_rise_target   = 0;      /* 上升 3 米的目标高度 */
static uint8_t  s_finish_step   = 0;      /* FINISH 子步骤 */
static bool     s_skip_retract  = false;  /* 拉偏上升3米后直接前进,不再收顶 */

/* 单点测量上下文 */
static SM_POINT      s_pt;
static uint16_t      s_c_start = 0, s_c_end = 0;
static struct timeval s_tv_start, s_tv_end;
static uint32_t      s_radar_seq0 = 0;
static bool          s_use_rotator = true;
static bool          s_use_radar   = true;

static void sm_enter(uint8_t st)
{
    s_state    = st;
    s_state_t0 = sm_now_ms();
    s_move_dir = 0;
    s_car_phase = 0;
    s_fish_phase = 0;
}

/* 拉偏位置再上升量：配置 Mount_Rise_Cm 优先,未配置用默认 300cm */
static uint16_t sm_mount_rise_cm(void)
{
    return g_stTyls_config.u16MountRiseCm ? g_stTyls_config.u16MountRiseCm : (uint16_t)SM_MOUNT_RISE_CM;
}

/* 一条测线测完后铅鱼要升到的高度：水面以上 2 米（没有水面基准时才收顶） */
static int32_t sm_line_clear_height(void)
{
    if (s_h_surface > 0) return s_h_surface - SM_LINE_CLEAR_CM;
    return (int32_t)g_fAirHight;
}

/* 电机是否真的停了（rpm 归零）；超时也认为停了 */
static bool sm_motor_stopped(int32_t rpm)
{
    if (rpm == 0) return true;
    if (sm_now_ms() - s_stop_t0 > SM_STOP_CONFIRM_MS)
    {
        LOG(LOG_WARNING, "[简化测流] 停止确认超时(rpm=%d),按已停处理", (int)rpm);
        return true;
    }
    return false;
}

/* 按距离差选速度：远=全速,中=半速,近=1/4 速 */
static uint16_t sm_speed_by_diff(float diff)
{
    float d = fabsf(diff);
    if (d > (float)SM_APPROACH_SLOW_CM) return DEFAULT_SPEED_1;
    if (d > (float)SM_APPROACH_CREEP_CM) return (uint16_t)(DEFAULT_SPEED_1 / 2);
    return (uint16_t)(DEFAULT_SPEED_1 / 4);
}

/* 小车：每次调用推进一步 */
/* 原点限位处的"起点距"：平台把原点限位这一点的起点距定义为 -i16StartPointDes
   （例如缆道参数 i16StartPointDes = -650 时，原点限位处起点距 = 650 cm，
   也就是平台下发的"小车距0点位置"）。回到原点应当走向这个起点距，而不是 0。 */
static int32_t sm_origin_dist_cm(void)
{
    return -(int32_t)g_stSetCableway.stSetCablewayBody.i16StartPointDes;
}

static bool s_home_slow_logged = false;   /* "回原点减速"日志只打一次 */
static bool s_home_settled     = false;   /* 回原点已到位、正在等待零点校正 */
static bool s_home_done        = false;   /* 本次测流已完成开测前的原点校准 */
static bool s_car_home_move    = false;   /* 本次水平移动是"回原点"：以原点限位为到位判据 */
static uint64_t s_home_pos_t0  = 0;       /* 回原点时"位置已到"的起始时刻（限位失效兜底） */

/* 水平速度指令：正常按偏差调速；回原点(target=0)最后 SM_HOME_SLOW_CM 内
   强制降到默认速度的 1/SM_HOME_SLOW_DIV，避免到原点急停/过冲。 */
static uint16_t sm_car_cmd_speed(float diff, int32_t target_cm, float cur)
{
    uint16_t sp = sm_speed_by_diff(diff);

    if (target_cm == sm_origin_dist_cm() && diff < 0.0f &&
        cur <= (float)(sm_origin_dist_cm() + SM_HOME_SLOW_CM))
    {
        uint16_t slow = (uint16_t)(DEFAULT_SPEED_1 / SM_HOME_SLOW_DIV);
        if (slow < 1) slow = 1;
        if (sp > slow) sp = slow;

        if (!s_home_slow_logged)
        {
            s_home_slow_logged = true;
            LOG(LOG_INFO, "[简化测流] 回原点减速: 距原点 %.1f cm, 速度降到默认的 1/%d (指令 %u)",
                (double)cur, SM_HOME_SLOW_DIV, sp);
        }
    }
    return sp;
}

/* 回原点：目标用"原点处起点距"(6.5m)只做减速基准，到位判据是原点限位 */
static SM_STEP_RES sm_car_step(int32_t target_cm);   /* 前向声明 */

static SM_STEP_RES sm_car_step_home(void)
{
    s_car_home_move = true;
    if (s_car_phase == 0 && s_home_pos_t0 == 0 && s_move_dir == 0) s_home_pos_t0 = 0;

    SM_STEP_RES r = sm_car_step(sm_origin_dist_cm());
    if (r != SM_STEP_RUN)
    {
        s_car_home_move = false;
        s_home_pos_t0   = 0;
    }
    return r;
}

static SM_STEP_RES sm_car_step(int32_t target_cm)
{
    /* 统一在"起点距"坐标里比较：
         起点距 = fCarTotalSpace - 起点距偏移 - 手动零点 - 手动输入偏移
       （与状态帧 SendStatusFrame 显示的 car position 完全一致）。
       原来用编码器坐标 aim = target + 起点距偏移 去比较：一旦编码器零点被校正
       （日志里 ZERO POINT SPACE = -5544cm）或存在手动偏移，就会算成"目标点
       在当前点后面"，状态机于是后退，立刻压在原点限位上，整条测线被跳过。 */
    const float cur_dist = g_stEncoderPara.fCarTotalSpace
                           - (float)g_stSetCableway.stSetCablewayBody.i16StartPointDes
                           - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    const float aim  = (float)target_cm;     /* 目标起点距(cm) */
    const float cur  = cur_dist;             /* 当前起点距(cm) */
    const float diff = aim - cur;
    int8_t  want;

    /* 已发停止：等电机真正停住再算到位 */
    if (s_car_phase == 2)
    {
        if (!sm_motor_stopped(GetCarMotorRpm())) return SM_STEP_RUN;
        s_car_phase = 0;
        if (s_car_home_move)
        {
            /* 回原点：停车即到位（限位触发或兜底判定） */
            return SM_STEP_DONE;
        }
        return (fabsf(diff) <= (float)g_stTyls_config.u16CarAdjustLen) ? SM_STEP_DONE : SM_STEP_RUN;
    }

    if (s_car_phase == 0)
    {
        /* 回原点：以原点限位停止，不按"算出来的 6.5m 位置"停；
           但如果限位一直不触发（开关故障），位置到窗口后再等 2 秒兜底结束。 */
        if (s_car_home_move)
        {
            if (is_Motor_OriginalLimited())
            {
                LOG(LOG_INFO, "[简化测流] 已在原点限位,无需再移动");
                return SM_STEP_DONE;
            }
            s_car_home_move = true;    /* 保持标志，走下面正常启动流程 */
        }

        if (!s_car_home_move &&
            fabsf(diff) <= (float)g_stTyls_config.u16CarAdjustLen) return SM_STEP_DONE;

        /* 起点距不应为负（原点限位处起点距被强制成 6.5m，正常都在 0 以上） */
        if (target_cm < 0)
        {
            LOG(LOG_ERROR,
                "[简化测流] 测线起点距 %d cm 为负，起点距偏移 %d cm / 零点 %.1f cm，"
                "请检查起点距与编码器零点配置",
                target_cm, (int)g_stSetCableway.stSetCablewayBody.i16StartPointDes,
                (double)g_stEncoderPara.fZeroPointSpace);
            return SM_STEP_FAIL;
        }

        s_car_start_cm   = (int32_t)cur;
        s_home_slow_logged = false;      /* 本次移动重新判断是否进入回原点减速区 */
        s_car_phase  = 1;
        s_fix_tried  = 0;
        s_move_dir   = (diff > 0) ? DETLA_FORWARD : DETLA_BACKWARD;
        s_move_t0    = sm_now_ms();
        Relay_MotorUnbreak(RELAY_COM0_ADDR);
        Detla_motor_Move(MOTOR_CAR, SPEED_1, sm_car_cmd_speed(diff, target_cm, cur), s_move_dir);
        LOG(LOG_INFO,
            "[简化测流] 小车启动: 目标起点距 %d cm, 当前起点距 %.1f cm, 差 %.1f cm, 方向 %d "
            "(编码器 %.1f cm, 起点距偏移 %d cm, 零点 %.1f cm)",
            target_cm, (double)cur, (double)diff, s_move_dir,
            (double)g_stEncoderPara.fCarTotalSpace,
            (int)g_stSetCableway.stSetCablewayBody.i16StartPointDes,
            (double)g_stEncoderPara.fZeroPointSpace);
        return SM_STEP_RUN;
    }

    /* 到窗口内 -> 发停止,进入停止确认。
       回原点时"位置到窗口"只是可以停车的信号（等限位/兜底），不是到位判据。 */
    if (fabsf(diff) <= (float)g_stTyls_config.u16CarAdjustLen)
    {
        if (s_car_home_move && !is_Motor_OriginalLimited())
        {
            /* 位置已经到原点附近但限位还没触发：继续以低速往原点顶，
               最多等 SM_HOME_POS_FALLBACK_MS，之后按位置判到位（限位开关故障兜底）。 */
            if (s_home_pos_t0 == 0)
            {
                s_home_pos_t0 = sm_now_ms();
                LOG(LOG_WARNING, "[简化测流] 回原点:位置已到原点附近(%.1f cm)但未触发限位,低速继续",
                    (double)cur);
            }
            if (sm_now_ms() - s_home_pos_t0 > (uint64_t)SM_HOME_POS_FALLBACK_MS)
            {
                Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
                s_car_phase = 2;
                s_stop_t0   = sm_now_ms();
                LOG(LOG_WARNING, "[简化测流] 回原点:限位 %u ms 未触发,按位置判到位(%.1f cm)",
                    (unsigned)SM_HOME_POS_FALLBACK_MS, (double)cur);
                return SM_STEP_RUN;
            }
            Detla_motor_Move(MOTOR_CAR, SPEED_1, (uint16_t)(DEFAULT_SPEED_1 / 4), s_move_dir);
            return SM_STEP_RUN;
        }

        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        s_car_phase = 2;
        s_stop_t0   = sm_now_ms();
        return SM_STEP_RUN;
    }

    /* 回原点时离开窗口后，位置兜底计时清零 */
    if (s_car_home_move) s_home_pos_t0 = 0;

    /* 过冲：方向反了且偏差超窗口 -> 1/4 速反向修正一次 */
    want = (diff > 0) ? DETLA_FORWARD : DETLA_BACKWARD;
    if (want != s_move_dir && !s_fix_tried)
    {
        s_fix_tried = 1;
        s_move_dir  = want;
        Detla_motor_Move(MOTOR_CAR, SPEED_1, (uint16_t)(DEFAULT_SPEED_1 / 4), s_move_dir);
        LOG(LOG_WARNING, "[简化测流] 小车过冲,反向低速修正 %.1f cm", (double)diff);
    }
    else
    {
        Detla_motor_Move(MOTOR_CAR, SPEED_1, sm_car_cmd_speed(diff, target_cm, cur), s_move_dir);
    }

    if (s_move_dir == DETLA_BACKWARD && is_Motor_OriginalLimited())
    {
        /* 目标是原点：压到原点限位就是"到位"，这是开测前的校准动作，
           不是故障（驱动器会在此基础上把当前点校正成平台下发的"距0点位置"）。 */
        if (s_car_home_move || target_cm == sm_origin_dist_cm())
        {
            Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
            s_car_phase = 2;
            s_stop_t0   = sm_now_ms();
            LOG(LOG_INFO, "[简化测流] 回到原点(原点限位有效)，等待零点校正");
            return SM_STEP_DONE;
        }

        uint32_t elapsed = (uint32_t)(sm_now_ms() - s_move_t0);

        /* 起步瞬间可能仍压在原点限位上（电机刚从原点出发/零点刚校正过），
           给 3 秒宽限；只有确实在后退并持续到宽限期满才判定"撞原点"。 */
        if (elapsed < SM_LIMIT_GRACE_MS)
        {
            static uint32_t s_lim_log_ms = 0;
            if ((uint32_t)(sm_now_ms() - s_lim_log_ms) > 1000U)
            {
                s_lim_log_ms = (uint32_t)sm_now_ms();
                LOG(LOG_WARNING,
                    "[简化测流] 后退中检测到原点限位(宽限 %u ms 内,已后退 %.1f cm),继续",
                    SM_LIMIT_GRACE_MS, (double)(s_car_start_cm - cur));
            }
            return SM_STEP_RUN;
        }

        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        s_car_phase = 2;
        s_stop_t0   = sm_now_ms();
        LOG(LOG_WARNING,
            "[简化测流] 水平后退撞原点限位,停止：目标起点距 %d cm，当前起点距 %.1f cm，"
            "已后退 %.1f cm，起点距偏移 %d，零点 %.1f，耗时 %u ms",
            target_cm, (double)aim, (double)cur, (double)(s_car_start_cm - cur),
            (int)g_stSetCableway.stSetCablewayBody.i16StartPointDes,
            (double)g_stEncoderPara.fZeroPointSpace, elapsed);
        return SM_STEP_FAIL;
    }

    if (sm_now_ms() - s_move_t0 > SM_MOVE_TIMEOUT_MS)
    {
        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        s_car_phase = 2;
        s_stop_t0   = sm_now_ms();
        LOG(LOG_ERROR, "[简化测流] 水平移动超时(目标 %d cm, 差 %.1f cm)", target_cm, (double)diff);
        return SM_STEP_FAIL;
    }
    return SM_STEP_RUN;
}

/* 铅鱼：走到指定高度(cm) */
static SM_STEP_RES sm_fish_step(int32_t target_cm)
{
    float  cur  = (float)g_i16CarReportEncoderFishHigh;
    float  diff = (float)target_cm - cur;
    int8_t want;

    if (s_fish_phase == 2)
    {
        if (!sm_motor_stopped(GetFishMotorRpm())) return SM_STEP_RUN;
        s_fish_phase = 0;
        return (fabsf(diff) <= (float)g_stTyls_config.u16FishAdjustLen) ? SM_STEP_DONE : SM_STEP_RUN;
    }

    if (s_fish_phase == 0)
    {
        if (fabsf(diff) <= (float)g_stTyls_config.u16FishAdjustLen) return SM_STEP_DONE;

        s_fish_phase = 1;
        s_fix_tried  = 0;
        s_move_dir   = (diff > 0) ? DETLA_DOWN : DETLA_UP;   /* 高度增大=下降 */
        s_move_t0    = sm_now_ms();
        Relay_MotorUnbreak(RELAY_COM1_ADDR);
        Detla_motor_Move(MOTOR_FISH, SPEED_1, sm_speed_by_diff(diff), s_move_dir);
        LOG(LOG_INFO, "[简化测流] 铅鱼启动: 目标 %d cm, 当前 %.1f cm, 差 %.1f cm, 方向 %d",
            target_cm, (double)cur, (double)diff, s_move_dir);
        return SM_STEP_RUN;
    }

    if (fabsf(diff) <= (float)g_stTyls_config.u16FishAdjustLen)
    {
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_fish_phase = 2;
        s_stop_t0    = sm_now_ms();
        return SM_STEP_RUN;
    }

    want = (diff > 0) ? DETLA_DOWN : DETLA_UP;
    if (want != s_move_dir && !s_fix_tried)
    {
        s_fix_tried  = 1;
        s_move_dir   = want;
        Detla_motor_Move(MOTOR_FISH, SPEED_1, (uint16_t)(DEFAULT_SPEED_1 / 4), s_move_dir);
        LOG(LOG_WARNING, "[简化测流] 铅鱼过冲,反向低速修正 %.1f cm", (double)diff);
    }
    else
    {
        Detla_motor_Move(MOTOR_FISH, SPEED_1, sm_speed_by_diff(diff), s_move_dir);
    }

    if (s_move_dir == DETLA_UP && is_Motor_UpLimited())
    {
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_fish_phase = 2;
        s_stop_t0    = sm_now_ms();
        LOG(LOG_WARNING, "[简化测流] 铅鱼上提到顶限位");
        return SM_STEP_FAIL;
    }

    if (sm_now_ms() - s_move_t0 > SM_MOVE_TIMEOUT_MS)
    {
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_fish_phase = 2;
        s_stop_t0    = sm_now_ms();
        LOG(LOG_ERROR, "[简化测流] 垂直移动超时(目标 %d cm, 差 %.1f cm)", target_cm, (double)diff);
        return SM_STEP_FAIL;
    }
    return SM_STEP_RUN;
}

/* 铅鱼下放找水面：只在"下降中"承认水面信号 */
/* 找水面：两步法（现场特性见文件顶部 SM_SURFACE_* 宏注释）
 *
 * 步骤1  下降过程中检测"水面标志的上升沿"(0->1)
 *        - 水面信号只在接触水面的瞬间出现；平静水面基本一次，有浪时会有几次断续信号；
 *        - 只认第一次上升沿（真正的首次接触），浪涌造成的后续信号一律忽略；
 *        - 一出现上升沿立刻停电机，记录接触高度，避免多沉导致水面基准偏深。
 *
 * 步骤2  停住不动，用转子计数确认"确实入水且稳定"
 *        - 入水后转子被水流带动，CAR 的转子计数会持续增加；
 *        - 每 SM_SURFACE_ROTOR_REQ_MS 发一次 GetTraditional_Rotator_value()，
 *          让 CAR 在计数增加时立即上报（CAR 端是"计数增加即上报"的监测模式）；
 *        - 计数增量 >= SM_SURFACE_ROTOR_DELTA → 确认入水，采用接触时的高度；
 *        - 若水面标志又变回 0（浪把铅鱼托出水面/被人为提起）且计数未增长 → 重新下降找水面；
 *        - 超过 SM_SURFACE_VERIFY_MS 仍无增长（静水或转子卡住）→ 按"已接触水面"接受并告警。
 *
 * 兜底限制
 *        - 进入本状态时水面标志已为 1（起始就在水面以下）→ 直接用当前位置作水面并告警；
 *        - 上顶限位触发 → 用空高 g_fAirHight 作水面；
 *        - 找水面总时长超过 SM_DEPTH_TIMEOUT_MS → 用空高作水面。
 */
static SM_STEP_RES sm_fish_find_surface(void)
{
    static bool     s_surf_armed      = false;  /* 已确认在水面以上，等待 0->1 上升沿 */
    static bool     s_surf_verify     = false;  /* 已检测到接触，正在用转子计数确认入水 */
    static int32_t  s_surf_hit_cm     = 0;      /* 首次接触水面时的高度(cm) */
    static uint64_t s_surf_hit_ms     = 0;      /* 首次接触时刻 */
    static uint16_t s_surf_rotor_base = 0;      /* 接触时刻的转子计数基准 */
    static uint64_t s_surf_req_ms     = 0;      /* 上次请求转子计数的时刻 */
    uint16_t surface_flag;
    uint16_t rotor_count;
    uint64_t now;

    /* ---------- 首次进入：初始化 + 起始状态检查 ---------- */
    if (s_move_dir == 0)
    {
        pthread_mutex_lock(&g_stRotatorMutex);
        surface_flag = g_stDIStatusFlag.u8UP_WaterSurface_flag;
        rotor_count  = g_stRotatorManager_Receive.u16Rotator_Speed_Count;
        pthread_mutex_unlock(&g_stRotatorMutex);

        s_surf_verify     = false;
        s_surf_hit_cm     = 0;
        s_surf_hit_ms     = 0;
        s_surf_rotor_base = rotor_count;
        s_surf_req_ms     = 0;
        s_move_t0         = sm_now_ms();

        if (surface_flag != 0)
        {
            /* 起始就在水面以下：没有接触沿可用，只能把当前位置当水面 */
            Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
            s_h_surface = (int32_t)g_i16CarReportEncoderFishHigh;
            LOG(LOG_WARNING,
                "[简化测流] 开始找水面时已在水面以下(标志=%u),以当前位置 %d cm 作为水面",
                surface_flag, s_h_surface);
            return SM_STEP_DONE;
        }

        s_surf_armed = true;
        s_move_dir   = DETLA_DOWN;
        Relay_MotorUnbreak(RELAY_COM1_ADDR);
        Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_DOWN);
        LOG(LOG_INFO, "[简化测流] 开始下降找水面(转子计数基准 %u)", rotor_count);
        return SM_STEP_RUN;
    }

    pthread_mutex_lock(&g_stRotatorMutex);
    surface_flag = g_stDIStatusFlag.u8UP_WaterSurface_flag;
    rotor_count  = g_stRotatorManager_Receive.u16Rotator_Speed_Count;
    pthread_mutex_unlock(&g_stRotatorMutex);
    now = sm_now_ms();

    /* ================= 步骤2：已接触水面，用转子计数确认入水 ================= */
    if (s_surf_verify)
    {
        /* 计数增长：转子已被水流带动 → 确认入水，用接触时的高度 */
        if ((uint16_t)(rotor_count - s_surf_rotor_base) >= SM_SURFACE_ROTOR_DELTA)
        {
            s_h_surface = s_surf_hit_cm;
            LOG(LOG_INFO, "[简化测流] 入水确认: 转子计数 %u -> %u,水面高度 %d cm",
                s_surf_rotor_base, rotor_count, s_h_surface);
            return SM_STEP_DONE;
        }

        /* 信号又消失：浪把铅鱼托出水面（或被提起）→ 回到步骤1重新找 */
        if (surface_flag == 0)
        {
            s_surf_verify = false;
            s_surf_armed  = true;
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
            Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_DOWN);
            LOG(LOG_WARNING, "[简化测流] 接触后水面信号消失,重新下降找水面");
            return SM_STEP_RUN;
        }

        /* 周期性请求转子计数（CAR 端是"计数增加即上报"的监测模式） */
        if (s_surf_req_ms == 0 || (now - s_surf_req_ms) >= SM_SURFACE_ROTOR_REQ_MS)
        {
            s_surf_req_ms = now;
            GetTraditional_Rotator_value();
        }

        /* 超时仍无增长：静水或转子卡住，按已接触水面接受 */
        if ((now - s_surf_hit_ms) >= (uint64_t)SM_SURFACE_VERIFY_MS)
        {
            s_h_surface = s_surf_hit_cm;
            LOG(LOG_WARNING,
                "[简化测流] 接触水面 %u ms 内转子计数未增长(静水或转子未转),按已接触水面接受: %d cm",
                (unsigned)SM_SURFACE_VERIFY_MS, s_h_surface);
            return SM_STEP_DONE;
        }
        return SM_STEP_RUN;
    }

    /* ================= 步骤1：下降，找水面标志的上升沿 ================= */
    if (surface_flag == 0)
    {
        s_surf_armed = true;    /* 在水面以上，允许下一次上升沿触发 */
    }
    else if (s_surf_armed)
    {
        /* 首次接触：立刻停住并记录高度；后续浪涌的重复信号不再处理 */
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_surf_verify     = true;
        s_surf_hit_cm     = (int32_t)g_i16CarReportEncoderFishHigh;
        s_surf_hit_ms     = now;
        s_surf_rotor_base = rotor_count;
        s_surf_req_ms     = now;
        GetTraditional_Rotator_value();
        LOG(LOG_INFO, "[简化测流] 检测到水面接触: 高度 %d cm,停住等待转子计数确认入水",
            s_surf_hit_cm);
        return SM_STEP_RUN;
    }

    if (is_Motor_UpLimited())   /* 已经在顶(水面之上),兜底 */
    {
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_h_surface = (int32_t)g_fAirHight;
        LOG(LOG_WARNING, "[简化测流] 未收到水面信号,用空高 %.1f cm 作为水面基准", g_fAirHight);
        return SM_STEP_DONE;
    }

    if (sm_now_ms() - s_move_t0 > SM_DEPTH_TIMEOUT_MS)
    {
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_h_surface = (int32_t)g_fAirHight;
        LOG(LOG_WARNING, "[简化测流] 找水面超时,用空高 %.1f cm 作为水面基准", g_fAirHight);
        return SM_STEP_DONE;
    }
    return SM_STEP_RUN;
}

/* ============================================================
 *  水深：水位 - 河底高程（断面插值），不再实测水深
 * ============================================================ */
static bool sm_depth_from_section_cm(int32_t start_cm, int32_t *depth_cm)
{
    uint16_t n = g_stSection_new.u16SectionNum;
    int32_t  wl;
    int32_t  elev_cm = 0;
    uint16_t i;

    if (n == 0 || n > MAX_LINE_NUM)
    {
        LOG(LOG_ERROR, "[简化测流] 断面为空,无法按水位-河底高程计算水深");
        return false;
    }

    /* 起点距升序假设：两端夹逼 + 线性插值 */
    if (start_cm <= g_stSection_new.stSection[0].u32StartDestence)
    {
        elev_cm = g_stSection_new.stSection[0].u32RiverBedElevation;
    }
    else if (start_cm >= g_stSection_new.stSection[n - 1].u32StartDestence)
    {
        elev_cm = g_stSection_new.stSection[n - 1].u32RiverBedElevation;
    }
    else
    {
        for (i = 0; i + 1 < n; i++)
        {
            int32_t x0 = g_stSection_new.stSection[i].u32StartDestence;
            int32_t x1 = g_stSection_new.stSection[i + 1].u32StartDestence;
            int32_t y0 = g_stSection_new.stSection[i].u32RiverBedElevation;
            int32_t y1 = g_stSection_new.stSection[i + 1].u32RiverBedElevation;

            if (start_cm >= x0 && start_cm <= x1)
            {
                if (x1 == x0) elev_cm = y0;
                else          elev_cm = y0 + (int32_t)((float)(start_cm - x0) * (float)(y1 - y0) / (float)(x1 - x0));
                break;
            }
        }
    }

    wl = (int32_t)(s_plan.water_level_cm ? s_plan.water_level_cm : g_u32waterLevel);
    if (wl <= 0)
    {
        LOG(LOG_ERROR, "[简化测流] 水位无效(%d cm),无法计算水深", wl);
        return false;
    }
    if (elev_cm <= 0)
    {
        LOG(LOG_ERROR, "[简化测流] 起点距 %d cm 处断面无河底高程,无法计算水深", start_cm);
        return false;
    }

    *depth_cm = wl - elev_cm;
    if (*depth_cm <= 0)
    {
        LOG(LOG_ERROR, "[简化测流] 水深计算异常: 水位 %d - 河底 %.1f m <= 0",
            wl, (double)elev_cm / 100.0);
        return false;
    }

    LOG(LOG_INFO, "[简化测流] 起点距 %d cm: 水位 %.2f m - 河底 %.2f m = 水深 %.2f m",
        start_cm, (double)wl / 100.0, (double)elev_cm / 100.0, (double)(*depth_cm) / 100.0);
    return true;
}

/* ============================================================
 *  单点测量（拆成 起测 / 等待 / 停测 / 结算 / 结算后上报）
 * ============================================================ */
static void sm_point_begin(void)
{
    uint8_t mode = (s_plan.sensor_mode >= SM_SENSOR_ROTATOR &&
                    s_plan.sensor_mode <= SM_SENSOR_BOTH)
                   ? s_plan.sensor_mode : s_sensor_mode;

    s_use_rotator = (mode == SM_SENSOR_ROTATOR) || (mode == SM_SENSOR_BOTH);
    s_use_radar   = (mode == SM_SENSOR_NCS)     || (mode == SM_SENSOR_BOTH);

    memset(&s_pt, 0, sizeof(s_pt));
    s_pt.start_cm     = s_cur_line.start_cm;
    s_pt.pct          = s_cur_line.pct[s_point_idx];
    s_pt.element      = SM_ELEM_ROTATOR;
    s_pt.depth_m      = (float)s_line_depth_cm / 100.0f;
    s_pt.point_depth_m = s_pt.depth_m * (float)s_pt.pct / 100.0f;

    s_radar_seq0 = sm_radar_seq();

    if (s_use_radar)
    {
#if defined(DRIVE_DEVICE)
        Start_stop_Sensor_Signal stSignal;
        memset(&stSignal, 0, sizeof(stSignal));
        stSignal.u32Element = NCS;
        stSignal.u8Start_stop_signal = START_SIGNAL;
        SendSensorStartStopSignal(SD_DRIVE_ID, SD_CAR_ID, stSignal);
#endif
    }
    if (s_use_rotator)
    {
        SetRotatorMeasureState(ROTATOR_MEASURE_WAIT_START);
        GetRotatorMeasureStart(&s_c_start, &s_tv_start);
    }

    LOG(LOG_INFO, "[简化测流] 测点起测: 起点距 %d cm 相对水深 %u%% 测点水深 %.2f m",
        s_pt.start_cm, s_pt.pct, (double)s_pt.point_depth_m);
}

static void sm_point_stop(void)
{
    if (s_use_radar)
    {
#if defined(DRIVE_DEVICE)
        Start_stop_Sensor_Signal stSignal;
        memset(&stSignal, 0, sizeof(stSignal));
        stSignal.u32Element = NCS;
        stSignal.u8Start_stop_signal = STOP_SIGNAL;
        SendSensorStartStopSignal(SD_DRIVE_ID, SD_CAR_ID, stSignal);
#endif
    }
    if (s_use_rotator) SetRotatorMeasureState(ROTATOR_MEASURE_WAIT_STOP);
}

static void sm_point_calc(void)
{
    uint16_t measure_s = s_plan.measure_sec ? s_plan.measure_sec : SM_DEFAULT_MEASURE_SEC;
    float    radar_speed = 0.0f;
    bool     radar_ok;
    bool     reported = false;

    radar_ok = s_use_radar && (sm_radar_seq() != s_radar_seq0) && sm_radar_latest(&radar_speed);

    /* ---- 转子 ---- */
    if (s_use_rotator)
    {
        int32_t  dur_s;
        uint16_t delta;
        uint16_t mmps;

        GetRotatorMeasureEnd(&s_c_end, &s_tv_end);
        dur_s = (int32_t)(s_tv_end.tv_sec - s_tv_start.tv_sec);
        if (dur_s <= 0) dur_s = (int32_t)measure_s;
        delta = (s_c_end >= s_c_start) ? (uint16_t)(s_c_end - s_c_start) : s_c_end;

        /* 转子无计数(信号 0)时不要上报 0 流速：那会污染垂线平均与 VTD 汇总 */
        if (delta == 0)
        {
            LOG(LOG_WARNING, "[简化测流] 转子无计数,本点不报流速: 起点距 %d cm 相对水深 %u%% 历时 %u s",
                s_pt.start_cm, s_pt.pct, (unsigned)dur_s);
        }
        else
        {
            mmps = GenarateRotatorSpeed(delta,
                                        g_stRotatorConfig.fa_value,
                                        g_stRotatorConfig.fb_value,
                                        (int)g_stRotatorConfig.u16n_value,
                                        (uint16_t)dur_s);
            s_pt.speed_mps  = (float)mmps / 1000.0f;
            s_pt.signal_num = delta;
            s_pt.duration_s = (uint16_t)dur_s;
            s_pt.element    = SM_ELEM_ROTATOR;

            LOG(LOG_INFO, "[简化测流] 转子测点: 起点距 %d cm 相对水深 %u%% 信号 %u 历时 %u s 流速 %.3f m/s",
                s_pt.start_cm, s_pt.pct, s_pt.signal_num, s_pt.duration_s, (double)s_pt.speed_mps);

            if (s_point_cb != NULL) s_point_cb(&s_pt);
            sm_report_point(&s_pt);
            if (s_result_cnt < SM_MAX_RESULT_POINTS) s_results[s_result_cnt++] = s_pt;
            reported = true;
        }
    }

    /* ---- 雷达 ---- */
    if (radar_ok)
    {
        SM_POINT radar_pt = s_pt;

        radar_pt.element    = SM_ELEM_NCS;
        radar_pt.speed_mps  = radar_speed;
        radar_pt.signal_num = 0;
        radar_pt.duration_s = measure_s;

        if (!s_use_rotator)
        {
            radar_pt.pct           = s_cur_line.pct[s_point_idx];
            radar_pt.point_depth_m = radar_pt.depth_m * (float)radar_pt.pct / 100.0f;
        }
        else
        {
            radar_pt.pct           = 0;      /* 一起测：雷达作为水面点 */
            radar_pt.point_depth_m = 0.0f;
        }

        LOG(LOG_INFO, "[简化测流] 雷达测点: 起点距 %d cm 相对水深 %u%% 流速 %.3f m/s",
            radar_pt.start_cm, radar_pt.pct, (double)radar_speed);

        if (s_point_cb != NULL) s_point_cb(&radar_pt);
        sm_report_point(&radar_pt);
        if (s_result_cnt < SM_MAX_RESULT_POINTS) s_results[s_result_cnt++] = radar_pt;
        reported = true;
    }

    if (!reported)
    {
        LOG(LOG_WARNING, "[简化测流] 测点无有效数据: 起点距 %d cm 相对水深 %u%%",
            s_pt.start_cm, s_pt.pct);
    }
}

/* ============================================================
 *  状态机：每次只推进一步
 * ============================================================ */
/* 当前是否"只测雷达"：只测雷达时不下放铅鱼、每条垂线只测一次 */
static bool sm_radar_only(void)
{
    uint8_t mode = (s_plan.sensor_mode >= SM_SENSOR_ROTATOR &&
                    s_plan.sensor_mode <= SM_SENSOR_BOTH)
                   ? s_plan.sensor_mode : s_sensor_mode;
    return (mode == SM_SENSOR_NCS);
}

static void sm_step(void)
{
    if (!s_running) 
        return;

    if (s_paused)
    {
        /* 暂停时电机已经在 SimpleMeasure_Pause() 里停过一次；
           这里不再每 20ms 重复投递停机任务（否则任务队列每拍 +2 个任务、
           每个任务还会各起 1~2 个线程，暂停 1 分钟就能把系统打爆）。
           同时冻结所有"等待类"状态的计时，以及整次测流总超时基准，
           避免暂停时间被算进 60s 静置 / 20s 稳定 / 90 分钟总超时。 */
        if (s_state == SM_STATE_POINT_WAIT ||
            s_state == SM_STATE_LINE_SETTLE ||
            s_state == SM_STATE_POINT_STABLE ||
            s_state == SM_STATE_POINT_SETTLE)
        {
            s_state_t0 += SM_TICK_MS;
        }
        if (s_run_t0 != 0) s_run_t0 += SM_TICK_MS;

        return;
    }

    /* 整次测流看门狗：超时强制收尾,避免任何异常导致永久卡住 */
    if (s_state != SM_STATE_IDLE && s_state != SM_STATE_FINISH && s_state != SM_STATE_DONE &&
        s_run_t0 != 0 && (sm_now_ms() - s_run_t0) > (uint64_t)SM_TOTAL_TIMEOUT_MS)
    {
        LOG(LOG_ERROR, "[简化测流] 整次测流总超时(%u 分钟),强制收尾",
            (unsigned)(SM_TOTAL_TIMEOUT_MS / 60000));
        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        s_car_phase = s_fish_phase = 0;
        s_stop_req  = true;
    }

    if (s_stop_req && s_state != SM_STATE_FINISH && s_state != SM_STATE_DONE)
    {
        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        if (s_state >= SM_STATE_POINT_START && s_state <= SM_STATE_POINT_SETTLE) sm_point_stop();
        LOG(LOG_WARNING, "[简化测流] 收到停止请求,转收尾");
        sm_enter(SM_STATE_FINISH);
        return;
    }

    switch (s_state)
    {
    case SM_STATE_PREPARE:  // 准备
        s_result_cnt = 0;
        memset(s_results, 0, sizeof(s_results));
        s_line_idx  = 0;
        s_point_idx = 0;
        s_finish_step = 0;

        /* 拉偏配置：Enable_mount_pos=1 时，开测前先去拉偏位置并上升3米。
           注意：仅"运行到拉偏位置"(s_goto_only) 时保留命令下发的目标，不用配置覆盖 */
        if (!s_goto_only)
        {
            s_mount_on      = (g_stTyls_config.u8EnableMount != 0);
            s_mount_car_cm  = g_stTyls_config.i32CarAdjustPos;
            s_mount_fish_cm = (int32_t)g_stTyls_config.u16FishAdjustPos;
        }
        if (s_mount_on || s_goto_only)
        {
            LOG(LOG_DEBUG, "[简化测流] 拉偏已启用: 拉偏位置 车 %d cm / 鱼 %d cm, 到位置后上升 %d cm",
                s_mount_car_cm, s_mount_fish_cm, SM_MOUNT_RISE_CM);
        }
        s_run_t0 = sm_now_ms();
        LOG(LOG_DEBUG, "[简化测流] 开始: %u 条测线, 水位 %u cm (总超时 %u 分钟)",
            s_plan.line_num, s_plan.water_level_cm,
            (unsigned)(SM_TOTAL_TIMEOUT_MS / 60000));

        if (s_goto_only)
        {
            /* 仅"运行到拉偏位置"：先收鱼，再走车到拉偏点 */
            sm_enter(SM_STATE_FISH_RETRACT);
        }
        else if (s_mount_on)
        {
            /* 拉偏加测：人已把设备开到拉偏点，这里直接从当前位置上升 3 米，
               然后前往第一条垂线（不再回拉偏点/收顶） */
            s_rise_target  = (int32_t)g_i16CarReportEncoderFishHigh - (int32_t)sm_mount_rise_cm();
            s_skip_retract = true;
            LOG(LOG_INFO, "[简化测流] 拉偏加测: 从当前位置上升 %u cm 到 %d cm,然后前往第一条垂线",
                (unsigned)sm_mount_rise_cm(), s_rise_target);
            sm_enter(SM_STATE_MOUNT_RISE);
        }
        else
        {
            sm_enter(SM_STATE_FISH_RETRACT);      /* 正常测流：先收铅鱼到顶 */
        }
        break;

    case SM_STATE_LINE_NEXT:
        if (s_line_idx >= s_plan.line_num)
        {
            sm_enter(SM_STATE_FINISH);
            break;
        }
        s_cur_line  = s_plan.lines[s_line_idx];
        s_point_idx = 0;

        if (s_cur_line.is_depth_only)
        {
            LOG(LOG_INFO, "[简化测流] 跳过测深垂线 起点距 %d cm(水深改用断面计算)",
                s_cur_line.start_cm);
            s_line_idx++;
            break;
        }
        if (s_cur_line.point_num == 0 && !sm_radar_only())
        {
            LOG(LOG_WARNING, "[简化测流] 测线 %u 无测点,跳过", s_line_idx);
            s_line_idx++;
            break;
        }
        LOG(LOG_INFO, "[简化测流] 测线 %u: 起点距 %d cm, %u 个测点 (编码器目标 %.1f cm, 当前 %.1f cm)",
            s_line_idx, s_cur_line.start_cm, s_cur_line.point_num,
            (double)((float)s_cur_line.start_cm + (float)g_stSetCableway.stSetCablewayBody.i16StartPointDes),
            (double)g_stEncoderPara.fCarTotalSpace);
        if (sm_radar_only())
        {
            /* 只测雷达：铅鱼不动，直接走车到垂线，静置后再测 */
            sm_enter(SM_STATE_CAR_MOVE);
        }
        else if (s_skip_retract)
        {
            s_skip_retract = false;
            LOG(LOG_INFO, "[简化测流] 已在拉偏位置上方,直接前进到起点距");
            sm_enter(SM_STATE_CAR_MOVE);
        }
        else
        {
            sm_enter(SM_STATE_FISH_RETRACT);
        }
        break;

    case SM_STATE_FISH_RETRACT:
    {
        /* 第一条垂线之前 / 拉偏开场：收到顶；垂线之间只需离开水面 2 米 */
        int32_t target = (s_line_idx == 0)
                             ? SM_FISH_TOP_CM
                             : sm_line_clear_height();
        SM_STEP_RES r = sm_fish_step(target);
        if (r == SM_STEP_RUN) break;
        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_WARNING, "[简化测流] 铅鱼上提未完全到位,继续");
        }
        /* 拉偏：收鱼后先去拉偏位置；
           普通流程：第一条垂线之前先回原点校准起点距，保证每次出发位置一致 */
        if (s_mount_on || s_goto_only)
        {
            sm_enter(SM_STATE_MOUNT_CAR);
        }
        else if (s_line_idx == 0 && !s_home_done)
        {
            s_home_settled = false;
            LOG(LOG_INFO, "[简化测流] 开测前回原点校准起点距(原点处起点距 %d cm)",
                (int)sm_origin_dist_cm());
            sm_enter(SM_STATE_CAR_HOME);
        }
        else
        {
            sm_enter(SM_STATE_CAR_MOVE);
        }
        break;
    }

    case SM_STATE_CAR_HOME:
    {
        /* 回原点：目标起点距 0；压到原点限位由 sm_car_step 判为"到位"。
           到位后停留 SM_HOME_DWELL_MS，让驱动器完成零点校正（它需要连续多次
           读到原点限位才把当前点定为起点距 = 平台下发的"距0点位置"）。 */
        SM_STEP_RES r = sm_car_step_home();

        if (r == SM_STEP_RUN) break;

        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_WARNING, "[简化测流] 回原点校准失败,按当前位置继续测流");
            s_home_done = true;
            sm_enter(SM_STATE_LINE_NEXT);
            break;
        }

        if (!s_home_settled)
        {
            s_home_settled = true;
            s_state_t0     = sm_now_ms();
            LOG(LOG_INFO, "[简化测流] 已回到原点,等待零点校正 %u ms",
                (unsigned)SM_HOME_DWELL_MS);
            break;
        }

        if (sm_now_ms() - s_state_t0 < (uint64_t)SM_HOME_DWELL_MS) break;

        s_home_done = true;
        LOG(LOG_INFO, "[简化测流] 原点校准完成,当前起点距 %.1f cm,前往第一条垂线",
            (double)(g_stEncoderPara.fCarTotalSpace
                     - (float)g_stSetCableway.stSetCablewayBody.i16StartPointDes
                     - g_fCarManualZeroOffset - g_fCarManualInputOffset));
        sm_enter(SM_STATE_LINE_NEXT);
        break;
    }

    case SM_STATE_MOUNT_CAR:
    {
        SM_STEP_RES r = sm_car_step(s_mount_car_cm);
        if (r == SM_STEP_RUN) break;
        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_ERROR, "[简化测流] 移动到拉偏位置失败(车 %d cm)", s_mount_car_cm);
            sm_enter(SM_STATE_FINISH);
            break;
        }
        LOG(LOG_INFO, "[简化测流] 小车到达拉偏位置 %d cm", s_mount_car_cm);
        sm_enter(SM_STATE_MOUNT_FISH);
        break;
    }

    case SM_STATE_MOUNT_FISH:
    {
        SM_STEP_RES r = sm_fish_step(s_mount_fish_cm);
        if (r == SM_STEP_RUN) break;
        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_WARNING, "[简化测流] 铅鱼到拉偏高度失败(%d cm),继续", s_mount_fish_cm);
        }
        LOG(LOG_INFO, "[简化测流] 铅鱼到达拉偏高度 %d cm", s_mount_fish_cm);

        if (s_goto_only)
        {
            /* 仅"运行到拉偏位置"：到达后停住，不再额外上升 3 米（那是开测前的避让动作） */
            LOG(LOG_INFO, "[简化测流] 已到达拉偏位置(车 %d cm / 鱼 %d cm),结束(不上升,不计测次)",
                s_mount_car_cm, s_mount_fish_cm);
            sm_enter(SM_STATE_DONE);
            break;
        }

        s_rise_target = s_mount_fish_cm - (int32_t)sm_mount_rise_cm();   /* 高度减小=上升 */
        sm_enter(SM_STATE_MOUNT_RISE);
        break;
    }

    case SM_STATE_MOUNT_RISE:
    {
        SM_STEP_RES r = sm_fish_step(s_rise_target);
        if (r == SM_STEP_RUN) break;
        LOG(LOG_INFO, "[简化测流] 已从拉偏位置上升 %u cm 到 %d cm",
            (unsigned)sm_mount_rise_cm(), s_rise_target);

        if (s_goto_only)
        {
            /* 单纯"去拉偏位置"：完成任务,不测流、不报 VTD */
            LOG(LOG_INFO, "[简化测流] 已运行到拉偏位置,结束(不计测次)");
            sm_enter(SM_STATE_DONE);
        }
        else
        {
            s_skip_retract = true;      /* 已在拉偏位置上方3米,直接前进到起点距 */
            sm_enter(SM_STATE_LINE_NEXT);
        }
        break;
    }

    case SM_STATE_CAR_MOVE:
    {
        SM_STEP_RES r = sm_car_step(s_cur_line.start_cm);
        if (r == SM_STEP_RUN) break;
        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_ERROR, "[简化测流] 移动到测线 %u 失败,跳过", s_line_idx);
            s_line_idx++;
            sm_enter(SM_STATE_LINE_NEXT);
            break;
        }
        LOG(LOG_INFO, "[简化测流] 小车到位: 起点距 %d cm (误差 %.1f cm)",
            s_cur_line.start_cm,
            (double)((float)(s_cur_line.start_cm + g_stSetCableway.stSetCablewayBody.i16StartPointDes)
                     - g_stEncoderPara.fCarTotalSpace));
        if (sm_radar_only())
        {
            /* 只测雷达：不下放铅鱼，先静置 1 分钟再测 */
            sm_enter(SM_STATE_LINE_SETTLE);
        }
        else
        {
            sm_enter(SM_STATE_FISH_SURFACE);
        }
        break;
    }

    case SM_STATE_LINE_SETTLE:
    {
        /* 只测雷达：到垂线后静置 1 分钟(水流稳定)，水深用断面计算 */
        if (sm_now_ms() - s_state_t0 < (uint64_t)SM_RADAR_SETTLE_MS)
        {
            break;
        }
        if (!sm_depth_from_section_cm(s_cur_line.start_cm, &s_line_depth_cm))
        {
            LOG(LOG_ERROR, "[简化测流] 测线 %u 水深计算失败,跳过", s_line_idx);
            s_line_idx++;
            sm_enter(SM_STATE_LINE_NEXT);
            break;
        }
        LOG(LOG_INFO, "[简化测流] 雷达静置 %u 秒结束,开始测量(起点距 %d cm, 水深 %.2f m)",
            (unsigned)(SM_RADAR_SETTLE_MS / 1000), s_cur_line.start_cm,
            (double)s_line_depth_cm / 100.0);
        sm_enter(SM_STATE_POINT_START);
        break;
    }

    case SM_STATE_FISH_SURFACE:
    {
        SM_STEP_RES r = sm_fish_find_surface();
        if (r == SM_STEP_RUN) break;

        /* 水面到手，用水位-河底高程算水深 */
        if (!sm_depth_from_section_cm(s_cur_line.start_cm, &s_line_depth_cm))
        {
            LOG(LOG_ERROR, "[简化测流] 测线 %u 水深计算失败,跳过", s_line_idx);
            s_line_idx++;
            sm_enter(SM_STATE_LINE_NEXT);
            break;
        }
        sm_enter(SM_STATE_POINT_DESCEND);
        break;
    }

    case SM_STATE_POINT_DESCEND:
    {
        int32_t pct_cm = (int32_t)((float)s_line_depth_cm * (float)s_cur_line.pct[s_point_idx] / 100.0f);
        int32_t target = s_h_surface + pct_cm;
        SM_STEP_RES r  = sm_fish_step(target);

        if (r == SM_STEP_RUN) break;
        if (r == SM_STEP_FAIL)
        {
            LOG(LOG_ERROR, "[简化测流] 下放到测点失败: 起点距 %d cm 相对水深 %u%%",
                s_cur_line.start_cm, s_cur_line.pct[s_point_idx]);
            s_point_idx++;      /* 换下一个测点 */
            if (s_point_idx >= s_cur_line.point_num) sm_enter(SM_STATE_LINE_DONE);
            break;
        }
        /* 到位后先稳定 20 秒再起测 */
        sm_enter(SM_STATE_POINT_STABLE);
        break;
    }

    case SM_STATE_POINT_STABLE:
        if (sm_now_ms() - s_state_t0 >= (uint64_t)SM_POINT_STABLE_MS)
        {
            LOG(LOG_INFO, "[简化测流] 测点稳定 %u 秒结束,开始测量(相对水深 %u%%)",
                (unsigned)(SM_POINT_STABLE_MS / 1000), s_cur_line.pct[s_point_idx]);
            sm_enter(SM_STATE_POINT_START);
        }
        break;

    case SM_STATE_POINT_START:
        sm_point_begin();
        sm_enter(SM_STATE_POINT_WAIT);
        break;

    case SM_STATE_POINT_WAIT:
    {
        uint16_t measure_s = s_plan.measure_sec ? s_plan.measure_sec : SM_DEFAULT_MEASURE_SEC;
        uint64_t elapsed   = sm_now_ms() - s_state_t0;
        uint64_t limit_ms  = (uint64_t)measure_s * 1000U;

        /* 雷达：收到数据即可；转子：必须等测量时长到 */
        bool radar_got  = (!s_use_radar)   || (sm_radar_seq() != s_radar_seq0);
        bool rotor_done = (!s_use_rotator) || (elapsed >= limit_ms);

        if (radar_got && rotor_done)
        {
            sm_enter(SM_STATE_POINT_STOP);
            break;
        }

        if (elapsed >= limit_ms + SM_POINT_TIMEOUT_EXTRA_MS)
        {
            LOG(LOG_WARNING, "[简化测流] 测点等待超时(雷达%s,转子%s),结束本点",
                radar_got ? "已收到" : "未收到", rotor_done ? "时长已到" : "时长未到");
            sm_enter(SM_STATE_POINT_STOP);
        }
        break;
    }

    case SM_STATE_POINT_STOP:
        sm_point_stop();
        sm_enter(SM_STATE_POINT_SETTLE);
        break;

    case SM_STATE_POINT_SETTLE:
        if (sm_now_ms() - s_state_t0 >= SM_STOP_SETTLE_MS)
        {
            sm_enter(SM_STATE_POINT_CALC);
        }
        break;

    case SM_STATE_POINT_CALC:
        sm_point_calc();
        if (sm_radar_only())
        {
            /* 只测雷达：一条垂线只测一次，直接进入下一条 */
            sm_enter(SM_STATE_LINE_DONE);
            break;
        }
        s_point_idx++;
        if (s_point_idx >= s_cur_line.point_num) sm_enter(SM_STATE_LINE_DONE);
        else                                     sm_enter(SM_STATE_POINT_DESCEND);
        break;

    case SM_STATE_LINE_DONE:
        s_line_idx++;
        sm_enter(SM_STATE_LINE_NEXT);
        break;

    case SM_STATE_FINISH:
    {
        SM_STEP_RES r;

        if (s_mount_on && !s_goto_only)
        {
            /* 启用拉偏：升到水面以上2米 -> 小车到拉偏位置 -> 铅鱼到拉偏高度 -> 等人工操作 */
            if (s_finish_step == 0)
            {
                r = sm_fish_step(sm_line_clear_height());
                if (r == SM_STEP_RUN) return;   /* 还在上升：等下一拍，绝不能提前宣告结束 */
                s_car_phase = s_fish_phase = 0;
                s_finish_step = 1;
            }
            if (s_finish_step == 1)
            {
                r = sm_car_step(s_mount_car_cm);
                if (r == SM_STEP_RUN) return;
                s_car_phase = s_fish_phase = 0;
                s_finish_step = 2;
            }
            if (s_finish_step == 2)
            {
                r = sm_fish_step(s_mount_fish_cm);
                if (r == SM_STEP_RUN) return;
                s_finish_step = 3;
            }
            LOG(LOG_INFO, "[简化测流] 测流结束,已停在拉偏位置(车 %d cm / 鱼 %d cm),等待人工收鱼或回仓",
                s_mount_car_cm, s_mount_fish_cm);
            sm_enter(SM_STATE_DONE);
            break;
        }

        /* 普通测流收尾：收鱼到顶 -> 小车回原点 -> 上报最终结果
           （注意：只有"启用拉偏"的收尾才是升到水面以上 2 米再回拉偏点） */
        r = sm_fish_step(SM_FISH_TOP_CM);
        if (r == SM_STEP_RUN) break;
        r = sm_car_step_home();
        if (r == SM_STEP_RUN) break;
        sm_enter(SM_STATE_DONE);
        break;
    }

    case SM_STATE_DONE:
    {
        uint8_t code = (uint8_t)(s_stop_req ? 1 : 0);

        if (!s_goto_only)
        {
            /* 按自定义协议上报 3.1.11 / 3.1.23 */
            sm_send_final_reports();

            if (s_result_cb != NULL) s_result_cb(code, s_results, s_result_cnt);
            sm_report_done(code, s_result_cnt);
            LOG(LOG_INFO, "[简化测流] 结束: 共 %u 个测点, 状态码 %u", s_result_cnt, code);
        }
        else
        {
            LOG(LOG_INFO, "[简化测流] 去拉偏位置任务结束");
        }
        /* 注意：定时器不在这里 remove（在自身回调里删除可能死锁），
           它保留但 sm_step() 因 s_running=false 会立即返回；
           下次开测时 remove_timer + add_timer 重新创建。 */

        s_running  = false;
        s_paused   = false;
        s_stop_req = false;
        s_move_dir = 0;
        sm_enter(SM_STATE_IDLE);
        break;
    }

    default:
        sm_enter(SM_STATE_IDLE);
        break;
    }
}

/* 定时器回调：状态机唯一驱动源 */
static void sm_tick_cb(void *arg)
{
    (void)arg;
    sm_step();
}

/* ============================================================
 *  任务入口：只负责校验+启动定时器，立即返回（不阻塞线程池）
 * ============================================================ */
/* 任务参数由 dtudata 深拷贝后转交：回调负责释放 pData 与结构体本身 */
static void sm_free_task_arg(void *arg)
{
    CommandProcParam *p = (CommandProcParam *)arg;
    if (p == NULL) return;
    free(p->pData);
    free(p);
}

void SimpleMeasureTask(void *arg)
{
    CommandProcParam *pstParam = (CommandProcParam *)arg;
    uint32_t water_level_cm = 0;

    if (s_running)
    {
        LOG(LOG_WARNING, "[简化测流] 已在运行,忽略本次启动");
        sm_free_task_arg(arg);
        return;
    }

    /* 允许入口带 4 字节水位(cm) */
    if (pstParam != NULL && pstParam->pData != NULL && pstParam->u16datalen >= sizeof(uint32_t))
    {
        memcpy(&water_level_cm, pstParam->pData, sizeof(uint32_t));
    }
    /* 1000000 是平台"未指定水位"的哨兵值（=10000.00m），必须换成实测水位 */
    if (water_level_cm == 0 || water_level_cm == 1000000)
    {
        water_level_cm = g_u32waterLevel;
    }

    /* 触摸屏"加测"使用的是自动测流参数里配置的测线（平台/触摸屏下发的
       SET_AUTO_MEASURE）。旧逻辑只在 s_plan.line_num==0 时才重建，于是会用上
       上一次四川任务遗留的方案（测线起点距可能是 0），表现出"直接去原点"。
       四川 GO 会先下发 SM_PLAN(SetPlan) 再发 ADD_MEASURE，那种情况保留远程方案。 */
    if (!s_plan_from_remote && g_stAutoMeasure.stAutoMeaHead.u8ModeNum > 0)
    {
        if (SimpleMeasure_BuildPlanFromAutoMeasure() == SUCCESS)
        {
            LOG(LOG_INFO, "[简化测流] 已按自动测流参数重建方案: %u 条测线", s_plan.line_num);
        }
        else
        {
            LOG(LOG_WARNING, "[简化测流] 自动测流参数无效,沿用现有方案");
        }
    }
    s_plan_from_remote = false;

    if (s_plan.line_num == 0)
    {
        if (SimpleMeasure_BuildPlanFromAutoMeasure() != SUCCESS)
        {
            LOG(LOG_ERROR, "[简化测流] 无可用测流方案,退出");
            sm_free_task_arg(arg);
            return;
        }
    }
    if (water_level_cm != 0) s_plan.water_level_cm = water_level_cm;

    s_running  = true;
    s_paused   = false;
    s_stop_req = false;
    s_move_dir = 0;
    s_goto_only = false;
    s_skip_retract = false;
    s_home_done = false;
    sm_enter(SM_STATE_PREPARE);

    if (s_timer_id >= 0) remove_timer(s_timer_id);
    s_timer_id = add_timer_lane(SM_TICK_MS, SM_TICK_MS, TIMER_REPEAT, 0, sm_tick_cb, NULL, SM_NULL_TASK_ID, TIMER_LANE_MOTOR);
    if (s_timer_id < 0)
    {
        LOG(LOG_ERROR, "[简化测流] 状态机定时器创建失败");
        s_running = false;
    }
    else
    {
        LOG(LOG_DEBUG, "[简化测流] 状态机已启动(%d ms 周期), 水位 %u cm, %u 条测线",
            SM_TICK_MS, s_plan.water_level_cm, s_plan.line_num);
    }

    sm_free_task_arg(arg);
}

void SimpleMeasure_GotoMount(int32_t car_cm, int32_t fish_cm)
{
    if (s_running)
    {
        LOG(LOG_WARNING, "[简化测流] 正在测流,忽略\"去拉偏位置\"指令");
        return;
    }

    s_mount_on      = true;
    s_mount_car_cm  = car_cm;
    s_mount_fish_cm = fish_cm;
    s_goto_only     = true;

    s_running  = true;
    s_paused   = false;
    s_stop_req = false;
    s_move_dir = 0;
    s_run_t0   = sm_now_ms();
    sm_enter(SM_STATE_PREPARE);

    if (s_timer_id >= 0) remove_timer(s_timer_id);
    s_timer_id = add_timer_lane(SM_TICK_MS, SM_TICK_MS, TIMER_REPEAT, 0, sm_tick_cb, NULL, SM_NULL_TASK_ID, TIMER_LANE_MOTOR);
    if (s_timer_id < 0)
    {
        LOG(LOG_ERROR, "[简化测流] 状态机定时器创建失败(去拉偏位置)");
        s_running = false;
        return;
    }

    LOG(LOG_INFO, "[简化测流] 收到\"运行到拉偏位置\": 车 %d cm / 鱼 %d cm", car_cm, fish_cm);
}

void SimpleMeasure_Pause(void)
{
    if (!s_running || s_paused) return;
    s_paused = true;
    Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
    Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
    LOG(LOG_DEBUG, "[简化测流] 暂停");
}

void SimpleMeasure_Resume(void)
{
    if (!s_running || !s_paused) return;
    s_paused = false;
    LOG(LOG_DEBUG, "[简化测流] 继续");
}

void SimpleMeasure_Stop(void)
{
    if (!s_running) return;
    s_stop_req = true;
    s_paused   = false;
    Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
    Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
    LOG(LOG_DEBUG, "[简化测流] 请求停止");
}

/**
 * @brief 紧急停止：立即停机并复位状态机，不执行收尾动作
 *
 * SimpleMeasure_Stop() 走的是"停止测量"流程：状态机会进入 FINISH，
 * 依次收铅鱼到顶、小车回拉偏位置/原点 —— 对紧急停止来说这是错的
 * （急停时反而会产生新的运动）。急停必须直接停、直接复位。
 */
void SimpleMeasure_Abort(void)
{
    bool was_running = s_running;

    /* 正在测量的传感器要停掉：雷达(NCS)/转子不会因为走 FINISH 而自停 */
    if (s_use_radar || s_use_rotator)
    {
        sm_point_stop();
        s_use_radar = false;
        s_use_rotator = false;
    }

    s_stop_req  = false;      /* 关键：不进入 FINISH 收尾 */
    s_paused    = false;
    s_running   = false;
    s_goto_only = false;
    s_mount_on  = false;
    s_move_dir  = 0;

    if (s_timer_id >= 0)
    {
        remove_timer(s_timer_id);
        s_timer_id = -1;
    }

    sm_enter(SM_STATE_IDLE);

    Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
    Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);

    LOG(LOG_WARNING, "[简化测流] 紧急停止：直接停机并复位(was_running=%d),不执行收尾动作",
        (int)was_running);
}
