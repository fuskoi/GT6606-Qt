/**
 * @file sichuan_ams_report.c
 * @brief 四川规约上行报文：测点 V 帧（实时）+ 测流结果 VTD 帧（汇总）
 *
 * 数据来源：DRIVE 简化状态机通过内部命令 SICHUAN_MEA_POINT_INNER / SICHUAN_MEA_DONE_INNER 实时上报,
 *           不查数据库、不按时间段检索。
 */

#include "sichuan_ams.h"
#include "simple_measure.h"
#include "Common.h"
#include "log.h"
#include "WebSeriver.h"
#include "sichuan_history.h"
#include "flow_report.h"
#include "dacai.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

/* 由 sichuan_ams_link.c 提供的组帧发送 */
extern int SichuanAmsSendBodyExternal(const char *body);
extern int SichuanAmsIsReady(void);

/* 本次测流会话数据 */
#define SC_SESSION_MAX  SM_MAX_RESULT_POINTS

typedef struct
{
    bool     active;
    uint32_t water_level_cm;
    uint16_t count;
    SM_POINT points[SC_SESSION_MAX];
} SC_SESSION;

static SC_SESSION s_sess;
/* 会话缓存被两个线程访问：zigbee_Data_proc(测点/结束) 与 四川处理线程(开始/补发) */
static pthread_mutex_t s_sess_mutex = PTHREAD_MUTEX_INITIALIZER;
static uint16_t   s_flow_serial = 0;      /* 测次流水 1..999 */
static uint32_t   s_cur_serial = 0;       /* 本次测流使用的测次 */
static time_t     s_session_start = 0;

void SichuanAms_BeginSession(uint32_t water_level_cm)
{
    pthread_mutex_lock(&s_sess_mutex);
    memset(&s_sess, 0, sizeof(s_sess));
    s_sess.active = true;
    s_sess.water_level_cm = water_level_cm;
    s_session_start = time(NULL);

    s_flow_serial++;
    if (s_flow_serial > 999) s_flow_serial = 1;
    s_cur_serial = s_flow_serial;
    pthread_mutex_unlock(&s_sess_mutex);

    LOG(LOG_INFO, "[四川] 测流会话开始, 水位 %u cm, 测次 %u", water_level_cm, s_cur_serial);
}

void SichuanAms_EndSession(void)
{
    pthread_mutex_lock(&s_sess_mutex);
    s_sess.active = false;
    uint16_t cnt = s_sess.count;
    pthread_mutex_unlock(&s_sess_mutex);
    LOG(LOG_INFO, "[四川] 测流会话结束, 共 %u 个测点", cnt);
}

/* ============================================================
 *  测点实时上报：ST <站号> V <流速> DI <起点距> P <相对水深> CN 102 ckNN
 * ============================================================ */
void SichuanAmsOnPoint(const SM_POINT *pt)
{
    char body[160];

    if (pt == NULL) return;

    /* 缓存（供最后 VTD 汇总） */
    pthread_mutex_lock(&s_sess_mutex);
    if (s_sess.count < SC_SESSION_MAX)
    {
        s_sess.points[s_sess.count++] = *pt;
    }
    else
    {
        LOG(LOG_WARNING, "[四川] 测点缓存已满(%d),丢弃后续测点", SC_SESSION_MAX);
    }
    pthread_mutex_unlock(&s_sess_mutex);

    /* 每个测点（转子/雷达）带时间戳落盘，供 TB/TE 历史补发 */
    SichuanHistory_AddSample(pt, s_cur_serial, s_sess.water_level_cm, time(NULL));

    if (!s_sess.active || !SichuanAmsIsReady()) return;

    /* 测深垂线没有流速,不发 V 帧（其水深会体现在最终的断面/流量数据里） */
    if (pt->element == SM_ELEM_DEPTH || pt->pct == 0xFF) return;

    snprintf(body, sizeof(body), "ST %s V %.3f DI %.2f P %.2f CN 102",
             (SichuanAmsLocalStationStr()),
             (double)pt->speed_mps,
             (double)(pt->start_cm / 100.0f),
             (double)(pt->pct / 100.0f));
    SichuanAmsSendBodyExternal(body);
}

/* ============================================================
 *  流量计算（中断面法/梯形累加）：由测点(起点距/水深/流速)算面积、流量
 * ============================================================ */
typedef struct
{
    int32_t start_cm;       /* 起点距 */
    float   depth_m;        /* 垂线水深 */
    float   mean_v_mps;     /* 垂线平均流速 */
    bool    has_mean_v;
} SC_VERTICAL;

typedef struct
{
    float area_m2;      /* WA 水道面积 */
    float width_m;      /* WW 水面宽 */
    float flow_m3s;     /* Q  流量 */
    float max_depth_m;  /* MWD 最大水深 */
    float avg_depth_m;  /* AWD 平均水深 */
    float avg_vel_mps;  /* AFR 平均流速 */
    float max_vel_mps;  /* MFR 最大测点流速 */
    uint16_t used;      /* 参与计算的垂线数 */
} SC_FLOW;

#define SC_MAX_VERTICAL  64
#define SC_BANK_ALPHA    0.7f   /* 岸边系数（斜坡岸边经验值） */

/* 按相对水深给垂线平均流速（规范常用权重） */
/* 参与流量汇总的测点：传统转子 或 NCS 雷达。
   现场默认"只测雷达"时测点 element 是 SM_ELEM_NCS，若只认 ROTATOR，
   汇总流量会恒为 0（V 帧实时上报不筛 element，所以现象很隐蔽）。
   测深点(SM_ELEM_DEPTH)没有流速，不能参与。 */
static bool SichuanPointHasVelocity(const SM_POINT *p)
{
    return (p->element == SM_ELEM_ROTATOR || p->element == SM_ELEM_NCS);
}

static float SichuanVerticalMeanVelocity(const SM_POINT *pts, uint16_t n,
                                         uint16_t *idx, uint16_t cnt)
{
    float v_surface = 0.0f, v_02 = 0.0f, v_06 = 0.0f, v_08 = 0.0f, v_bottom = 0.0f;
    bool  has_surface = false, has02 = false, has06 = false, has08 = false, has_bottom = false;
    float sum = 0.0f;
    uint16_t i;

    (void)n; (void)pts;

    for (i = 0; i < cnt; i++)
    {
        const SM_POINT *p = &pts[idx[i]];
        float v = p->speed_mps;

        if (!SichuanPointHasVelocity(p)) continue;

        if (p->pct <= 5)            { v_surface = v; has_surface = true; }
        else if (p->pct >= 15 && p->pct <= 25) { v_02 = v; has02 = true; }
        else if (p->pct >= 55 && p->pct <= 65) { v_06 = v; has06 = true; }
        else if (p->pct >= 75 && p->pct <= 85) { v_08 = v; has08 = true; }
        else if (p->pct >= 95)      { v_bottom = v; has_bottom = true; }
        sum += v;
    }

    /* 五点法 / 三点法 / 二点法 / 一点法 */
    if (has_surface && has02 && has06 && has08 && has_bottom)
        return (v_surface + 3.0f * v_02 + 3.0f * v_06 + 2.0f * v_08 + v_bottom) / 10.0f;
    if (has02 && has06 && has08)
        return (v_02 + 2.0f * v_06 + v_08) / 4.0f;
    if (has02 && has08)
        return (v_02 + v_08) / 2.0f;
    if (cnt == 0)
        return 0.0f;

    return sum / (float)cnt;    /* 其它组合：算术平均 */
}

/* 水位线与断面求交，返回水边起点距(cm)；失败返回 INT32_MIN */
static int32_t SichuanBankEdge(int32_t water_level_cm, bool left_side)
{
    uint16_t n = g_stSection_new.u16SectionNum;
    int32_t best = INT32_MIN;
    int32_t best_dist = INT32_MIN;

    if (n < 2) return INT32_MIN;

    for (uint16_t i = 0; i + 1 < n; i++)
    {
        int32_t h1 = (int32_t)g_stSection_new.stSection[i].u32RiverBedElevation;
        int32_t h2 = (int32_t)g_stSection_new.stSection[i + 1].u32RiverBedElevation;
        int32_t d1 = (int32_t)g_stSection_new.stSection[i].u32StartDestence;
        int32_t d2 = (int32_t)g_stSection_new.stSection[i + 1].u32StartDestence;

        if ((h1 - water_level_cm) == 0 || (h2 - water_level_cm) == 0 ||
            ((h1 - water_level_cm) > 0) != ((h2 - water_level_cm) > 0))
        {
            /* 线性插值求交点 */
            float k = 0.0f;
            if (h2 != h1) k = (float)(water_level_cm - h1) / (float)(h2 - h1);
            int32_t d = d1 + (int32_t)(k * (float)(d2 - d1));

            if (left_side) { if (best_dist == INT32_MIN || d < best_dist) { best_dist = d; best = d; } }
            else           { if (best_dist == INT32_MIN || d > best_dist) { best_dist = d; best = d; } }
        }
    }
    return best;
}

static void SichuanCalcFlow(const SM_POINT *pts, uint16_t n, SC_FLOW *out)
{
    SC_VERTICAL verts[SC_MAX_VERTICAL];
    uint16_t vcnt = 0;
    uint16_t i, j;

    memset(out, 0, sizeof(*out));
    memset(verts, 0, sizeof(verts));

    /* 1) 按起点距归并成"垂线"，并算垂线平均流速 */
    for (i = 0; i < n; i++)
    {
        int32_t dist = pts[i].start_cm;

        if (!SichuanPointHasVelocity(&pts[i])) continue;

        for (j = 0; j < vcnt; j++)
        {
            if (verts[j].start_cm == dist) break;
        }
        if (j == vcnt)
        {
            if (vcnt >= SC_MAX_VERTICAL) continue;
            verts[vcnt].start_cm = dist;
            verts[vcnt].depth_m = pts[i].depth_m;
            vcnt++;
        }
        if (pts[i].speed_mps > out->max_vel_mps) out->max_vel_mps = pts[i].speed_mps;
    }

    for (j = 0; j < vcnt; j++)
    {
        uint16_t idx[SM_MAX_POINTS];
        uint16_t cnt = 0;

        for (i = 0; i < n; i++)
        {
            if (!SichuanPointHasVelocity(&pts[i])) continue;
            if (pts[i].start_cm != verts[j].start_cm) continue;
            if (cnt < SM_MAX_POINTS) idx[cnt++] = i;
        }
        verts[j].mean_v_mps = SichuanVerticalMeanVelocity(pts, n, idx, cnt);
        verts[j].has_mean_v = (cnt > 0);
        if (verts[j].depth_m > out->max_depth_m) out->max_depth_m = verts[j].depth_m;
    }

    if (vcnt == 0) return;

    /* 2) 部分面积/部分流量：相邻垂线梯形 + 两岸三角形(岸边系数) */
    for (j = 0; j + 1 < vcnt; j++)
    {
        float dx = (float)(verts[j + 1].start_cm - verts[j].start_cm) / 100.0f;
        float h  = (verts[j].depth_m + verts[j + 1].depth_m) / 2.0f;
        float vm = (verts[j].mean_v_mps + verts[j + 1].mean_v_mps) / 2.0f;
        float area;

        if (dx <= 0.0f) continue;
        area = dx * h;
        out->area_m2 += area;
        out->flow_m3s += area * vm;
        out->used++;
    }

    /* 岸边：用断面与水位求水边；求不到则用水深最简单的三角近似 */
    {
        int32_t wl = (int32_t)(s_sess.water_level_cm);
        int32_t left_edge  = SichuanBankEdge(wl, true);
        int32_t right_edge = SichuanBankEdge(wl, false);

        if (left_edge == INT32_MIN)  left_edge  = verts[0].start_cm;
        if (right_edge == INT32_MIN) right_edge = verts[vcnt - 1].start_cm;

        {
            float dxl = (float)(verts[0].start_cm - left_edge) / 100.0f;
            float dxr = (float)(right_edge - verts[vcnt - 1].start_cm) / 100.0f;

            if (dxl > 0.0f)
            {
                float area = 0.5f * dxl * verts[0].depth_m;
                out->area_m2 += area;
                out->flow_m3s += area * (SC_BANK_ALPHA * verts[0].mean_v_mps);
            }
            if (dxr > 0.0f)
            {
                float area = 0.5f * dxr * verts[vcnt - 1].depth_m;
                out->area_m2 += area;
                out->flow_m3s += area * (SC_BANK_ALPHA * verts[vcnt - 1].mean_v_mps);
            }
            out->width_m = (float)(right_edge - left_edge) / 100.0f;
        }
    }

    if (out->width_m <= 0.0f)
        out->width_m = (float)(verts[vcnt - 1].start_cm - verts[0].start_cm) / 100.0f;

    if (out->width_m > 0.0f) out->avg_depth_m = out->area_m2 / out->width_m;
    if (out->area_m2 > 0.0f) out->avg_vel_mps = out->flow_m3s / out->area_m2;
}

/* ============================================================
 *  测流结果上报：
 *  ST <站号> ID <测次> TT <时间> Z01 <水位> Q <流量> WA WW MWD AWD AFR MFR
 *     VTD <起点距 水深 流速>… CN 102 ckNN
 * ============================================================ */
void SichuanAmsOnMeasureDone(uint8_t code, uint16_t count, uint32_t water_level_cm)
{
    char   body[1024];
    int    n;
    time_t now = time(NULL);
    struct tm tmv;
    SC_FLOW flow;

    pthread_mutex_lock(&s_sess_mutex);

    if (water_level_cm != 0) s_sess.water_level_cm = water_level_cm;

    if (count != s_sess.count)
    {
        LOG(LOG_WARNING, "[四川] 结束帧测点数 %u 与缓存 %u 不一致,以缓存为准", count, s_sess.count);
    }

    localtime_r(&now, &tmv);

    SichuanCalcFlow(s_sess.points, s_sess.count, &flow);

    if (s_cur_serial == 0)
    {
        s_flow_serial++;
        if (s_flow_serial > 999) s_flow_serial = 1;
        s_cur_serial = s_flow_serial;
    }

    n = snprintf(body, sizeof(body),
                 "ST %s ID %02d%03d TT %02d%02d%02d%02d Z01 %.2f "
                 "Q %.2f WA %.2f WW %.2f MWD %.2f AWD %.2f AFR %.2f MFR %.2f VTD",
                 SichuanAmsLocalStationStr(),
                 (tmv.tm_year + 1900) % 100, s_cur_serial,
                 tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min,
                 (double)(s_sess.water_level_cm / 100.0f),
                 (double)flow.flow_m3s, (double)flow.area_m2, (double)flow.width_m,
                 (double)flow.max_depth_m, (double)flow.avg_depth_m,
                 (double)flow.avg_vel_mps, (double)flow.max_vel_mps);

    /* VTD 三位一组：起点距 水深 流速 */
    for (uint16_t i = 0; i < s_sess.count && n > 0 && n < (int)sizeof(body) - 40; i++)
    {
        if (s_sess.points[i].element == SM_ELEM_DEPTH) continue;
        if (s_sess.points[i].depth_m <= 0.0f) continue;

        n += snprintf(body + n, sizeof(body) - n, " %.2f %.2f %.2f",
                      (double)(s_sess.points[i].start_cm / 100.0f),
                      (double)(s_sess.points[i].point_depth_m > 0.0f
                               ? s_sess.points[i].point_depth_m
                               : s_sess.points[i].depth_m),
                      (double)s_sess.points[i].speed_mps);
    }

    snprintf(body + n, sizeof(body) - n, " CN 102");

    /* 汇总记录落盘（TB/TE 补发用） */
    SichuanHistory_AddResult(s_cur_serial, s_sess.water_level_cm,
                             flow.flow_m3s, flow.avg_vel_mps, s_session_start);

#if defined(RTU_DEVICE)
    /* 转子流量报表 CSV：在解锁前拷贝会话测点，避免并发改写 */
    {
        SM_POINT report_pts[SC_SESSION_MAX];
        uint16_t report_n = s_sess.count;
        uint32_t wl = s_sess.water_level_cm;
        uint16_t ser = (uint16_t)s_cur_serial;
        time_t t0 = s_session_start;
        time_t t1 = time(NULL);
        SC_FLOW flow_copy = flow;
        if (report_n > SC_SESSION_MAX)
            report_n = SC_SESSION_MAX;
        memcpy(report_pts, s_sess.points, sizeof(SM_POINT) * report_n);
        pthread_mutex_unlock(&s_sess_mutex);

        /* 同步到界面用的最终结果（流量内部单位 0.1 m3/s） */
        g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u16Element = ROTATOR;
        g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32WaterFlow =
            (uint32_t)(flow_copy.flow_m3s * 10.0f + 0.5f);
        g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32Area =
            (uint32_t)(flow_copy.area_m2 * 10.0f + 0.5f);
        g_FinalResult[AUTO_MEASUREMENT_ROTATOR].u32AvagerSpeed =
            (uint32_t)(flow_copy.avg_vel_mps * 1000.0f + 0.5f);

        FlowReport_SaveRotatorCsv(report_pts, report_n, wl,
                                  flow_copy.flow_m3s, flow_copy.area_m2, flow_copy.width_m,
                                  flow_copy.max_depth_m, flow_copy.avg_depth_m,
                                  flow_copy.avg_vel_mps, flow_copy.max_vel_mps, ser,
                                  t0, t1);
    }
#else
    pthread_mutex_unlock(&s_sess_mutex);
#endif

    LOG(LOG_INFO, "[四川] 测流结果: 流量 %.2f m3/s 面积 %.2f 水面宽 %.2f 测点 %u (code=%u)",
        (double)flow.flow_m3s, (double)flow.area_m2, (double)flow.width_m, flow.used, code);

    if (SichuanAmsIsReady())
    {
        SichuanAmsSendBodyExternal(body);
    }
}

/* ============================================================
 *  TB/TE 历史数据补发
 *   时间串：mmddhhnn（8位）或 yymmddhhmm（10位）
 *   回复：每个测次一条 ST … ID … TT … Z01 … Q … V … CN 102
 * ============================================================ */
static bool SichuanParseHistTime(const char *s, time_t *out)
{
    struct tm tmv;
    time_t now = time(NULL);
    int year, mon, day, hour, min, sec = 0;

    if (s == NULL) return false;

    if (strlen(s) == 8)
    {
        if (sscanf(s, "%2d%2d%2d%2d", &mon, &day, &hour, &min) != 4) return false;
        year = localtime(&now)->tm_year + 1900;
    }
    else if (strlen(s) == 10)
    {
        if (sscanf(s, "%2d%2d%2d%2d%2d", &year, &mon, &day, &hour, &min) != 5) return false;
        year += 2000;
    }
    else return false;

    memset(&tmv, 0, sizeof(tmv));
    tmv.tm_year = year - 1900;
    tmv.tm_mon  = mon - 1;
    tmv.tm_mday = day;
    tmv.tm_hour = hour;
    tmv.tm_min  = min;
    tmv.tm_sec  = sec;
    tmv.tm_isdst = -1;

    *out = mktime(&tmv);

    /* 8位时间只给月日时分：若算出来比现在晚很多，说明跨年，回退一年 */
    if (strlen(s) == 8 && (*out) > now + 86400)
    {
        tmv.tm_year -= 1;
        *out = mktime(&tmv);
    }
    return ((*out) != (time_t)-1);
}

typedef struct
{
    int sent;
} SC_HIST_SEND_CTX;

#define SC_HIST_MAX_REPLY 100

static bool SichuanHistSendCb(const SC_HIST_REC *rec, void *user)
{
    SC_HIST_SEND_CTX *ctx = (SC_HIST_SEND_CTX *)user;
    char  body[160];
    struct tm tmv;
    time_t tt = (time_t)rec->u32Time;

    if (rec->u32Type != SC_HIST_REC_RESULT) return true;   /* 只补发测次汇总 */

    localtime_r(&tt, &tmv);
    snprintf(body, sizeof(body),
             "ST %s ID %02d%03u TT %02d%02d%02d%02d Z01 %.2f Q %.2f V %.2f CN 102",
             SichuanAmsLocalStationStr(),
             (tmv.tm_year + 1900) % 100, (unsigned)(rec->u32Serial % 1000),
             tmv.tm_mon + 1, tmv.tm_mday, tmv.tm_hour, tmv.tm_min,
             (double)(rec->u32WaterLevelCm / 100.0f),
             (double)rec->fFlow, (double)rec->fVelocity);

    if (SichuanAmsIsReady())
    {
        SichuanAmsSendBodyExternal(body);
        ctx->sent++;
    }

    return (ctx->sent < SC_HIST_MAX_REPLY);
}

void SichuanAmsReportHistory(const char *tb, const char *te)
{
    time_t start, end;
    SC_HIST_SEND_CTX ctx;
    int hits;

    if (!SichuanParseHistTime(tb, &start) || !SichuanParseHistTime(te, &end))
    {
        LOG(LOG_WARNING, "[四川] 历史查询时间非法: TB=%s TE=%s",
            tb ? tb : "-", te ? te : "-");
        return;
    }
    if (end < start) { time_t tmp = start; start = end; end = tmp; }

    ctx.sent = 0;
    hits = SichuanHistory_Query(start, end, SichuanHistSendCb, &ctx);
    LOG(LOG_INFO, "[四川] 历史补发: %s ~ %s 命中 %d 条, 已发 %d 条",
        tb, te, hits, ctx.sent);
}
