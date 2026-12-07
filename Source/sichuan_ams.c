/**
 * @file sichuan_ams.c
 * @brief 四川省水文测流设备操控规约（AMS 0.6 版）+ DB51/T 2997-2023 通信指南
 *        —— 纯协议解析（组帧/链路/业务落地见 sichuan_ams_link.c）
 *
 * 帧格式：ST <站号> <命令> [参数…] CN 102 <校验2字符>NN
 *   - 校验码按 DB51/T 2997-2023 7.1.3：帧前字节纵向累加 -> 取反+1 -> 拆半字节 +0x6161('a'..'p')
 *   - 站号 10 位数字,转成 5 字节 BCD 后与 g_RTUID 严格比较
 */

#include "sichuan_ams.h"
#include "Common.h"
#include "log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>

/* ============================================================
 *  一、通用工具
 * ============================================================ */
typedef struct
{
    uint16_t off;
    uint16_t len;
} SICHUAN_TOK;

static bool SichuanIsSep(char c)
{
    return (c == ' ' || c == '\t' || c == '\r' || c == '\n');
}

static int SichuanSplitTokens(char *buf, uint32_t len, SICHUAN_TOK *tok, int max_tok)
{
    int n = 0;
    uint32_t i = 0;

    while (i < len)
    {
        while (i < len && SichuanIsSep(buf[i])) { buf[i] = '\0'; i++; }
        if (i >= len) break;
        if (n >= max_tok) break;

        tok[n].off = (uint16_t)i;
        {
            uint32_t s = i;
            while (i < len && !SichuanIsSep(buf[i])) i++;
            tok[n].len = (uint16_t)(i - s);
        }
        n++;
    }
    return n;
}

static const char *SichuanTokStr(char *buf, const SICHUAN_TOK *t)
{
    return buf + t->off;
}

static bool SichuanTokIs(char *buf, const SICHUAN_TOK *t, const char *s)
{
    return (strcmp(SichuanTokStr(buf, t), s) == 0);
}

static bool SichuanStrToFloat(const char *s, float *out)
{
    char *end = NULL;
    float v;
    if (s == NULL || s[0] == '\0') return false;
    if (s[0] == '?' || s[0] == 'N') return false;
    v = strtof(s, &end);
    if (end == s || end == NULL || *end != '\0') return false;
    if (out != NULL) *out = v;
    return true;
}

static bool SichuanStrToInt(const char *s, long *out)
{
    char *end = NULL;
    long v;
    if (s == NULL || s[0] == '\0') return false;
    if (s[0] == '?' || s[0] == 'N') return false;
    v = strtol(s, &end, 10);
    if (end == s || end == NULL || *end != '\0') return false;
    if (out != NULL) *out = v;
    return true;
}

const char *SichuanAmsCmdName(SICHUAN_AMS_CMD cmd)
{
    switch (cmd)
    {
        case SICHUAN_AMS_CMD_IDE:           return "IDE(连接站号申报)";
        case SICHUAN_AMS_CMD_TT:            return "TT(校时)";
        case SICHUAN_AMS_CMD_Q_TASK:        return "Q(建立测流任务)";
        case SICHUAN_AMS_CMD_SEL:           return "SEL(测深垂线)";
        case SICHUAN_AMS_CMD_SEP:           return "SEP(测速垂线)";
        case SICHUAN_AMS_CMD_SEC:           return "SEC(断面)";
        case SICHUAN_AMS_CMD_NWL:           return "NWL(最新水位)";
        case SICHUAN_AMS_CMD_RNFB:          return "RNFB(铅鱼出回)";
        case SICHUAN_AMS_CMD_RNUD:          return "RNUD(铅鱼升降)";
        case SICHUAN_AMS_CMD_RNE:           return "RNE(停车)";
        case SICHUAN_AMS_CMD_RNP:           return "RNP(行进报告)";
        case SICHUAN_AMS_CMD_V:             return "V(测速)";
        case SICHUAN_AMS_CMD_GO:            return "GO(自动运行)";
        case SICHUAN_AMS_CMD_HISTORY_REQ:   return "TB/TE(下载历史数据)";
        case SICHUAN_AMS_CMD_FLOW:          return "ID..VTD(上传流量)";
        case SICHUAN_AMS_CMD_HISTORY_DATA:  return "ID..V(历史数据)";
        case SICHUAN_AMS_CMD_CN_ACK:        return "CN(纯应答)";
        case SICHUAN_AMS_CMD_SM:            return "SM(测流要素:1转子/2雷达/3一起,扩充)";
        case SICHUAN_AMS_CMD_MP:            return "MP(运行到拉偏位置,扩充)";
        case SICHUAN_AMS_CMD_PA:            return "PA(暂停,扩充)";
        default:                            return "UNKNOWN";
    }
}

const char *SichuanAmsDirName(SICHUAN_AMS_DIR dir)
{
    switch (dir)
    {
        case SICHUAN_AMS_DIR_DOWN: return "下行";
        case SICHUAN_AMS_DIR_UP:   return "上行";
        default:                   return "未知";
    }
}

/* ============================================================
 *  二、校验码 / 站号
 * ============================================================ */

/* DB51/T 2997-2023 7.1.3 校验码：对 buf 全部字节累加 -> 取反+1 -> 拆两个半字节 + 0x6161 */
void SichuanAmsCalcCheck(const char *buf, uint32_t len, char out[2])
{
    uint32_t sum = 0;
    uint8_t  ck;

    for (uint32_t i = 0; i < len; i++) sum += (uint8_t)buf[i];
    ck = (uint8_t)((~(uint8_t)(sum & 0xFF)) + 1);

    out[0] = (char)('a' + ((ck >> 4) & 0x0F));
    out[1] = (char)('a' + (ck & 0x0F));
}

/**
 * @brief 站号 -> 5 字节 BCD（与 g_RTUID 同格式）
 *
 * g_RTUID 由 str_to_bcd() 右对齐填充：
 *   StationID=20250811 -> g_RTUID = 00 20 25 08 11 -> 10 位串 "0020250811"
 * 所以这里允许 2/4/6/8/10 位数字，统一在**最高位补 0** 到 10 位后再比较。
 */
static bool SichuanStationToBcd(const char *s, uint8_t bcd[5])
{
    size_t len, i;
    char buf[11];

    if (s == NULL) return false;

    len = strlen(s);
    if (len == 0 || len > 10 || (len % 2) != 0) return false;

    for (i = 0; i < len; i++)
    {
        if (!isdigit((unsigned char)s[i])) return false;
    }

    memset(buf, '0', 10);
    memcpy(buf + (10 - len), s, len);

    memset(bcd, 0, 5);
    for (i = 0; i < 10; i++)
    {
        bcd[i / 2] = (uint8_t)((bcd[i / 2] << 4) | (uint8_t)(buf[i] - '0'));
    }
    return true;
}

/* 本地站号：
   优先使用配置项 SICHUAN_STATION（可含字母，如 606HF021，最多 10 个字符）；
   未配置时退回旧行为：由 g_RTUID 生成 10 位数字串。 */
void SichuanAmsLocalStation(char out[11])
{
    int k = 0;
    const char *cfg = g_stTyls_config.aSichuanStation;

    if (cfg[0] != '\0')
    {
        while (cfg[k] != '\0' && k < 10)
        {
            out[k] = cfg[k];
            k++;
        }
        out[k] = '\0';
        return;
    }

    for (int i = 0; i < 5; i++)
    {
        out[k++] = (char)('0' + ((g_RTUID[i] >> 4) & 0x0F));
        out[k++] = (char)('0' + (g_RTUID[i] & 0x0F));
    }
    out[k] = '\0';
}

/* 站号字符串（10 位）,供组帧使用 */
const char *SichuanAmsLocalStationStr(void)
{
    static char s_station[11];
    SichuanAmsLocalStation(s_station);
    return s_station;
}

/* 站号校验：配置了 SICHUAN_STATION 就直接按字符串比较（区分大小写不敏感）；
   未配置时退回旧行为：帧内站号 -> BCD -> 与 g_RTUID 比较。 */
static bool SichuanStationMatch(const char *station)
{
    uint8_t bcd[5];

    if (g_stTyls_config.aSichuanStation[0] != '\0')
    {
        if (strcasecmp(station, g_stTyls_config.aSichuanStation) != 0)
        {
            LOG(LOG_WARNING, "[四川] 站号不匹配: 报文=%s 本地=%s",
                station, g_stTyls_config.aSichuanStation);
            return false;
        }
        return true;
    }

    if (!SichuanStationToBcd(station, bcd))
    {
        LOG(LOG_WARNING, "[四川] 站号格式非法(应为不超过10位的偶数位数字): %s", station);
        return false;
    }
    if (memcmp(bcd, g_RTUID, sizeof(bcd)) != 0)
    {
        LOG(LOG_WARNING, "[四川] 站号不匹配: 报文=%s 本地=%02X%02X%02X%02X%02X",
            station, g_RTUID[0], g_RTUID[1], g_RTUID[2], g_RTUID[3], g_RTUID[4]);
        return false;
    }
    return true;
}

/* ============================================================
 *  三、各命令载荷解析
 * ============================================================ */
static int SichuanParseSel(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    float v;

    out->cmd = SICHUAN_AMS_CMD_SEL;
    out->dir = SICHUAN_AMS_DIR_DOWN;

    for (int i = from; i < end; i++)
    {
        if (SichuanTokIs(buf, &tok[i], "?"))
        {
            out->is_query = true;
            out->body.sel.is_query = true;
            continue;
        }
        if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &v)) return ERROR;
        if (out->body.sel.count < SICHUAN_AMS_MAX_DEPTH_LINE)
        {
            out->body.sel.dist[out->body.sel.count++] = v;
        }
    }
    return SUCCESS;
}

static int SichuanParseSep(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_SEP;
    out->dir = SICHUAN_AMS_DIR_DOWN;

    while (i < end)
    {
        float start_dist;
        long  point_num;

        if (SichuanTokIs(buf, &tok[i], "?"))
        {
            out->is_query = true;
            out->body.sep.is_query = true;
            i++;
            continue;
        }
        if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &start_dist)) return ERROR;
        i++;
        if (i >= end || !SichuanStrToInt(SichuanTokStr(buf, &tok[i]), &point_num)) return ERROR;
        i++;

        if (point_num < 0) point_num = 0;
        if (point_num > SICHUAN_AMS_MAX_SEP_POINT) point_num = SICHUAN_AMS_MAX_SEP_POINT;

        if (out->body.sep.line_count < SICHUAN_AMS_MAX_SEP_LINE)
        {
            SICHUAN_AMS_SEP_LINE *line = &out->body.sep.lines[out->body.sep.line_count];
            line->start_dist = start_dist;
            line->point_num = (uint8_t)point_num;
            for (long k = 0; k < point_num; k++)
            {
                float rel;
                if (i >= end || !SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &rel)) return ERROR;
                line->rel_deep[k] = rel;
                i++;
            }
            out->body.sep.line_count++;
        }
        else
        {
            i += (int)point_num;
        }
    }
    return SUCCESS;
}

static int SichuanParseSec(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    float v;
    uint32_t num = 0;

    out->cmd = SICHUAN_AMS_CMD_SEC;
    out->dir = SICHUAN_AMS_DIR_DOWN;

    for (int i = from; i < end; i++)
    {
        if (SichuanTokIs(buf, &tok[i], "?"))
        {
            out->is_query = true;
            out->body.sec.is_query = true;
            continue;
        }
        if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &v)) return ERROR;

        if ((num % 2) == 0)
        {
            if ((num / 2) < SICHUAN_AMS_MAX_SEC_POINT) out->body.sec.dist[num / 2] = v;
        }
        else
        {
            if ((num / 2) < SICHUAN_AMS_MAX_SEC_POINT) out->body.sec.height[num / 2] = v;
        }
        if (num / 2 < SICHUAN_AMS_MAX_SEC_POINT) out->body.sec.point_count = (uint16_t)(num / 2 + 1);
        num++;
    }
    return SUCCESS;
}

static int SichuanParseQTask(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_Q_TASK;
    out->dir = SICHUAN_AMS_DIR_DOWN;

    while (i < end)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);

        if (strcmp(t, "?") == 0) 
        { 
            out->is_query = true; 
            i++; 
        }
        else if (strcmp(t, "Z") == 0 && (i + 1) < end)
        {
            if (SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.qtask.water_level)) 
                i += 2;
            else 
                i++;
        }
        else if (strcmp(t, "ADD") == 0)
        {
            out->body.qtask.has_add = true;
            i++;
            if (i < end)
            {
                const char *w = SichuanTokStr(buf, &tok[i]);
                if (isalpha((unsigned char)w[0])) 
                { 
                    out->body.qtask.weather = (char)toupper((unsigned char)w[0]); 
                    i++; 
                }
            }
            if (i < end && SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &out->body.qtask.wind_power)) i++;
            if (i < end && SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &out->body.qtask.wind_dir)) i++;
        }
        else if (strcmp(t, "SE") == 0 && (i + 1) < end)
        {
            snprintf(out->body.qtask.section, sizeof(out->body.qtask.section), "%s",
                     SichuanTokStr(buf, &tok[i + 1]));
            i += 2;
        }
        else i++;
    }
    return SUCCESS;
}

static int SichuanParseTT(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    out->cmd = SICHUAN_AMS_CMD_TT;
    out->dir = SICHUAN_AMS_DIR_UNKNOWN;

    for (int i = from; i < end; i++)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);
        if (strcmp(t, "?") == 0)
        {
            out->is_query = true;
            out->body.tt.is_query = true;
        }
        else
        {
            snprintf(out->body.tt.time, sizeof(out->body.tt.time), "%s", t);
        }
    }
    return SUCCESS;
}

static int SichuanParseV(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_V;

    for (int k = from; k < end; k++)
    {
        if (SichuanTokIs(buf, &tok[k], "?")) { out->is_query = true; out->body.v.is_query = true; break; }
    }
    out->dir = out->is_query ? SICHUAN_AMS_DIR_DOWN : SICHUAN_AMS_DIR_UP;

    while (i < end)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);

        if (strcmp(t, "?") == 0) i++;
        else if (strcmp(t, "TML") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.v.tml);
            i += 2;
        }
        else if (strcmp(t, "DI") == 0 && (i + 1) < end)
        {
            out->body.v.has_di = SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.v.di);
            i += 2;
        }
        else if (strcmp(t, "P") == 0 && (i + 1) < end)
        {
            out->body.v.has_p = SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.v.p);
            i += 2;
        }
        else
        {
            float num;
            if (SichuanStrToFloat(t, &num) && !out->is_query && out->body.v.velocity == 0.0f)
            {
                out->body.v.velocity = num;
            }
            i++;
        }
    }
    return SUCCESS;
}

static int SichuanParseRnp(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    out->cmd = SICHUAN_AMS_CMD_RNP;

    for (int k = from; k < end; k++)
    {
        if (SichuanTokIs(buf, &tok[k], "?")) { out->is_query = true; out->body.rnp.is_query = true; break; }
    }
    out->dir = out->is_query ? SICHUAN_AMS_DIR_DOWN : SICHUAN_AMS_DIR_UP;

    if (out->is_query) return SUCCESS;

    if (from < end)
    {
        snprintf(out->body.rnp.time, sizeof(out->body.rnp.time), "%s", SichuanTokStr(buf, &tok[from]));
    }

    {
        float nums[4] = {0};
        int   n = 0;
        int   i = from + 1;

        while (i < end && n < 4)
        {
            if (SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &nums[n])) n++;
            i++;
        }
        out->body.rnp.start_dist = nums[0];
        out->body.rnp.in_water_depth = nums[1];
        out->body.rnp.car_state = (n >= 3) ? (int8_t)nums[2] : -1;
        out->body.rnp.measure_state = (n >= 4) ? (int8_t)nums[3] : -1;
    }
    return SUCCESS;
}

static int SichuanParseHistoryReq(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_HISTORY_REQ;
    out->dir = SICHUAN_AMS_DIR_DOWN;

    while (i < end)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);

        if (strcmp(t, "?") == 0) { out->is_query = true; out->body.history_req.is_query = true; i++; }
        else if (strcmp(t, "TB") == 0 && (i + 1) < end)
        {
            snprintf(out->body.history_req.start_time, sizeof(out->body.history_req.start_time), "%s",
                     SichuanTokStr(buf, &tok[i + 1]));
            i += 2;
        }
        else if (strcmp(t, "TE") == 0 && (i + 1) < end)
        {
            snprintf(out->body.history_req.end_time, sizeof(out->body.history_req.end_time), "%s",
                     SichuanTokStr(buf, &tok[i + 1]));
            i += 2;
        }
        else i++;
    }
    return SUCCESS;
}

static bool SichuanIsFlowTag(const char *t)
{
    static const char *tags[] = { "ID", "TT", "Z01", "Q", "WA", "WW", "MWD", "AWD", "AFR", "MFR", "VTD", NULL };
    for (int i = 0; tags[i] != NULL; i++)
    {
        if (strcmp(t, tags[i]) == 0) return true;
    }
    return false;
}

static int SichuanParseFlow(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_FLOW;
    out->dir = SICHUAN_AMS_DIR_UP;

    while (i < end)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);

        if (strcmp(t, "ID") == 0 && (i + 1) < end)
        {
            snprintf(out->body.flow.id, sizeof(out->body.flow.id), "%s", SichuanTokStr(buf, &tok[i + 1]));
            i += 2;
        }
        else if (strcmp(t, "TT") == 0 && (i + 1) < end)
        {
            snprintf(out->body.flow.time, sizeof(out->body.flow.time), "%s", SichuanTokStr(buf, &tok[i + 1]));
            i += 2;
        }
        else if (strcmp(t, "Z01") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.water_level); i += 2;
        }
        else if (strcmp(t, "Q") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.flow); i += 2;
        }
        else if (strcmp(t, "WA") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.water_area); i += 2;
        }
        else if (strcmp(t, "WW") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.water_width); i += 2;
        }
        else if (strcmp(t, "MWD") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.max_depth); i += 2;
        }
        else if (strcmp(t, "AWD") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.avg_depth); i += 2;
        }
        else if (strcmp(t, "AFR") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.avg_velocity); i += 2;
        }
        else if (strcmp(t, "MFR") == 0 && (i + 1) < end)
        {
            SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &out->body.flow.max_velocity); i += 2;
        }
        else if (strcmp(t, "VTD") == 0)
        {
            i++;
            while ((i + 2) < end && !SichuanIsFlowTag(SichuanTokStr(buf, &tok[i])))
            {
                float d, dep, vel;
                if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i]), &d)) break;
                if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &dep)) break;
                if (!SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 2]), &vel)) break;

                if (out->body.flow.point_count < SICHUAN_AMS_MAX_VTD_POINT)
                {
                    SICHUAN_AMS_VTD_POINT *pt = &out->body.flow.points[out->body.flow.point_count];
                    pt->start_dist = d;
                    pt->depth = dep;
                    pt->velocity = vel;
                    out->body.flow.point_count++;
                }
                i += 3;
            }
        }
        else i++;
    }
    return SUCCESS;
}

static int SichuanParseHistoryData(char *buf, SICHUAN_TOK *tok, int from, int end, SICHUAN_AMS_FRAME *out)
{
    int i = from;

    out->cmd = SICHUAN_AMS_CMD_HISTORY_DATA;
    out->dir = SICHUAN_AMS_DIR_UP;

    while (i < end)
    {
        const char *t = SichuanTokStr(buf, &tok[i]);

        if (strcmp(t, "ID") == 0 && (i + 1) < end)
        {
            if (out->body.history.count < SICHUAN_AMS_MAX_HISTORY) out->body.history.count++;
            {
                uint16_t idx = (out->body.history.count > 0) ? (uint16_t)(out->body.history.count - 1) : 0;
                snprintf(out->body.history.items[idx].id, sizeof(out->body.history.items[idx].id),
                         "%s", SichuanTokStr(buf, &tok[i + 1]));
            }
            i += 2;
            continue;
        }
        else
        {
            uint16_t idx = (out->body.history.count > 0) ? (uint16_t)(out->body.history.count - 1) : 0;
            SICHUAN_AMS_HISTORY_ITEM *it = &out->body.history.items[idx];

            if (strcmp(t, "TT") == 0 && (i + 1) < end)
            {
                snprintf(it->time, sizeof(it->time), "%s", SichuanTokStr(buf, &tok[i + 1])); i += 2;
            }
            else if (strcmp(t, "Z01") == 0 && (i + 1) < end)
            {
                SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &it->water_level); i += 2;
            }
            else if (strcmp(t, "Q") == 0 && (i + 1) < end)
            {
                SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &it->flow); i += 2;
            }
            else if (strcmp(t, "V") == 0 && (i + 1) < end)
            {
                SichuanStrToFloat(SichuanTokStr(buf, &tok[i + 1]), &it->avg_velocity); i += 2;
            }
            else i++;
        }
    }
    return SUCCESS;
}

/* ============================================================
 *  四、整帧解析（含校验码/站号严格校验）
 * ============================================================ */
int SichuanAmsParseFrame(const char *frame, uint32_t len, SICHUAN_AMS_FRAME *out)
{
    char buf[SICHUAN_AMS_FRAME_MAX + 1];
    SICHUAN_TOK tok[SICHUAN_AMS_TOKEN_MAX];
    int  ntok, cn, payload_end;
    uint32_t cpy;
    const char *key;
    char ck[2];

    if (frame == NULL || out == NULL || len < 8) return ERROR;

    memset(out, 0, sizeof(*out));
    out->raw_len = len;
    cpy = (len < (uint32_t)sizeof(out->raw) - 1) ? len : (uint32_t)sizeof(out->raw) - 1;
    memcpy(out->raw, frame, cpy);
    out->raw[cpy] = '\0';

    if (len > SICHUAN_AMS_FRAME_MAX) return ERROR;
    memcpy(buf, frame, len);
    buf[len] = '\0';

    /* 校验码：帧尾固定为 "NN",其前 2 字节为校验码 */
    if (!(buf[len - 1] == 'N' && buf[len - 2] == 'N')) return ERROR;

    /* 规范：校验码前（含最后一个分隔空格）所有字节累加。
       兼容少部分实现不含该空格的写法,两种都算通过。 */
    SichuanAmsCalcCheck(buf, len - 4, ck);
    if (ck[0] == buf[len - 4] && ck[1] == buf[len - 3])
    {
        out->check_ok = true;
        out->check_strict = true;
    }
    else if (len >= 5 && buf[len - 5] == ' ')
    {
        SichuanAmsCalcCheck(buf, len - 5, ck);
        if (ck[0] == buf[len - 4] && ck[1] == buf[len - 3])
        {
            out->check_ok = true;
            out->check_strict = false;
        }
    }

    snprintf(out->check, sizeof(out->check), "%c%c", buf[len - 4], buf[len - 3]);

    if (!out->check_ok)
    {
        char expect[2];
        SichuanAmsCalcCheck(buf, len - 4, expect);
        LOG(LOG_WARNING, "[四川] 校验码错误: 报文=%c%c 计算=%c%c (原始帧: %s)",
            buf[len - 4], buf[len - 3], expect[0], expect[1], out->raw);
        return ERROR;
    }

    ntok = SichuanSplitTokens(buf, len - 4, tok, SICHUAN_AMS_TOKEN_MAX);  /* 去掉校验码和NN */
    if (ntok < 2) return ERROR;
    if (!SichuanTokIs(buf, &tok[0], SICHUAN_AMS_START)) return ERROR;

    snprintf(out->station, sizeof(out->station), "%s", SichuanTokStr(buf, &tok[1]));

    /* 站号严格校验 */
    if (!SichuanStationMatch(out->station))
    {
        out->station_ok = false;
        return ERROR;
    }
    out->station_ok = true;

    /* 找 CN 结束标记 */
    cn = -1;
    for (int i = 2; i < ntok; i++)
    {
        if (SichuanTokIs(buf, &tok[i], SICHUAN_AMS_END_KEY)) { cn = i; break; }
    }
    payload_end = (cn >= 0) ? cn : ntok;
    if (cn >= 0 && (cn + 1) < ntok)
    {
        snprintf(out->port, sizeof(out->port), "%s", SichuanTokStr(buf, &tok[cn + 1]));
    }
    out->tail_ok = (cn >= 0);

    if (!out->tail_ok) return ERROR;

    if (payload_end <= 2)
    {
        out->cmd = SICHUAN_AMS_CMD_CN_ACK;
        out->dir = SICHUAN_AMS_DIR_UP;
        return SUCCESS;
    }

    key = SichuanTokStr(buf, &tok[2]);
    snprintf(out->cmd_key, sizeof(out->cmd_key), "%s", key);

    for (int i = 3; i < payload_end; i++)
    {
        if (SichuanTokIs(buf, &tok[i], "?")) 
        { 
            out->is_query = true; 
            break; 
        }
    }

    if (strcmp(key, "IDE") == 0)
    {
        out->cmd = SICHUAN_AMS_CMD_IDE;
        out->dir = SICHUAN_AMS_DIR_UNKNOWN;
        return SUCCESS;
    }
    if (strcmp(key, "TT") == 0)  return SichuanParseTT(buf, tok, 3, payload_end, out);
    if (strcmp(key, "Q") == 0)   return SichuanParseQTask(buf, tok, 3, payload_end, out);
    if (strcmp(key, "SEL") == 0) return SichuanParseSel(buf, tok, 3, payload_end, out);
    if (strcmp(key, "SEP") == 0) return SichuanParseSep(buf, tok, 3, payload_end, out);
    if (strcmp(key, "SEC") == 0) return SichuanParseSec(buf, tok, 3, payload_end, out);
    if (strcmp(key, "NWL") == 0)
    {
        out->cmd = SICHUAN_AMS_CMD_NWL;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (3 < payload_end) SichuanStrToFloat(SichuanTokStr(buf, &tok[3]), &out->body.nwl.water_level);
        return SUCCESS;
    }
    if (strcmp(key, "RNFB") == 0)
    {
        out->cmd = SICHUAN_AMS_CMD_RNFB;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (3 < payload_end) SichuanStrToFloat(SichuanTokStr(buf, &tok[3]), &out->body.rnfb.start_dist);
        return SUCCESS;
    }
    if (strcmp(key, "RNUD") == 0)
    {
        out->cmd = SICHUAN_AMS_CMD_RNUD;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (3 < payload_end) SichuanStrToFloat(SichuanTokStr(buf, &tok[3]), &out->body.rnud.in_water_depth);
        return SUCCESS;
    }
    if (strcmp(key, "RNE") == 0)
    {
        long v = 0;
        out->cmd = SICHUAN_AMS_CMD_RNE;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (3 < payload_end && SichuanStrToInt(SichuanTokStr(buf, &tok[3]), &v)) out->body.rne.stop = (uint8_t)v;
        return SUCCESS;
    }
    if (strcmp(key, "RNP") == 0) return SichuanParseRnp(buf, tok, 3, payload_end, out);
    if (strcmp(key, "V") == 0)   return SichuanParseV(buf, tok, 3, payload_end, out);
    if (strcmp(key, "SM") == 0)
    {
        long v = 0;
        out->cmd = SICHUAN_AMS_CMD_SM;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (out->is_query)
        {
            out->body.sm.is_query = true;
        }
        else if (3 < payload_end && SichuanStrToInt(SichuanTokStr(buf, &tok[3]), &v))
        {
            if (v < 1) v = 1;
            if (v > 3) v = 3;
            out->body.sm.mode = (uint8_t)v;
        }
        else
        {
            out->body.sm.mode = 0;      /* 参数非法，业务层按默认处理 */
        }
        return SUCCESS;
    }
    if (strcmp(key, "PA") == 0)          /* 【扩充】暂停测流(继续用 GO 0) */
    {
        out->cmd = SICHUAN_AMS_CMD_PA;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        return SUCCESS;
    }
    if (strcmp(key, "MP") == 0)          /* 【扩充】运行到拉偏位置 */
    {
        long car = 0, fish = 0;
        out->cmd = SICHUAN_AMS_CMD_MP;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (out->is_query)
        {
            out->body.mp.is_query = true;
            return SUCCESS;
        }
        /* MP <车cm> <鱼cm>，两个参数都可选；缺省用配置里的拉偏位置 */
        if (3 < payload_end) SichuanStrToInt(SichuanTokStr(buf, &tok[3]), &car);
        if (4 < payload_end) SichuanStrToInt(SichuanTokStr(buf, &tok[4]), &fish);
        out->body.mp.car_cm  = (int32_t)car;
        out->body.mp.fish_cm = (int32_t)fish;
        return SUCCESS;
    }
    if (strcmp(key, "GO") == 0)
    {
        long v = 0;
        out->cmd = SICHUAN_AMS_CMD_GO;
        out->dir = SICHUAN_AMS_DIR_DOWN;
        if (3 < payload_end && SichuanStrToInt(SichuanTokStr(buf, &tok[3]), &v)) out->body.go.start = (uint8_t)v;
        return SUCCESS;
    }
    if (strcmp(key, "TB") == 0 || strcmp(key, "TE") == 0) return SichuanParseHistoryReq(buf, tok, 2, payload_end, out);
    if (strcmp(key, "ID") == 0)
    {
        for (int i = 3; i < payload_end; i++)
        {
            if (SichuanTokIs(buf, &tok[i], "VTD")) return SichuanParseFlow(buf, tok, 2, payload_end, out);
        }
        return SichuanParseHistoryData(buf, tok, 2, payload_end, out);
    }

    out->cmd = SICHUAN_AMS_CMD_UNKNOWN;
    out->dir = SICHUAN_AMS_DIR_UNKNOWN;
    return SUCCESS;
}

/* ============================================================
 *  五、从 FIFO 提取完整帧
 * ============================================================ */
static char s_scan_buf[SICHUAN_AMS_FRAME_MAX + 1];

int SichuanAmsExtractFromFifo(KFIFO_ID fifo, char *out, uint32_t out_size, uint32_t *out_len)
{
    uint32_t flen, cap;
    int start = -1, end = -1;

    if (fifo == NULL || out == NULL || out_len == NULL || out_size < 16) return ERROR;

    flen = kfifo_len(fifo);
    if (flen < 8) return ERROR;

    cap = (flen < (uint32_t)(sizeof(s_scan_buf) - 1)) ? flen : (uint32_t)(sizeof(s_scan_buf) - 1);
    if (kfifo_preview(fifo, (unsigned char *)s_scan_buf, cap) != cap) return ERROR;
    s_scan_buf[cap] = '\0';

    for (uint32_t i = 0; (i + 1) < cap; i++)
    {
        if (s_scan_buf[i] == 'S' && s_scan_buf[i + 1] == 'T' &&
            (i == 0 || SichuanIsSep(s_scan_buf[i - 1])))
        {
            if ((i + 2) >= cap || SichuanIsSep(s_scan_buf[i + 2]))
            {
                start = (int)i;
                break;
            }
        }
    }
    if (start < 0)
    {
        if (cap > 4) kfifo_get(fifo, (unsigned char *)s_scan_buf, cap - 2);
        else kfifo_get(fifo, (unsigned char *)s_scan_buf, 1);
        return ERROR;
    }
    if (start > 0)
    {
        kfifo_get(fifo, (unsigned char *)s_scan_buf, (uint32_t)start);
        flen -= (uint32_t)start;
        cap   -= (uint32_t)start;
        memmove(s_scan_buf, s_scan_buf + start, cap);
        s_scan_buf[cap] = '\0';
    }

    {
        int cn_pos = -1;
        for (uint32_t i = 0; (i + 1) < cap; i++)
        {
            if (s_scan_buf[i] == 'C' && s_scan_buf[i + 1] == 'N' &&
                (i == 0 || SichuanIsSep(s_scan_buf[i - 1])) &&
                ((i + 2) >= cap || SichuanIsSep(s_scan_buf[i + 2])))
            {
                cn_pos = (int)i;
                break;
            }
        }
        if (cn_pos < 0)
        {
            if (cap >= (uint32_t)(sizeof(s_scan_buf) - 1))
            {
                kfifo_get(fifo, (unsigned char *)s_scan_buf, 1);
            }
            return ERROR;
        }

        for (uint32_t i = (uint32_t)cn_pos + 2; (i + 1) < cap; i++)
        {
            if (s_scan_buf[i] == 'N' && s_scan_buf[i + 1] == 'N')
            {
                /* 帧尾 NN 之后应是分隔符/缓冲结尾，或下一帧的帧头 "ST"
                   （平台连续写两帧时中间可能没有分隔符，不能当成一帧） */
                bool tail_ok = ((i + 2) >= cap) ||
                               SichuanIsSep(s_scan_buf[i + 2]) ||
                               (s_scan_buf[i + 2] == 'S' && ((i + 3) >= cap || s_scan_buf[i + 3] == 'T'));
                if (tail_ok)
                {
                    end = (int)(i + 2);
                    break;
                }
            }
        }
    }
    if (end < 0)
    {
        if (cap >= (uint32_t)(sizeof(s_scan_buf) - 1))
        {
            kfifo_get(fifo, (unsigned char *)s_scan_buf, 1);
        }
        return ERROR;
    }

    if ((uint32_t)end >= out_size) return ERROR;

    memcpy(out, s_scan_buf, (uint32_t)end);
    out[end] = '\0';
    *out_len = (uint32_t)end;

    {
        uint32_t consume = (uint32_t)end;
        while (consume < cap && (s_scan_buf[consume] == '\r' || s_scan_buf[consume] == '\n')) consume++;
        kfifo_get(fifo, (unsigned char *)s_scan_buf, consume);
    }
    return SUCCESS;
}

/* ============================================================
 *  六、解析日志
 * ============================================================ */
void SichuanAmsLogFrame(const SICHUAN_AMS_FRAME *f)
{
    if (f == NULL) return;

    LOG(LOG_INFO, "[四川] cmd=%s dir=%s station=%s port=%s check=%s query=%d len=%u",
        SichuanAmsCmdName(f->cmd), SichuanAmsDirName(f->dir), f->station,
        f->port, f->check, f->is_query ? 1 : 0, f->raw_len);
    LOG(LOG_DEBUG, "[四川] 平台下发原始报文: %s", f->raw);

    switch (f->cmd)
    {
        case SICHUAN_AMS_CMD_TT:
            LOG(LOG_DEBUG, "[四川] TT 校时: %s", f->body.tt.is_query ? "查询" : f->body.tt.time);
            break;
        case SICHUAN_AMS_CMD_Q_TASK:
            LOG(LOG_DEBUG, "[四川] Q 建立任务: 水位=%.3f ADD=%d 天气=%c 风力=%.1f 断面=%s",
                f->body.qtask.water_level, f->body.qtask.has_add ? 1 : 0,
                f->body.qtask.weather ? f->body.qtask.weather : '-',
                f->body.qtask.wind_power,
                f->body.qtask.section[0] ? f->body.qtask.section : "-");
            break;
        case SICHUAN_AMS_CMD_SEL:
            LOG(LOG_DEBUG, "[四川] SEL 测深垂线: %s %u 条", f->body.sel.is_query ? "查询" : "设置",
                f->body.sel.count);
            break;
        case SICHUAN_AMS_CMD_SEP:
            LOG(LOG_DEBUG, "[四川] SEP 测速垂线: %s %u 条", f->body.sep.is_query ? "查询" : "设置",
                f->body.sep.line_count);
            break;
        case SICHUAN_AMS_CMD_SEC:
            LOG(LOG_DEBUG, "[四川] SEC 断面: %s %u 点", f->body.sec.is_query ? "查询" : "设置",
                f->body.sec.point_count);
            break;
        case SICHUAN_AMS_CMD_NWL:
            LOG(LOG_DEBUG, "[四川] NWL 最新水位=%.3f m", f->body.nwl.water_level);
            break;
        case SICHUAN_AMS_CMD_RNFB:
            LOG(LOG_DEBUG, "[四川] RNFB 出回目标起点距=%.2f m", f->body.rnfb.start_dist);
            break;
        case SICHUAN_AMS_CMD_RNUD:
            LOG(LOG_DEBUG, "[四川] RNUD 升降目标入水深=%.2f m", f->body.rnud.in_water_depth);
            break;
        case SICHUAN_AMS_CMD_RNE:
            LOG(LOG_DEBUG, "[四川] RNE 停车=%u", f->body.rne.stop);
            break;
        case SICHUAN_AMS_CMD_RNP:
            if (f->body.rnp.is_query)
            {
                LOG(LOG_DEBUG, "[四川] RNP 行进报告查询");
            }
            else
            {
                LOG(LOG_DEBUG, "[四川] RNP 行进报告: 时间=%s 起点距=%.1f 入水深=%.1f 行车=%d 测量=%d",
                    f->body.rnp.time, f->body.rnp.start_dist, f->body.rnp.in_water_depth,
                    f->body.rnp.car_state, f->body.rnp.measure_state);
            }
            break;
        case SICHUAN_AMS_CMD_V:
            LOG(LOG_DEBUG, "[四川] V %s 流速=%.3f TML=%.0f DI=%.2f P=%.2f",
                f->body.v.is_query ? "测速指令" : "测速结果",
                f->body.v.velocity, f->body.v.tml, f->body.v.di, f->body.v.p);
            break;
        case SICHUAN_AMS_CMD_GO:
            LOG(LOG_DEBUG, "[四川] GO 自动运行=%u", f->body.go.start);
            break;
        case SICHUAN_AMS_CMD_HISTORY_REQ:
            LOG(LOG_DEBUG, "[四川] TB/TE 历史查询 %s ~ %s",
                f->body.history_req.start_time, f->body.history_req.end_time);
            break;
        case SICHUAN_AMS_CMD_FLOW:
            LOG(LOG_DEBUG, "[四川] 上传流量: %s %s 水位=%.2f 流量=%.2f 测点=%u",
                f->body.flow.id, f->body.flow.time, f->body.flow.water_level,
                f->body.flow.flow, f->body.flow.point_count);
            break;
        case SICHUAN_AMS_CMD_HISTORY_DATA:
            LOG(LOG_DEBUG, "[四川] 历史数据 %u 条", f->body.history.count);
            break;
        case SICHUAN_AMS_CMD_PA:
            LOG(LOG_DEBUG, "[四川] PA 暂停测流");
            break;
        case SICHUAN_AMS_CMD_MP:
            LOG(LOG_DEBUG, "[四川] MP 运行到拉偏位置: %s", f->body.mp.is_query ? "查询" : "执行");
            break;
        case SICHUAN_AMS_CMD_SM:
            LOG(LOG_DEBUG, "[四川] SM 测流要素: %s", f->body.sm.is_query ? "查询" :
                (f->body.sm.mode == 1 ? "只转子" : (f->body.sm.mode == 2 ? "只雷达" : "一起测")));
            break;
        default:
            break;
    }
}
