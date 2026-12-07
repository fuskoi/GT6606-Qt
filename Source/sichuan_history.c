/**
 * @file sichuan_history.c
 * @brief 四川规约历史测量数据：定长记录 + 5MB 环形文件
 *
 * 文件布局：
 *   [SC_HIST_HDR][record 0][record 1]...[record cap-1]
 *   cap = (5MB - sizeof(header)) / sizeof(SC_HIST_REC)
 * 追加写指针 head 循环前进；count 为有效记录数（<=cap），读取时按时间先后遍历。
 */

#include "sichuan_history.h"
#include "Common.h"
#include "log.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <errno.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/types.h>

typedef struct
{
    uint32_t u32Magic;
    uint32_t u32Version;
    uint32_t u32RecSize;
    uint32_t u32Cap;        /* 记录容量 */
    uint32_t u32Head;       /* 下一条写入位置 */
    uint32_t u32Count;      /* 有效记录数 */
    uint32_t u32Reserved[2];
} SC_HIST_HDR;

static pthread_mutex_t s_hist_mutex = PTHREAD_MUTEX_INITIALIZER;
static FILE    *s_fp = NULL;
static SC_HIST_HDR s_hdr;
static char     s_path[256];
static bool     s_inited = false;

static void hist_build_path(void)
{
    char dir[200];

    memset(dir, 0, sizeof(dir));
    GetAppDir(dir);
    snprintf(s_path, sizeof(s_path), "%s%s", dir, SC_HIST_FILE_NAME);
}

/* 写入头部 */
static int hist_write_header(void)
{
    if (s_fp == NULL) return ERROR;
    if (fseek(s_fp, 0, SEEK_SET) != 0) return ERROR;
    if (fwrite(&s_hdr, sizeof(s_hdr), 1, s_fp) != 1) return ERROR;
    fflush(s_fp);
    return SUCCESS;
}

int SichuanHistory_Init(void)
{
    long file_size;

    pthread_mutex_lock(&s_hist_mutex);

    if (s_inited)
    {
        pthread_mutex_unlock(&s_hist_mutex);
        return SUCCESS;
    }

    hist_build_path();
    memset(&s_hdr, 0, sizeof(s_hdr));

    s_fp = fopen(s_path, "rb+");
    if (s_fp == NULL)
    {
        s_fp = fopen(s_path, "wb+");
    }

    if (s_fp == NULL)
    {
        LOG(LOG_ERROR, "[四川历史] 打开文件失败: %s", s_path);
        pthread_mutex_unlock(&s_hist_mutex);
        return ERROR;
    }

    s_hdr.u32Magic = SC_HIST_MAGIC;
    s_hdr.u32Version = 1;
    s_hdr.u32RecSize = (uint32_t)sizeof(SC_HIST_REC);
    s_hdr.u32Cap = (uint32_t)((SC_HIST_MAX_BYTES - sizeof(SC_HIST_HDR)) / sizeof(SC_HIST_REC));

    /* 已有文件：校验头部 */
    fseek(s_fp, 0, SEEK_END);
    file_size = ftell(s_fp);

    if (file_size >= (long)(sizeof(SC_HIST_HDR) + sizeof(SC_HIST_REC)))
    {
        if (fseek(s_fp, 0, SEEK_SET) == 0 &&
            fread(&s_hdr, sizeof(s_hdr), 1, s_fp) == 1 &&
            s_hdr.u32Magic == SC_HIST_MAGIC &&
            s_hdr.u32RecSize == sizeof(SC_HIST_REC) &&
            s_hdr.u32Cap > 0 &&
            s_hdr.u32Head < s_hdr.u32Cap &&
            s_hdr.u32Count <= s_hdr.u32Cap)
        {
            LOG(LOG_INFO, "[四川历史] 已存在: %u/%u 条", s_hdr.u32Count, s_hdr.u32Cap);
            s_inited = true;
            pthread_mutex_unlock(&s_hist_mutex);
            return SUCCESS;
        }
        LOG(LOG_WARNING, "[四川历史] 头部无效，重新创建");
    }

    /* 新建：重置头部并把文件预分配到容量大小（保证不超过 5MB 且支持环形写） */
    memset(&s_hdr, 0, sizeof(s_hdr));
    s_hdr.u32Magic = SC_HIST_MAGIC;
    s_hdr.u32Version = 1;
    s_hdr.u32RecSize = (uint32_t)sizeof(SC_HIST_REC);
    s_hdr.u32Cap = (uint32_t)((SC_HIST_MAX_BYTES - sizeof(SC_HIST_HDR)) / sizeof(SC_HIST_REC));
    s_hdr.u32Head = 0;
    s_hdr.u32Count = 0;

    if (ftruncate(fileno(s_fp), (off_t)(sizeof(SC_HIST_HDR) + (size_t)s_hdr.u32Cap * sizeof(SC_HIST_REC))) != 0)
    {
        LOG(LOG_WARNING, "[四川历史] 预分配文件失败(errno=%d)", errno);
    }

    hist_write_header();

    s_inited = true;
    LOG(LOG_INFO, "[四川历史] 新建: 容量 %u 条, 上限 %d 字节, 路径 %s",
        s_hdr.u32Cap, SC_HIST_MAX_BYTES, s_path);

    pthread_mutex_unlock(&s_hist_mutex);
    return SUCCESS;
}

/* 追加一条记录（内部加锁版本） */
static int hist_append(const SC_HIST_REC *rec)
{
    long offset;
    uint32_t idx;

    if (s_fp == NULL || rec == NULL) return ERROR;

    idx = s_hdr.u32Head;
    offset = (long)sizeof(SC_HIST_HDR) + (long)idx * (long)sizeof(SC_HIST_REC);

    if (fseek(s_fp, offset, SEEK_SET) != 0) return ERROR;
    if (fwrite(rec, sizeof(SC_HIST_REC), 1, s_fp) != 1) return ERROR;
    fflush(s_fp);

    s_hdr.u32Head = (idx + 1) % s_hdr.u32Cap;
    if (s_hdr.u32Count < s_hdr.u32Cap) s_hdr.u32Count++;

    hist_write_header();
    return SUCCESS;
}

static void hist_fill_common(SC_HIST_REC *rec, uint32_t type, uint32_t serial,
                             uint32_t water_level_cm, time_t t)
{
    memset(rec, 0, sizeof(*rec));
    rec->u32Magic = SC_HIST_MAGIC;
    rec->u32Type = type;
    rec->u32Serial = serial;
    rec->u32Time = (uint32_t)t;
    rec->u32WaterLevelCm = water_level_cm;
}

int SichuanHistory_AddSample(const SM_POINT *pt, uint32_t serial,
                             uint32_t water_level_cm, time_t t)
{
    SC_HIST_REC rec;
    int ret;

    if (pt == NULL) return ERROR;
    if (SichuanHistory_Init() != SUCCESS) return ERROR;

    pthread_mutex_lock(&s_hist_mutex);

    hist_fill_common(&rec, SC_HIST_REC_SAMPLE, serial, water_level_cm, t);
    rec.i32StartCm = pt->start_cm;
    rec.u16Pct = pt->pct;
    rec.u8Sensor = (pt->element == SM_ELEM_NCS) ? 2 : 1;
    rec.fVelocity = pt->speed_mps;
    rec.fPointDepth = (pt->point_depth_m > 0.0f) ? pt->point_depth_m : pt->depth_m;

    ret = hist_append(&rec);

    pthread_mutex_unlock(&s_hist_mutex);
    return ret;
}

int SichuanHistory_AddResult(uint32_t serial, uint32_t water_level_cm,
                             float flow, float avg_velocity, time_t t)
{
    SC_HIST_REC rec;
    int ret;

    if (SichuanHistory_Init() != SUCCESS) return ERROR;

    pthread_mutex_lock(&s_hist_mutex);

    hist_fill_common(&rec, SC_HIST_REC_RESULT, serial, water_level_cm, t);
    rec.fFlow = flow;
    rec.fVelocity = avg_velocity;

    ret = hist_append(&rec);

    pthread_mutex_unlock(&s_hist_mutex);
    return ret;
}

int SichuanHistory_Query(time_t start, time_t end, SC_HIST_CB cb, void *user)
{
    uint32_t i, first, count;
    int hits = 0;

    if (cb == NULL) return ERROR;
    if (SichuanHistory_Init() != SUCCESS) return ERROR;

    pthread_mutex_lock(&s_hist_mutex);

    count = s_hdr.u32Count;
    first = (count == s_hdr.u32Cap) ? s_hdr.u32Head : 0;

    for (i = 0; i < count; i++)
    {
        uint32_t idx = (first + i) % s_hdr.u32Cap;
        long offset = (long)sizeof(SC_HIST_HDR) + (long)idx * (long)sizeof(SC_HIST_REC);
        SC_HIST_REC rec;

        if (fseek(s_fp, offset, SEEK_SET) != 0) break;
        if (fread(&rec, sizeof(rec), 1, s_fp) != 1) break;
        if (rec.u32Magic != SC_HIST_MAGIC) continue;
        if ((time_t)rec.u32Time < start || (time_t)rec.u32Time > end) continue;

        if (!cb(&rec, user)) break;
        hits++;
    }

    pthread_mutex_unlock(&s_hist_mutex);
    return hits;
}

uint32_t SichuanHistory_Count(void)
{
    uint32_t v;
    pthread_mutex_lock(&s_hist_mutex);
    v = s_hdr.u32Count;
    pthread_mutex_unlock(&s_hist_mutex);
    return v;
}

uint32_t SichuanHistory_Capacity(void)
{
    uint32_t v;
    pthread_mutex_lock(&s_hist_mutex);
    v = s_hdr.u32Cap;
    pthread_mutex_unlock(&s_hist_mutex);
    return v;
}
