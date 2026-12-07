#ifndef SICHUAN_HISTORY_H
#define SICHUAN_HISTORY_H

/**
 * @file sichuan_history.h
 * @brief 四川规约历史测量数据存储（定长记录环形文件，总大小不超过 5MB）
 *
 * 存储内容：
 *   - 每个测点（转子/雷达）一条样本记录：时间、起点距、相对水深、测点水深、流速、传感器、水位、测次
 *   - 每次测流结束一条汇总记录：测次、水位、流量、平均流速
 *
 * 用于 TB/TE 历史数据查询时按时间段补发。
 */

#include <stdint.h>
#include <stdbool.h>
#include <time.h>
#include "simple_measure.h"

#define SC_HIST_FILE_NAME     "/sichuan_history.dat"
#define SC_HIST_MAX_BYTES     (5 * 1024 * 1024)     /* 5MB 上限 */
#define SC_HIST_MAGIC         0x53434831u           /* "SCH1" */

typedef enum
{
    SC_HIST_REC_SAMPLE = 0,     /* 测点样本 */
    SC_HIST_REC_RESULT = 1,     /* 测次汇总 */
} SC_HIST_REC_TYPE;

/* 固定长度记录（40 字节，与文件布局一致，改动需升级版本号） */
typedef struct
{
    uint32_t u32Magic;          /* SC_HIST_MAGIC，用于判断记录有效 */
    uint32_t u32Type;           /* SC_HIST_REC_TYPE */
    uint32_t u32Serial;         /* 测次序号 */
    uint32_t u32Time;           /* 采样/汇总时间(time_t) */
    int32_t  i32StartCm;        /* 起点距(cm)，汇总记录填0 */
    uint16_t u16Pct;            /* 相对水深×100，汇总记录填0 */
    uint8_t  u8Sensor;          /* 1=转子 2=雷达，汇总记录填0 */
    uint8_t  u8Reserved;
    float    fVelocity;         /* 样本:测点流速；汇总:平均流速 */
    uint32_t u32WaterLevelCm;   /* 水位(cm) */
    float    fFlow;             /* 汇总:流量(m3/s)，样本填0 */
    float    fPointDepth;       /* 测点水深(m) */
} SC_HIST_REC;

/** @brief 打开/创建历史文件（超过 5MB 时按环形覆盖） */
int SichuanHistory_Init(void);

/** @brief 追加一条测点样本 */
int SichuanHistory_AddSample(const SM_POINT *pt, uint32_t serial,
                             uint32_t water_level_cm, time_t t);

/** @brief 追加一条测次汇总 */
int SichuanHistory_AddResult(uint32_t serial, uint32_t water_level_cm,
                             float flow, float avg_velocity, time_t t);

/** 查询回调：返回 false 可提前结束遍历 */
typedef bool (*SC_HIST_CB)(const SC_HIST_REC *rec, void *user);

/** @brief 遍历 [start, end] 内的记录（按时间先后） */
int SichuanHistory_Query(time_t start, time_t end, SC_HIST_CB cb, void *user);

/** @brief 当前有效记录数 / 容量 */
uint32_t SichuanHistory_Count(void);
uint32_t SichuanHistory_Capacity(void);

#endif /* SICHUAN_HISTORY_H */
