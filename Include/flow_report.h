/**
 * @file flow_report.h
 * @brief 转子测流流量报表：本地 CSV 生成 + U 盘导出辅助
 *
 * 测流后写 CSV，并按《流量报表.xls》模板生成同名 .xlsx（板端 python3）。
 * 导出列表优先显示 .xlsx。
 */
#ifndef FLOW_REPORT_H
#define FLOW_REPORT_H

#include <stdint.h>
#include <stddef.h>
#include <time.h>
#include "simple_measure.h"

#ifdef __cplusplus
extern "C" {
#endif

#ifndef FLOW_REPORT_DIR
#define FLOW_REPORT_DIR "/work/xunhuan/reports"
#endif

/**
 * 测流结束后写一份转子流量 CSV（GBK，对齐样表栏目）。
 * @param t_start 施测开始时间；0 表示未知（用结束时间）
 * @param t_end   施测结束时间；0 表示用当前时间
 */
int FlowReport_SaveRotatorCsv(const SM_POINT *pts, uint16_t count,
                              uint32_t water_level_cm,
                              float flow_m3s, float area_m2, float width_m,
                              float max_depth_m, float avg_depth_m,
                              float avg_vel_mps, float max_vel_mps,
                              uint16_t serial,
                              time_t t_start, time_t t_end);

/** 报表目录路径（只读静态缓冲） */
const char *FlowReport_Dir(void);

#ifndef FLOW_REPORT_LIST_MAX
#define FLOW_REPORT_LIST_MAX 64
#endif

typedef struct FlowReportItem {
    char name[128];     /* 文件名，如 FlowReport_20261210_152317.csv */
    char display[64];   /* 界面显示：2026-12-10 15:23:17 */
    time_t mtime;
} FlowReportItem;

/**
 * 列出本地报表（按时间新→旧）。
 * @return 条目数；目录不可用返回 <0
 */
int FlowReport_List(FlowReportItem *out, int max_n);

/**
 * 将指定文件名（仅 basename）拷到 U 盘。
 * names==NULL 或 n<=0 时导出全部 *.csv。
 */
int FlowReport_ExportToUsb(char *out_msg, size_t msg_len);
int FlowReport_ExportNamedToUsb(const char *const *names, int n,
                                char *out_msg, size_t msg_len);

#ifdef __cplusplus
}
#endif

#endif /* FLOW_REPORT_H */
