#ifndef WATERLEVELMONITOR_H
#define WATERLEVELMONITOR_H
#include <stdlib.h>
#include <math.h>
#include <stdbool.h>

#define MAX_WINDOW_SIZE 10            // 默认滑动窗口大小
#define DEFAULT_TREND_THRESHOLD 5.0f   // 默认趋势变化阈值
#define DEFAULT_JUMP_THRESHOLD  100.0f   // 默认跳动阈值
#define FIVE_MINUTES_ITEM_COUNT 30      //5分钟数据个数

// 静态全局状态（自动持久化）
typedef struct _Smooth_state{
    float window[8];      // 主环形缓冲区（80秒历史）
    float sec_window[4];  // 二次平滑窗口
    float weights[8];     // 时间衰减权重
    int index;            // 主缓冲区指针
    int sec_index;        // 二次缓冲区指针
    int count;            // 有效数据计数
    float sum;            // 窗口求和
    float last_avg;       // 上次平均值
    float trend;          // 当前趋势（厘米/分钟）
    float smoothed;       // 二次平滑值
    float stability;      // 环境稳定性指标
}Smooth_state ;



//双指数平滑算法


// 双指数平滑状态结构体
typedef struct {
    float s;  // 水平分量
    float b;  // 趋势分量
} HoltState;

// 循环缓冲区结构体
typedef struct {
    float data[FIVE_MINUTES_ITEM_COUNT];  // 30个数据点的窗口
    int index;       // 当前写入位置
} CircularBuffer;

extern const float g_alpha ;
extern const float g_beta ;


float smooth_orginal_value(float newValue) ;

void init_buffer(CircularBuffer *buffer);

float add_to_buffer(CircularBuffer *buffer, float new_value);

float get_buffer_value(const CircularBuffer *buffer, int pos);

float holt_update(HoltState *state, float new_value, float alpha, float beta, CircularBuffer *buffer, int data_count);





#endif