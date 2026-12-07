#ifndef TRADITIONAL_ROTATOR_H
#define TRADITIONAL_ROTATOR_H

#include "Common.h"
#include "UartProcess.h"
#include <pthread.h>
#include "WebSeriver.h"
typedef enum _TRADITIONAL_ROTATOR_SIGNAL 
{
    T_ROTATOR_SPEED = 0X0B,             // 转子速度信号                  
    T_ROTATOR_BOTTOM = 0X0D,            // 转子触底信号
    T_ROTATOR_SURFACE = 0X0E,           // 转子水面信号
    T_ROTATOR_COMMON_BYTE  = 0X0F,      // 转子公用字节
} TRADITIONAL_ROTATOR_SIGNAL;

typedef struct _TRADITIONAL_ROTATOR_Manager
{
    uint16_t u16Rotator_Speed_Count;        // 转子速度计数
    uint16_t u16Rotator_Bottom_state;       // 转子触底状态
    uint16_t u16Rotator_Surface_state;      // 转子水面状态
} TRADITIONAL_ROTATOR_Manager;

extern TRADITIONAL_ROTATOR_Manager g_stRotatorManager_send;
extern TRADITIONAL_ROTATOR_Manager g_stRotatorManager_Receive;
extern pthread_mutex_t g_stRotatorMutex;   // 保护两个全局结构体的互斥锁

void Traditional_Rotator_Init(void);
void Traditional_Rotator_Reset(void);
int Traditional_Rotator_Proc(KFIFO_ID pData);
int GetTraditional_Rotator_value(void);
int ResetTraditional_Rotator(void);
int ReportTraditional_Rotator_data(void);
int Handle_Traditional_Rotator_data_Receive(Traditional_Rotator_data stRotator_Data, 
                                              TRADITIONAL_ROTATOR_Manager *pstRotator_Manager);
uint16_t GenarateRotatorSpeed(uint16_t u16Rotator_Speed_Count, float fa_value, float fb_value, int n_value, uint16_t u16Meaduration);


// 获取接收到的转子数据（线程安全,返回数据副本）
void GetTraditionalRotatorReceiveData(TRADITIONAL_ROTATOR_Manager *pOut);
// 转子手动测量状态
typedef enum {
    ROTATOR_MEASURE_IDLE = 0,      // 空闲
    ROTATOR_MEASURE_WAIT_START,    // 等待开始值
    ROTATOR_MEASURE_WAIT_STOP      // 等待结束值
} RotatorMeasureState;

// 设置测量状态（由 dacai.c 调用）
void SetRotatorMeasureState(RotatorMeasureState state);

// 获取已保存的开始/结束数据（用于计算）
void GetRotatorMeasureStart(uint16_t *count, struct timeval *tv);
void GetRotatorMeasureEnd(uint16_t *count, struct timeval *tv);

// 清除保存的数据（可选）
void ClearRotatorMeasureData(void);


#endif