#ifndef SENSOR_PROC_H
#define SENSOR_PROC_H

#include "sediment.h"
#include "deepth_temp.h"
#include "smoothmonitor.h"
#include "MeasurementDataStore.h"
#pragma pack(push, 1)




typedef struct _SENSOR_RUNNING_FLAG
{
    bool bSedimentRunning;
    bool bDeepthTempRunning;
}SENSOR_RUNNING_FLAG;

extern SENSOR_RUNNING_FLAG g_stSensor_runningflag;

// 走航ADCP状态
typedef  enum {
    VE_ADCP_STATE_IDLE = 0,
    VE_ADCP_STATE_STARTED,
    VE_ADCP_STATE_STOPPED
}VE_ADCP_STATE;
/**
 * @brief 传感器状态机上下文结构体
 * 
 * 该结构体用于维护各个传感器的状态机上下文信息
 */
typedef struct {
    // 转子传感器状态
    enum {
        ROTATOR_STATE_IDLE = 0,
        ROTATOR_STATE_STARTED,
        ROTATOR_STATE_WAITMEASURE,
        ROTATOR_STATE_STOPPED
    } rotator_state;
    
    // 非接触式传感器状态
    enum {
        NCS_STATE_IDLE = 0,
        NCS_STATE_STARTED,
        NCS_STATE_STOPPED
    } ncs_state;
    
    // 泥沙传感器状态
    enum {
        MUDS_STATE_IDLE = 0,
        MUDS_STATE_STARTED,
        MUDS_STATE_STOPPED
    } muds_state;
    
    // 水温传感器状态
    enum {
        TEMP_STATE_IDLE = 0,
        TEMP_STATE_STARTED,
        TEMP_STATE_STOPPED
    } temp_state;
    
    // 单波束ADCP状态
    enum {
        DOPPLER_STATE_IDLE = 0,
        DOPPLER_STATE_STARTED,
        DOPPLER_STATE_WAITMEASURE,
        DOPPLER_STATE_STOPPED
    } doppler_state;
    
    VE_ADCP_STATE ve_adcp_state;

    // 转子传感器的值
    uint32_t rotator_pre_value;
    uint32_t rotator_post_value;

    uint32_t rotator_datacount;
    uint32_t sediment_datacount;
    uint32_t ncs_data_count;
    bool ncs_data_flag;
    uint32_t temperature_datacount;
    uint32_t adcp_data_count;
    
    // 开始/停止信号信息
    Start_stop_signal_inner signal_info;
    uint8_t u8SedimentLoopCount ;
    uint8_t u8SDepthTempLoopCount;
    pthread_mutex_t mutex;
    
} SensorStateMachineContext;

extern  SensorStateMachineContext g_stSensorSMContext;

// 简化的传感器状态机上下文
typedef struct {

    VE_ADCP_STATE ve_adcp_state;
    // 简化的状态：只有工作和空闲两种状态
    bool bRotatorWorking;
    bool bNCSWorking;
    bool bMudsWorking;
    bool bTempWorking;
    bool bDopplerWorking;
    bool bVEADCPWorking;
    uint64_t u64DopplorLastSendTime;
    uint64_t u64NCSLastSendTime;
    
    Start_stop_Sensor_Signal signal_info;
    // 其他必要的上下文信息
    pthread_mutex_t mutex;
    
} SimpleSensorStateMachineContext;

extern  SimpleSensorStateMachineContext g_stSimpleSensorContext;


// 数据类型发送状态结构
typedef struct _DataTypeSendState {
    bool bWaitingAck;                    // 等待ACK标志
    bool bSendAllDataFlag;               // 发送全部数据标志
    bool bContinuousSending;             // 连续发送模式标志
    uint32_t u32LastRetryTime;           // 最后重试时间
    AutoMeasurementNode* pCurrentSendingNode; // 当前发送节点
    AutoMeasurementNode* pNextSendingNode;    // 下一个要发送的节点
    uint32_t u32TotalNodes;              // 总节点数
    uint32_t u32SentNodes;               // 已发送节点数
} DataTypeSendState;
extern DataTypeSendState g_stSendStates[AUTO_MEASUREMENT_TYPE_COUNT];


#pragma pack(pop)




void Sed_wipe_proc(void *arg);


int report_manu_Rotator_value(uint8_t u8Source, uint8_t u8Dest, ReportManuRotatorBody stDataBody);

int  report_manu_NCS_value(uint8_t u8Source, uint8_t u8Dest, ReportManuNoTouchSpeedBody stNCSBody);

int report_manu_sediment_value(uint8_t u8Source, uint8_t u8Dest, ReportManuMudsBody stSedimentBody);

int report_manu_Doppler_value(uint8_t u8Source, uint8_t u8Dest, ReportManuDopplerBody stDopplerBody);

void report_VE_ADCP_value(uint8_t u8Source, uint8_t u8Dest, ReportVE_ADCPSpeedBody stVE_ADCPody);

void init_simple_sensor_context(SimpleSensorStateMachineContext *context);

void handle_simple_rotator_state(Start_stop_Sensor_Signal *signal);

void handle_simple_ncs_state(Start_stop_Sensor_Signal *signal);

void handle_simple_muds_state(Start_stop_Sensor_Signal *signal);

void handle_simple_temp_state(Start_stop_Sensor_Signal *signal);

void handle_simple_doppler_state(Start_stop_Sensor_Signal *signal);

void handle_ve_adcp_state(Start_stop_Sensor_Signal *signal);

void simple_sensor_state_machine_poll(void *arg);

uint32_t Generate_rotator_speed(uint32_t u32signalNun, uint16_t u16duration);

void init_sensor_sm_context(SensorStateMachineContext *context);

void update_sensor_sm_signal(SensorStateMachineContext *context, const Start_stop_signal_inner *signal);

void get_sensor_sm_signal(SensorStateMachineContext *context, Start_stop_signal_inner *signal);


#endif
