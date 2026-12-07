#ifndef _LINGKUAI_ADCP_H_
#define _LINGKUAI_ADCP_H_ 
#include "Common.h"
#include "Sensor_data.h"

#define PARSE_WATER_TRACK  1    // 水跟踪
#define PARSE_BOTTOM_TRACK  2    // 底跟踪

// ADCP配置重试次数
#define ADCP_CONFIG_RETRY_COUNT 10

// ADCP状态机状态定义
typedef enum {
    ADCP_STATE_IDLE,               // 空闲状态
    ADCP_STATE_SEND_CONFIG1,       // 发送第一条配置指令
    ADCP_STATE_WAIT_CONFIG1_REC,   // 等待第一条配置回码
    ADCP_STATE_SEND_CONFIG2,       // 发送第二条配置指令
    ADCP_STATE_WAIT_CONFIG2_REC,   // 等待第二条配置回码
    ADCP_STATE_SEND_START1,        // 发送开始运行第一条指令
    ADCP_STATE_WAIT_START1_SENT,   // 等待第一条开始指令发送完成
    ADCP_STATE_SEND_START2,        // 发送开始运行第二条指令
    ADCP_STATE_WAIT_START_REC,     // 等待开始运行回码
    ADCP_STATE_MEASURING,          // 测量状态（接收数据）
    ADCP_STATE_STOP_SEND_CONFIG1,  // 停止流程-发送第一条配置指令
    ADCP_STATE_STOP_WAIT_CONFIG1_REC, // 停止流程-等待第一条配置回码
    ADCP_STATE_STOP_SEND_CONFIG2,  // 停止流程-发送第二条配置指令
    ADCP_STATE_STOP_WAIT_CONFIG2_REC, // 停止流程-等待第二条配置回码
    ADCP_STATE_STOP_END,
    ADCP_STATE_ERROR               // 错误状态
} ADCP_State;

// 新增：分层流速数据结构
typedef struct {
    float depth;           // 层深度 (米)
    float east_velocity;   // 东向流速 (m/s)
    float north_velocity;  // 北向流速 (m/s) 
    float up_velocity;     // 垂直流速 (m/s)
    float speed_magnitude; // 流速大小 (m/s)
    float direction;       // 流向 (度)
    bool valid;            // 数据是否有效
} LayerVelocity;

// ADCP数据结构定义
typedef struct {
    // 公共字段
    uint8_t  head[8];        // 头码
    uint16_t ping_count;      // 呯集合计数
    
    // 水跟踪特有字段
    float    water_temp;      // 水温(°C)
    float    voltage;         // 供电电压(V)
    uint16_t water_pings;     // 水跟踪呯数
    uint16_t cell_length;     // 水跟踪单元长度(cm)
    uint16_t depth;           // 入水深度(cm)
    uint16_t blind_zone;      // 传感器盲区(cm)
    uint8_t  flow_flag[2];    // 流速标示
    uint16_t flow_data_len;   // 流速数据长度(字节数)
    uint8_t* flow_data;       // 流速数据指针
    uint16_t flow_layer_count;// 流速层数
    
    // 新增：分层流速数据
    LayerVelocity* layer_velocities; // 分层流速数组
    
    // 底跟踪特有字段
    uint16_t bottom_data_length; // 底跟踪数据长度（用于区分新旧格式）
    uint8_t  track_status;    // 底跟踪状态(低4位深度状态,高4位速度状态)
    uint16_t error_code;      // 错误代码
    uint16_t bottom_depth[4]; // 水深数据(4个值)
    int16_t  bottom_velocity[3]; // 底跟踪速度(3个方向)
    int16_t  instrument_velocity[3]; // 仪器坐标系底跟踪速度
    int16_t  earth_velocity[3];     // 地球坐标系底跟踪速度
    int16_t  avg_rph[3];      // 平均RPH
    uint8_t  aux_data[40];    // 辅助信息
    uint16_t crc;             // CRC校验值
    char     timestamp[24];   // 时间字符串
    char     calc_timestamp[10]; // 计算用时间字符串
    // 新增：解析后的时间结构
    struct tm parsed_time;    // 解析后的年月日时分秒
} ADCP_Data;

typedef struct {
    ADCP_State state;
    int config1RetryCount;
    int config2RetryCount;
    int stopConfig1RetryCount;
    int stopConfig2RetryCount;
    uint64_t timerStart;
    uint8_t recvBuffer[1024]; // 接收缓冲区
    int recvIndex;            // 当前接收位置
    bool startSignal;
    bool stopSignal;
    uint32_t u32StartDistance;
    bool isMeasuring;         // 测量状态标志
    
    // 新增：状态机标志
    bool config1AckReceived;  // 配置1回码收到标志
    bool config2AckReceived;  // 配置2回码收到标志  
    bool startAckReceived;    // 开始回码收到标志
    uint64_t u64IntoMeasureStateTime; // 进入测量状态时间
    int RestartCount;           // 重新开始计数
    bool GetMeasureDataFlag ; // 获取测量数据标志

} ADCP_StateMachine;

extern ADCP_StateMachine g_adcpSM;

// 函数声明
int send_Lingkuai_ADCP_CONFIG_1();
int send_Lingkuai_ADCP_CONFIG_2();
int send_Lingkuai_ADCP_Start_1();
int send_Lingkuai_ADCP_Start_2();
void set_adcp_start_signal(bool signal);
void set_adcp_stop_signal(bool signal);
int ADCP_StateMachine_Process(uint8_t* newData, int newDataLen);
void ADCP_StateMachine_TimerProcess(void);
bool checkRecvData(uint8_t *recvData, int recvLen, const uint8_t *expectedData, int expectedLen);
uint16_t le_to_uint16(const uint8_t *data);
int16_t le_to_int16(const uint8_t *data);
int parse_water_track(const uint8_t *data, int length, ADCP_Data *result);
int parse_bottom_track(const uint8_t *data, int length, ADCP_Data *result);
int lingkuai_adcp_recData_Proc(KFIFO_ID pData);
uint8_t Find_adcp_data_type(KFIFO_ID pData, const uint8_t* pWater_trak_head, const uint8_t* pBottom_track_head);
void reset_adcp_state_machine(void);
void force_reset_adcp_state_machine(void);

// 新增函数声明
void calculate_layer_velocities(ADCP_Data* water_track, const ADCP_Data* bottom_track);
LayerVelocity calculate_average_velocity(const ADCP_Data* water_track);
void instrument_to_earth_coordinate(const int16_t instrument_vel[3], const int16_t rph[3], float earth_vel[3]);

#endif