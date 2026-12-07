#ifndef _MEASURE_STATE_MACHINE_H_
#define _MEASURE_STATE_MACHINE_H_ 

#include "Common.h"
#include "LinkList.h"
#include "timer_manager.h"
#define DEFAULT_DEPTH_TIMEOUT  (30 * 60 *1000)  //默认超时时间
#define DEFAULT_TEMPERATURE  (25)               //默认温度25度
#define DEFAULT_TENSION      (1000)             //默认张力5000N
#define DEFAULT_LOAD         (150)              //150KG
#define DEFAULT_G   9.80665f
#define VE_ADCP_GO     1    //走航ADCP往
#define VE_ADCP_BACK   0    //走航ADCP回
#define DEFAULT_TOLERANCE 10.0f
#define DEFAULT_ADJUSTMENT_STEP 3.0f

// 通信命令定义
typedef enum {
    CMD_START_NCS,          // 启动非接触式测量
    CMD_START_DEPTH_DEV,    // 启动深度设备测量
    CMD_START_VE_ADCP,      // 启动走航ADCP测量
    CMD_STOP_VE_ADCP,       // 停止走航ADCP测量
    CMD_DATA_RECEIVED       // 数据接收确认
} CommandType;

// 通信数据结构
typedef struct {
    CommandType cmd;
    uint32_t devices;       // 设备掩码
    float depth;             // 当前深度
    uint8_t data[128];       // 测量数据
    uint16_t dataSize;       // 数据大小
} CommPacket;

// 测量状态机
typedef enum {
    STATE_CAR_GOHOME,           //小车回到原点
    STATE_WAIT_CAR_GOHOME,      //等待小车回到原点
    STATE_FISH_UP,              //收起铅鱼
    STATE_WAIT_FISH_UP,         //等待收起铅鱼
    STATE_MOVE_TO_ADJUST_POS_CAR,   // 水平移动到调整位置
    STATE_WAIT_MOVE_TO_ADJUST_POS_CAR,   // 等待水平移动到调整位置
    STATE_MOVE_TO_ADJUST_POS_FISH, // 垂直移动到调整位置
    STATE_WAIT_MOVE_TO_ADJUST_POS_FISH, // 等待垂直移动到调整位置
    STATE_IDLE,                     // 空闲状态
    STATE_START,                    // 启动状态
    STATE_PAUSED,                   // 暂停状态
    STATE_WAIT_RECSTART_ACK,        // 等待启动确认
    STATE_MOVE_TO_START_DIST,       // 水平移动到起点距
    STATE_WAIT_CAR_MOVE_COMPLETE,   // 等待移动完成
    STATE_START_SENSORS,            // 启动传感器
    STATE_WAIT_SENSORS_START,       // 等待传感器启动
    STATE_ENSURE_CAR_STOP,      // 确认小车停止
    STATE_START_NCS,            // 启动非接触式测量
    STATE_WAIT_NCS_DATA,        // 等待NCS数据
    STATE_DOWN_TO_SURFACE_BY_DEPTH,// 测深设备先下降到水面
    STATE_DOWN_TO_SURFACE_BY_TRADITIONAL_ROTATOR,// 传统转子下降到水面
    STATE_DESCEND_TO_DEPTH,     // 下降到测量深度
    STATE_START_DEPTH_MEASURE,  // 启动深度设备测量
    STATE_WAIT_DEPTH_DATA,      // 等待深度测量数据
    STATE_DOWN_TO_SUFACE_PREV,  // 下降到水面(无升度设备时,下降到水面,后开始走航adcp)
    STATE_ASCEND_TO_SURFACE,    // 上升到水面
    STATE_UP_TO_ABOVE_WAIER_50, // 上升到50cm以上
    STATE_REQUEST_DEPTH_DATA,   // 请求深度数据
    STATE_START_VE_ADCP,        // 启动走航ADCP测量
    STATE_MOVE_WITH_VE_ADCP,    // 移动中走航ADCP测量
    STATE_WAIT_VE_ADCP_STARTFLAG,// 等待走航ADCP开始标志
    STATE_VE_ADCP_MOVE_BACK,    // 走航ADCP移动回原点
    STATE_WAIT_VE_ADCP_STARTFLAG_BACK,// 等待走航ADCP开始标志_回程
    STATE_STOP_VE_ADCP,         // 停止走航ADCP测量
    STATE_ASK_VEADCP_DATA_BACK, // 请求走航ADCP数据_回程
    STATE_WAIT_VE_ADCP_DATA_BACK,   // 等待走航ADCP数据_回程
    STATE_COMPLETE,              // 测量完成
    STATE_STOP_SENSOR,              // 停止传感器
    STATE_DOWN_TO_PLATFORM,     // 下降到平台
    STATE_WAIT_DOWN_TO_PLATFORM,    // 等待下降到平台
    STATE_WAIT_REQUEST_ALLDATA_FLAG_BACK,   // 等待请求所有数据标志返回
    STATE_UP_GOHOME,             // 收起铅鱼、移动回原点
    STATE_ASK_FINAL_NCS_DATA,   // 请求最终NCS数据
    STATE_MOVE_TO_CHARGER,      // 移动到充电站
} MeasurementState;

// 新增位置检测结构
typedef struct {
    float targetCarSpace;      // 目标水平位置
    float targetFishSpace;     // 目标垂直位置
    float tolerance;           // 位置容差
} PositionTarget;


// 水面信号标志
typedef struct {
    bool surface_top; // ADCP上方标志（检测是否全部没入水中）
    bool surface_bottom; // ADCP下方标志（检测是否全部提出水面）
} SurfaceSignals;

// 悬链线参数结构
typedef struct {
    float S;          // 缆道跨度 (m)
    float d;          // 垂度 (m)
    float a;          // 悬链线参数
    float ref_temp;   // 参考温度 (°C)
    float base_weight; // 单位长度重量 (N/m)
} CatenaryParams;



typedef struct _DataReceivedFlag{
    bool ncsDataReceived;           // NCS数据是否已接收
    bool adcpDataReceived;          // ADCP数据是否已接收
    bool veAdcpDataReceived;        // VE_ADCP数据是否已接收
    bool mudsDataReceived;          // MUDS数据是否已接收
    bool rotatorDataReceived;       // 转子数据是否已接收
    bool bTemperatureDataReceived;  // 温度数据是否已接收
} DataReceivedFlag;                 // 数据接收标志

extern DataReceivedFlag g_dataReceivedFlag ;
// 深度配置结构体
typedef struct DepthProfile {
    uint32_t guard_front;  // 保护字段
    int count;
    DeepthPara* stDeepthPara;
    uint32_t guard_back;   // 保护字段
} DepthProfile;


// 在测量上下文中添加位置信息
typedef struct {
    MeasurementState state;                 // 当前状态
    PositionTarget currentTarget;           // 当前位置目标
    uint32_t currentStartDistIndex;         // 当前起点距索引
    uint32_t totalStartDistsNum;            // 总起点距数量
    int32_t *startDistances;                // 起点距数组
    DepthProfile* depthProfiles;            // 每条测线的深度配置
    int* currentDepthIndexes;               // 每条测线的当前深度索引
    uint32_t currentElement;                // 当前测量元素
    uint32_t * u32RiverBedElevation;	    //河床高程
    uint32_t *devices;                      // 启用的设备标志
    int currentWaterLevel ;
    int32_t i32VE_ADCPStartpos;            // VE_ADCP起始位置
    int32_t i32VE_ADCPEndpos;              // VE_ADCP结束位置
    uint64_t u64RecordTime;                 //记录时间
    uint64_t u64LastRequestVE_ADCP_single_time;    //VE_ADCP上一次请求时间
    uint64_t u64CmdSendTime;                // 命令发送时间
    uint64_t u64LastCarStopTime;            // 上一次小车停止时间
    uint64_t u64LastFishStopTime;           // 上一次鱼停止时间
    uint64_t u64LastRequestVE_ADCPTime;     // 上一次请求VE_ADCP时间
    uint64_t u64LineStartTime;              // 测线开始时间
    uint64_t u64LineStopTime;               // 测线停止时间
    uint64_t u64MeasureStartTime;           //测量开始时间
    float fLastCarPosition;                 // 上一次小车位置
    float fLastFishPosition ;               // 上一次小鱼位置
    TimeoutTimer timeoutTimer;              // 超时计时器
    DataReceivedFlag stDataReceivedFlag;    // 数据接收标志
    MEASURETIME measure_time;               // 设备测量时间配置
    SurfaceSignals surfaceSignals;          // 水面信号
    float currentAdcpDepth;                 // 当前ADCP深度
    float adcpAdjustmentStep;               // ADCP调整步长
    bool adcpAdjustmentActive;              // 是否正在调整ADCP位置
    uint64_t adcp_go_endtime;               // ADCP往终点时间

    float currentDepthDepth;                 // 当前深度设备深度
    float DepthAdjustmentStep;               // 深度设备调整步长
    bool deepthAdjustmentActive;            // 深度设备测量调整
    float fAirDraft;                      //空高
    float fInwaterDepth ;                     //入水深度

    bool is_StartedFlag;                    // 系统是否启动
    bool paused;                            // 系统是否暂停
    bool bErrorFlag;                        // 系统是否出错
    MeasurementState prePauseState;         // 暂停前的状态
    MOTOR_STATE preCarMotorState;           // 暂停前的车电机状态
    MOTOR_STATE preFishMotorState;          // 暂停前的垂直电机状态
    PositionTarget pausePosition;           // 暂停时的目标位置
    TimeoutTimer prePauseTimer;             // 暂停前的超时定时器
    uint64_t pauseStartTime;                // 暂停开始时间
    pthread_mutex_t lock;                   // 锁
    bool bSpeedDownFlag;                    // 减速标志
    bool bCompleteFlag;                     // 完成标志
    float initialAdcpDepth;                 // 初始ADCP深度（水面位置）
    float initialCatenaryDepth;             // 初始悬链线深度变化量
    float initialCarPosition;               // 初始水平位置
    bool hasVeAdcpMeasurement;              // 是否有走航ADCP测量任务
    bool hasDepthMeasurement;               // 是否有深度测量任务
    bool hasNcsMeasurement;                 // 是否有非接触式测量任务
    bool bNCSDataRequested;                  // 是否请求非接触式数据
    bool hasOnlyNCSMeasurement;             // 是否只有非接触式测量任务
    bool allDevicesMeasurementComplete;     // 所有设备测量是否完成
    uint8_t ResendCount;                    // 重发计数
    uint8_t Start_measure_ACK;              // 启动测量ACK
    uint32_t actureDepthElement;            // 实际测量元素
    uint8_t u8CarLastDirection;             // 小车上一次方向
    uint8_t u8FishLastDirection;            //铅鱼上一次方向
    uint8_t u8MeasureState;                 //测量状态 0-未测量 1-开始测量 2-测量中	

    uint8_t u8MeasureDepth;
    int32_t i32MeasureStartDistence;
    uint8_t u8AutoMeasureFlag;              // 自动测量标志
    uint64_t last_rotator_data_time_ms ;
    
} MeasurementContext;

extern MeasurementContext g_measureCtx;

bool position_reached(const PositionTarget *target, int motorseri);

uint32_t get_depth_measurement_timeout(uint32_t devices, const MEASURETIME *measure_time);

bool AllDataReceived(uint32_t devices, const DataReceivedFlag *flags);

float calculate_catenary_parameter(float S, float d);

void init_catenary_params(void);

float temperature_compensation(float base_a, float temp);

float load_compensation(float base_a, float load);

float calculate_catenary_depth(float horizontalMovement);



void handle_pause_command();

void handle_resume_command(void);

uint32_t getInputDeviceElement(uint8_t u8MeasureCtrl);

uint32_t *get_all_devices(uint32_t u32inputElement, MeasureMode stMeasureMode);

uint32_t get_total_start_distances_num(MeasureMode stMeasureMode);

int32_t *get_start_distances_array(MeasureMode stMeasureMode);

uint32_t *Get_u32RiverBedElevation(MeasureMode stMeasureMode);

SLTNode* DeepthProc(MeasureLine stLine);

DeepthPara *get_depths_for_line(MeasureLine stLine);

void init_measurement_context(uint8_t u8inputMeasureCtrl, MeasureMode stMeasureMode, MeasurementContext *ctx);

void stop_all_movements();

void Add_measure_Proc(void *arg);

void Pause_continue_task(void *arg);

void Add_measure_task(void *arg);

void monitor_safety_during_pause(void);


void measurementStateMachine(void);

// 新增状态机重置函数声明
void reset_measurement_state_machine(void);

#endif