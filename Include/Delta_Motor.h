#ifndef _DELTA_MOTOR_H_
#define _DELTA_MOTOR_H_ 
/*
本文件是针对台达伺服驱动器和电机的文件,
*/

#include "Common.h"


/*速度组合规则
0x0014		0x0115              内部速度1   SPD1_OFF    SPD0_ON     
0x0114		0x0015              内部速度2   SPD1_ON     SPD0_OFF    
0x0014		0x0015              内部速度3   SPD1_ON     SPD0_ON     
*/
#define SPD0_ON  0X0014
#define SPD0_OFF 0X0114
#define SPD1_ON  0X0015
#define SPD1_OFF 0X0115             
#define MOTOR_ENABLE  0X00010000    //使能电机
#define MOTOR_DISABLE 0XFFFFFFFF    //失能电机
#define WRITE_MUL_REG_CODE    0X10  //写多个寄存器

#define ENABLE   1      //使能
#define DISABLE  0      //失能
#define MOTOR_CAR  0    //水平电机
#define MOTOR_FISH 1    //垂直电机
#define MOTOR_ALL  2    //所有电机
#define DETLA_FORWARD      (1)       //前进
#define DETLA_BACKWARD      (-1)    //后退
#define DETLA_UP             (1)      //上升
#define DETLA_DOWN          (-1)    //下降

#define DEFAULT_SPEED_UP_TIME       1000    //默认加速时间2000ms
#define DEFAULT_SPEED_DOWN_TIME     2000    //默认减速时间2000ms
#define DEFAULT_RESISTOR_VALUE      50      //默认回生电阻值
#define FUNCTION_DI_STATUS  0X0027      //DI状态
#define SPEED_DOWN_DENTENCE   100    //减速距离
#define THRIPLE_CHECK_OFF     0x1300   //三相检测关闭
#define PER_CIRCLE_PUU    100000.0f        //每圈PUU数
#define RELEASE_WRITE_PROTECT   271     //释放写保护
#define CAR_RPM_SPEED  (0.034)  //小车每转的线速度
#define FISH_RPM_SPEED (0.013)    //铅鱼每转的线速度
#pragma pack(push, 1)  // 关闭内存对齐,确保结构体紧凑

typedef enum _DELTA_MOTOR_REG
{
    READ_ERROR_CODE = 0X0002,           //读取错误码
    STATUS_1_FUNCTION = 0X0012,         //获取状态缓冲器1的功能
    READ_STATUS_2_FUNCTION = 0X0014,    //获取状态缓冲器2的功能//状态缓冲器2设定为0,读取用户脉冲数
    SET_SPEED_1 = 0X0112,               //设置速度1
    SET_SPEED_2 = 0X0114,           //设置速度2
    SET_SPEED_3 = 0X0116,           //设置速度3
    SET_SPEEDUP_TIME  = 0X0144,     //设置加速时间
    SET_SPEEDDOWN_TIME = 0X0146,    //设置减速时间
    SET_RESISTOR_VALUE = 0X0168,    //设置回生电阻值
    SPECIAL_PARAM = 0X0210,         //特殊参数
    ENCODER_TYPE_SET = 0X028A,      //设置编码器类型
    CLEAR_ENCODER_COUNT = 0X028E,   //清除编码器计数
    SET_SPD0 = 0X0216,              //设置spd1值
    SET_SPD1 = 0X0218,              //设置spd2值
    DI7_FUNCTION_SET = 0X0220,
    DI8_FUNCTION_SET = 0X0222,
    SET_THRIPLE_CHECK_OFF = 0X0282, //三相检测关闭
    SET_MOTOR_ENABLE = 0X023C,      //使能电机
    READ_POSITION    = 0X0520,      //获取位置
} DELTA_MOTOR_REG;                  //台达电机参数设置寄存器

typedef enum _MOTORENCODER_TYPE
{
    INCREMENTAL_ENCODER = 0,    //增量编码器
    ABSOLUTE_ENCODER = 1,       //绝对编码器
}MOTORENCODER_TYPE;
typedef enum _SPEED_SERI
{
    SPEED_1 = 0X00,
    SPEED_2 = 0X01,
    SPEED_3 = 0X02  
}SPEED_SERI;//速度系列

typedef enum _DEFAULT_SPEED
{
    #ifdef CAR_DEVICE
    DEFAULT_SPEED_1 = 5000,
    #else
    DEFAULT_SPEED_1 = 10000,
    #endif
    DEFAULT_SPEED_2 = 20000,
    DEFAULT_SPEED_3 = 30000  
}DEFAULT_SPEED;//默认速度


typedef struct _DETLA_MODBUS_FRAME
{
    uint8_t u8Addr;         //设备地址
    uint8_t u8Funccode;     //功能码
    uint16_t u16RegAddr;    //寄存器地址
    uint16_t u16RegCount;   //寄存器数量
    uint8_t u8DataByte;     //数据字节  
    int16_t i16Reg1Data;     //寄存器数据
    int16_t i16Reg2Data;     //寄存器数据
    uint16_t u16CRC;        //CRC校验
}DETLA_MODBUS_FRAME;        //台达伺服指令框架（写多个寄存器）

typedef struct _DETLA_DI_STATUS
{
    uint8_t u8DI_1_STATUS :1;
    uint8_t u8DI_2_STATUS :1;
    uint8_t u8DI_3_STATUS :1;
    uint8_t u8DI_4_STATUS :1;
    uint8_t u8DI_5_STATUS :1;
    uint8_t u8DI_6_STATUS :1;
    uint8_t u8DI_7_STATUS :1;
    uint8_t u8DI_8_STATUS :1;
}DETLA_DI_STATUS;   //输入端子状态

typedef struct _DETLA_DATA_FLAG
{
    uint8_t u8ReadDIFlag;
    uint8_t u8ReadPUUFlag;
    uint8_t u8SendCmdFlag;
    uint64_t u64LastSendTime;
    /* 按电机下标区分（0=水平 MOTOR_CAR，1=垂直 MOTOR_FISH）：
       两台驱动器共用一条总线，应答必须按电机分别确认，不能用全局标志 */
    uint8_t u8SetEnableFlag[2];
    uint8_t u8SetSpeedFlag[2];
}DETLA_DATA_FLAG;

extern DETLA_DATA_FLAG g_stDeltaDataFlag;
typedef struct _DETLA_MOTOR_TASK_ARG
{ 
    uint8_t MotorSeri;
    uint8_t speedSeri;
    uint16_t speedValue;
    uint8_t Direction;

}DETLA_MOTOR_TASK_ARG;
extern int32_t g_i32PUU_Value ;
#define READ_INTERVAL_MS 10  // 读取间隔40ms
#define MOTOR_MAX_READ_RETRY_COUNT 3
#define MOTOR_RESPONSE_TIMEOUT_MS 100       // 响应超时时间50ms
// 在 Delta_Motor.h 中更新 MOTOR_READ_STATE 枚举
typedef enum _MOTOR_READ_STATE
{
    STATE_MOTOR_READ_IDLE = 0,
    STATE_MOTOR_READ_DI_STATUS_WAIT,      // 等待读取限位状态
    STATE_MOTOR_READ_DI_STATUS,           // 读取限位状态中
    STATE_MOTOR_READ_POSITION_WAIT,       // 等待读取位置
    STATE_MOTOR_READ_POSITION,            // 读取位置中
} MOTOR_READ_STATE;

// 在 Delta_Motor.h 中添加
typedef enum _MOTOR_REQUEST_TYPE {
    REQUEST_TYPE_DI_STATUS = 0,
    REQUEST_TYPE_POSITION = 1
} MOTOR_REQUEST_TYPE;

typedef struct _MOTOR_REQUEST {
    uint16_t transaction_id;
    MOTOR_REQUEST_TYPE type;
    uint16_t register_addr;
    uint32_t send_time;
    uint8_t retry_count;
    struct _MOTOR_REQUEST *next;
} MOTOR_REQUEST;

typedef struct _MOTOR_DATA_BUFFER {
    DETLA_DI_STATUS di_status;
    int32_t position;
    uint32_t di_update_time;
    uint32_t position_update_time;
    pthread_mutex_t buffer_mutex;
} MOTOR_DATA_BUFFER;




// 在 MOTOR_READ_MANAGER 结构体中添加数据缓冲区
typedef struct _MOTOR_READ_MANAGER {
    MOTOR_READ_STATE stMotorReadState;
    uint32_t s_lastReadTime;
    uint32_t s_retryCount;
    uint32_t s_requestSendTime;
    uint16_t s_lastRequestReg;
    uint32_t s_lastRequestTime;
    uint8_t s_SendCount;
    
    // 新增数据缓冲区
    MOTOR_DATA_BUFFER data_buffer;
} MOTOR_READ_MANAGER;

typedef struct _MOTOR_ERROR_CODE
{
    uint16_t u16CarErrorCode;
    uint16_t u16FishErrorCode;

}MOTOR_ERROR_CODE;

extern MOTOR_ERROR_CODE g_stMotorErrorCode;
#pragma pack(pop)  // 恢复默认内存对齐

void SendDataToDetlaMotor(uint8_t *pdata, uint16_t datalen);

/* 带优先级/合并标志的发送：prio 0=高(控制帧) 1=低(状态读取)，coalesce=1 时同寄存器帧合并 */
void SendDataToDetlaMotor_Prio(uint8_t *pdata, uint16_t datalen, uint8_t prio, uint8_t coalesce);

void Detla_write_mulReg(uint8_t MotorSeri,uint16_t u16StartRegAddr ,int16_t reg1Data,int16_t reg2Data);


void SetMotorEnable(uint8_t MotorSeri, bool enableState);

void SetMotorSpeed(uint8_t MotorSeri , uint8_t spdSeri,int32_t speed);

void SetSpeedUpTime(uint8_t MotorSeri, uint16_t time_ms);

void SetSpeedDownTime(uint8_t MotorSeri, uint16_t time_ms);

void SetMotorResistor(uint8_t MotorSeri, uint16_t resistor);

void SetMotorStatus1_function(uint8_t MotorSeri, uint16_t function);

void SetThripleCheckOff(uint8_t MotorSeri);

void GetMotorDIStatusCmd(uint8_t MotorSeri);

void GetMotorPositionCmd(uint8_t MotorSeri);

void SetSpd_enable(uint8_t MotorSeri, uint8_t spdSeri, bool enableState);

void ResetMotorEncoder(uint8_t MotorSeri);

void ChooseSPD(uint8_t MotorSeri, uint8_t spdSeri);


void Motor_Init(void);

void Detla_motor_Move(uint8_t MotorSeri,uint8_t speedSeri,int16_t speedValue,int8_t Direction);

void Detla_motor_SetSpeed(uint8_t MotorSeri, uint8_t speedSeri, int16_t speedValue, int8_t Direction);

void Detla_motor_Stop(uint8_t MotorSeri,uint8_t speedSeri);
void Detla_motor_Stop_Async(uint8_t MotorSeri,uint8_t speedSeri);

void Delta_motor_Stop_task(void *arg);


DETLA_DI_STATUS Detla_DI_statusProc(uint8_t StatusData);

int MotorRecDataProc(KFIFO_ID pData);

void DetlaMultiWriteRecDeal(uint16_t regaddr, uint8_t MotorSeri);

void MotorTimerCallback(void *arg);

void MotorReadingInit(void);

void GetDI_and_DATA_Cmd(uint8_t MotorSeri);

void MotorErrorCheckTask(void *arg);

bool is_Motor_UpLimited();

bool is_Motor_DownLimited();

bool is_Motor_OriginalLimited();

int32_t GetFishMotorRpm(void);

// 水平电机转速：正=前进 负=后退 0=静止（四川规约行进报告用）
int32_t GetCarMotorRpm(void);

void ReadMotorDIStatusTask(void * arg);

#endif


