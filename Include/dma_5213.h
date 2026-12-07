#ifndef _DMA_5213_H
#define _DMA_5213_H 
#include "Common.h"
#include  "WebSeriver.h"
#pragma pack(push, 1)
typedef enum _DMA_5213_REGISTER_ID
{
    SWITCH_1_ADC_VALUE = 0,         //开关量1输入ADC值
    DMA_5213_VOLTAGE,               //电压值
    SWITCH_2_ADC_VALUE,             //开关量2输入ADC值
    SWITCH_3_ADC_VALUE,             //开关量3输入ADC值
    SWITCH_DI_STATUS,               //开关量输入状态
    SWITCH_1_COUNT_H = 5,           //开关量1计数值高字节
    SWITCH_1_COUNT_L,               //开关量1计数值低字节
    SWITCH_2_COUNT_H,               //开关量2计数值高字节
    SWITCH_2_COUNT_L,               //开关量2计数值低字节
    SWITCH_DO_STATUS,               //开关量输出状态      
    SWITCH_4_ADC_VALUE = 10,        //开关量4输入ADC值
    SWITCH_3_COUNT_H = 14,          //开关量3计数值高字节
    SWITCH_3_COUNT_L,               //开关量3计数值低字节
    SWITCH_4_COUNT_H,               //开关量4计数值高字节
    SWITCH_4_COUNT_L,               //开关量4计数值低字节
    SWITCH_RESET_VALUE_REG =0X0200  //重置开关量采集小板端口值寄存器

}DMA_5213_REGISTER_ID;          //开关量采集小板寄存器ID    

typedef enum _DMA_5213_RELAY_CMD {

    RELAY_OFF = 0,
    RELAY_ON = 1
    
}DMA_5213_RELAY_CMD;

typedef struct _DMA_5213_DISTATUS { 
    uint16_t  u16DI0_STATUS  :1;    //开关量0输入状态
    uint16_t  u16Reserve1    :1;    //保留
    uint16_t  u16DI1_STATUS  :1;    //开关量1输入状态
    uint16_t  u16DI2_STATUS  :1;    //开关量2输入状态
    uint16_t  u16DI3_STATUS  :1;    //开关量3输入状态
    uint16_t  u16Reserve2    :11;   //保留
} DMA_5213_DISTATUS;            //开关量输入状态

typedef struct _DMA_5213_MOTOR_BUTTON
{
    uint16_t  u16MOTOR_BW       :1;         //电机后退
    uint16_t  u16Reserve1       :1;         //保留
    uint16_t  u16MOTOR_FW       :1;         //电机前进
    uint16_t  u16MOTOR_UP       :1;         //电机上升
    uint16_t  u16MOTOR_DOWN     :1;         //电机下降
    uint16_t  u16Reserve2       :11;        //保留
}DMA_5213_MOTOR_BUTTON;

typedef struct _DMA_5213_MOTOR_CTRL
{
    DMA_5213_MOTOR_BUTTON stCtrlButton; //电机控制按钮
    bool bHoriMutexFlag;                //电机水平互斥标志
    bool bVertMutexFlag;                //电机垂直互斥标志
    bool bHoriMotorRunningFlag;         //电机水平运行标志
    bool bVertMotorRunningFlag;         //电机垂直运行标志
    uint8_t TopDiTouchCount;            //上限位计数
    /* data */
}DMA_5213_MOTOR_CTRL;


typedef struct _DMA_5213_DOSTATUS
{
    uint16_t  u16DO0_STATUS  :1;    //开关量0输出状态
    uint16_t  u16DO1_STATUS  :1;    //开关量1输出状态
    uint16_t  u16DO2_STATUS  :1;    //开关量2输出状态
    uint16_t  u16DO3_STATUS  :1;    //开关量3输出状态
    uint16_t  u16Reserve2    :12;   //保留
}DMA_5213_DOSTATUS;             //开关量输出状态

typedef struct _DMA_5123_DATAFLAG
{
    uint8_t u8ReadValueFlag;        //数据读取标志
    uint8_t u8ReadStatusFlag;       //数据状态标志
    uint8_t u8DataErrorFlag;        //数据错误标志
}DMA_5123_DATAFLAG;                 //数据标志

typedef struct _DMA_5213_DIVALUE
{
    uint32_t u32DI0Value;           //DI0-DI3输入值
    uint32_t u32DI1Value;
    uint32_t u32DI2Value;
    uint32_t u32DI3Value;
}DMA_5213_DIVALUE;

typedef struct _DMA_5213_Para_Group
{
    DMA_5213_DISTATUS stDIStatus;       //DI状态
    DMA_5213_DOSTATUS st6DOStatus;      //DO状态
    DMA_5123_DATAFLAG stDataFlag;       //数据标志
    DMA_5213_DIVALUE  stDIValue;        //DI输入值

}DMA_5213_Para_Group;                   //DMA参数组
extern DMA_5213_Para_Group g_stDMA_5213_Para_Group;

typedef struct _RotatorContext
{
    uint32_t preRotatorValue;       // 测量之前的值
    uint8_t preReadFlag;            // 测量之前的数据读取标志
    uint32_t afterRotatorValue;     // 测量之后的值
    uint8_t afterReadFlag;          // 测量之后的数据读取标志
    bool autoStopFlag;              // 是否自动停止模式
    long measureStartTime;          // 测量开始时间（毫秒）
    long measureStopTime;           // 测量停止时间（毫秒）
    long requiredDuration;          // 所需测量时长（毫秒）
} RotatorContext,SensorContext;

extern RotatorContext g_stRotatorContext ;
extern SensorContext g_stDopplerContext;
extern SensorContext g_stSedimentContext;
extern SensorContext g_stDeepthTempContext;
extern SensorContext g_stNCSContext;
extern ReportFishWaterStatus_Inner g_stFishWaterStatus;
extern uint16_t g_u16voltage;   //  电压值
extern DMA_5213_DOSTATUS g_stDOSTATUS;
extern bool g_bRelayCtrlSuccess;


typedef enum _DMA_5213_SWITCH_COM 
{
    RS232_COM = 1,
    RS485_COM = 2,
    
}DMA_5213_SWITCH_COM;



#pragma pack(pop)


int DMA_5213_SendDataCmd(uint8_t SubAddr, uint8_t FuncCode, uint16_t RegAddr, uint16_t RegNum);


void ReadDIStatusCmd();

void ResetRotatorValue(void *arg);

void Read_Status_and_ValueCmd();

void Read_Driver_status();

void Read_DI_DO_StatusCmd();

void DMA5213_RelayCtrl(int relayseri, int relaystatus);

void DMA_5213_POWER_ON(int relay_com);

void DMA_5213_POWER_OFF(int relay_com);

void DMA_5213_RecDIStatusProc(uint16_t u16DiStatus, DI_STATUS_FLAG *pDIStatusFlag);

void DMA_5123_Motor_Ctrl(DMA_5213_MOTOR_BUTTON stCtrlButton);

int DMA_5213_recData_Proc(KFIFO_ID pData);

bool DMA_5213_Relay_isPowered(uint8_t u8RelaySeri);

void relay_test(void *arg);

#endif


