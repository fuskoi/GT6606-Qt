#ifndef _RELAY_H
#define _RELAY_H

#include "Common.h"

#ifndef uint32_t
#define uint32_t unsigned int
#endif

#ifndef uint8_t
#define uint8_t unsigned char
#endif

#ifndef uint16_t
#define uint16_t unsigned short
#endif

#define RELAY_ADDR   0X01  //继电器地址
#define RELAY_COM0_ADDR 0X00  //端口0地址
#define RELAY_COM1_ADDR 0X01  //端口1地址
#define WRITE_SIGLE_COIL  0X05 //写单个线圈功能码
#define READ_COILS        0X01   //读线圈功能码
#define NO_NC   0xff00 //常开 ->常闭
#define NC_NO  0x0000 //常闭 ->常开
#define RED_LIGHT  0X00fd
#define GREEN_LIGHT  0X00fa
#define BLUE_LIGHT  0X00fb
#define YELLOW_LIGHT  0X00fc
#define TURN_ON   0XFF00
#define TURN_OFF  0X0000

#define RELAY_COM_POWER_ON  0x01
#define RELAY_COM_POWER_OFF  0x02

#define RELAY_8_PORT_1  0X00FA      //继电器8路端口1
#define RELAY_8_PORT_2  0X00FB      //继电器8路端口2
#define RELAY_8_PORT_3  0X00FC      //继电器8路端口3
#define RELAY_8_PORT_4  0X00FD      //继电器8路端口4
#define RELAY_8_PORT_5  0X00FE      //继电器8路端口5
#define RELAY_8_PORT_6  0X00FF      //继电器8路端口6
#define RELAY_8_PORT_7  0X0100      //继电器8路端口7    
#define RELAY_8_PORT_8  0X0101      //继电器8路端口7







#pragma pack(push, 1)

typedef enum _RelayPowerCtrl
{
    RELAY_POWER_ON = NO_NC,     //继电器开启
    RELAY_POWER_OFF = NC_NO     //继电器关闭
}elayPowerCtrl;


/*继电器发送数据帧*/
typedef struct _RelaySendFrame
{
    uint8_t u8Addr;//地址
    uint8_t u8FUncCode;//功能码
    uint16_t u16RegAddr;//寄存器地址
    uint16_t u16RegData;//寄存器数据
    uint16_t u16CRC;//CRC校验
    
}RelaySendFrame;

typedef struct _ErrorState
{
    bool bMotorError;
    bool bEncoderError;
    bool bRealyError;
    bool bSensorError;
    bool bZigbeeError;
    bool bWaterFlagError;  //水面信号异常
    bool bFishLimitError;
}ErrorState;

extern ErrorState g_stErrorState;

typedef enum _RELAY_COM
{
    RELAY_COM1 = 0,
    RELAY_COM4 = 1
}RELAY_COM;

typedef struct _RelayCmdFlag
{ 
    bool relayPowerOnFlag_1;
    bool relayPowerOnFlag_2;
    bool relayPowerOffFlag_1;
    bool relayPowerOffFlag_2;
    bool relay_break_flag_1;
    bool relay_break_flag_2;
    bool relay_unbreak_flag_1;
    bool relay_unbreak_flag_2;

}RelayCmdFlag;

extern float g_fRelay_RtuVoltage ;
extern uint8_t g_u8Relay_1_state ;
extern uint8_t g_u8Relay_2_state ;
extern RelayCmdFlag g_stRelayCmdFlag;

#pragma pack(pop)
int SendDataToRelay(uint8_t relayAddr,uint16_t regAddr,uint16_t regData);
int Relay_MotorBreak(uint16_t regAddr) ;
int Relay_MotorUnbreak(uint16_t regAddr);
int Relay_MotorDrivePowerON(uint8_t relayAddr,uint16_t regAddr);
int Relay_MotorDrivePowerOFF(uint8_t relayAddr, uint16_t regAddr);
int Warning_Speaker_Ctrl(uint8_t u8portState,uint8_t u8portSeri);
int Searchlight_Ctrl(uint8_t u8lightState);
int Relay_LightCtrl(uint16_t LightColor, uint16_t State);
int SendDataTo_8_Port_Relay(uint8_t relayAddr,uint8_t funcode,uint16_t regAddr,uint16_t regData);
void ErrorStateProc(void * arg);
int Relay_dma_recData_Proc(KFIFO_ID pData);

int RelayRecDataProc(KFIFO_ID pData);

int Relay_powerSendDataCmd(uint8_t SubAddr, uint8_t FuncCode, uint16_t RegAddr, uint16_t RegNum);

#endif