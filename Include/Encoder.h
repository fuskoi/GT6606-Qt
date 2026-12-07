#ifndef _ENCODER_H
#define _ENCODER_H

#include "Common.h"


#define Encoder_car_addr 0X01
#define Encoder_fish_addr 0X02
#define TOTAL_SPACE_REGADDR  0X0009
#define RESET_ZERO_REGADDR   0X0005
#define WRITE_SUBDATA_2    0X00FF
#define ENCODER_REG_NUM  2
#define ENCODE_HEAD1 0XAB
#define ENCODE_HEAD2 0XCD
#define ENCODE_DATALEN 0X05
#define ENCODE_TAIL 0X3D
#define ENCODE_HALF_BASE   0x200200    //编码器中间值

#pragma pack(push, 1)
typedef struct _EncoderSendFrame
{
    uint8_t u8SubAddr;
    uint8_t u8FunctionCode;
    uint16_t u16RegAddr;
    uint16_t u16RegNum;
    uint16_t u16CRC;
}EncoderSendFrame;


typedef struct _EncoderRecFrame_RTU
{
    uint8_t u8SubAddr;
    uint8_t u8FunctionCode;
    uint8_t u8ByteNUm;
    uint32_t u32RegData;
    uint16_t u16CRC;
}EncoderRecFrame_RTU;


typedef struct _EncoderRecFrame_FREE
{
    uint8_t u8Head1;
    uint8_t u8Head2;
    uint8_t u8DataLen;
    uint8_t u8TurnsNum_H;
    uint8_t u8TurnsNum_L;
    uint8_t u8SigleData_H;
    uint8_t u8SigleData_L;
    uint8_t u8SumCheck;
    uint8_t u8NorCheck;
    uint8_t u8Tail;
}EncoderRecFrame_FREE;


typedef struct _ENCODER_DATA_PARA
{
    float fCarCircumference;        //水平编码器一圈的周长
    float fFishCircumference;       //垂直编码器一圈的周长
    float fCarTurnsNum;             //水平编码器转数
    float fFishTurnsNum;            //垂直编码器转数
    float fCarTotalSpace;           //水平编码器总距离
    float fFishTotalSpace;          //垂直编码器总距离
    float fZeroPointSpace;          //电机编码器零点距离（找零位置）
    float fFishZeroPointSpace;       //垂直编码器零点距离（找零位置）
    float fCarLastPointSpace;       //水平编码器最后位置
    float fCableSag;                // 缆道向下高度

}ENCODER_DATA_PARA;

extern ENCODER_DATA_PARA g_stEncoderPara;


typedef enum {
    ENCODER_IDLE = 0,      // 空闲状态
    ENCODER_CAR_PENDING,   // 等待读取水平编码器
    ENCODER_CAR_READING,   // 正在读取水平编码器
    ENCODER_FISH_PENDING,  // 等待读取垂直编码器
    ENCODER_FISH_READING   // 正在读取垂直编码器
} ENCODER_READ_STATE;


#define ENCODER_READ_INTERVAL_MS 40  // 读取间隔40ms
#define RESPONSE_TIMEOUT_MS 100       // 响应超时时间50ms




#pragma pack(pop)

extern uint8_t g_EncoderResetFlag ;

#ifdef CAR_DEVICE
extern uint32_t g_lastEncoderRecvTime;
#endif
int ReadEncoderTotalData(uint8_t encoderAddr);

int ResetEncoder(uint8_t encoderAddr);

int EncoderRecDataProc(KFIFO_ID pData);

int SendDataToEncoder(uint8_t encoderAddr, uint8_t funcCode,uint16_t regAddr,int16_t regNum);

uint32_t FreeDataProc(KFIFO_ID pData ,  WORD *pUsed);

void ManageEncoderReading(void);

int SendEncoderReadRequest(uint8_t encoderAddr);

void EncoderTimerCallback(void * arg);

void EncoderReadingInit(void);

void  ReadEncoderDistencs(void * arg);

#endif