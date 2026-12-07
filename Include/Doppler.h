#ifndef _DOPPLER_H_
#define _DOPPLER_H_

#include "Common.h"
#include "Sensor_data.h"
#pragma pack(push, 1)
//多普勒单点测流返回数据
typedef struct Doppler_value
{
	float fTempterature; // 温度
	float fWaterLevel;   // 水位
	float fSpeed;        // 流速
	
}Doppler_value;


typedef struct _DoppleRecData
{
	float fTempterature;
	float fSpeed;
	float fAvagereSpeed;
	
}DoppleRecData;


typedef struct _Doppler_RecFrame_Modbus
{
	uint8_t u8SlaveAddr;
	uint8_t u8FunctionCode;
	uint8_t u8DataLen;
	DoppleRecData stdata;
	uint16_t u16CRC;
}Doppler_RecFrame_Modbus;

typedef enum _Doppler_RegAddr			//多普勒寄存器地址
{
	Doppler_temperature = 0x00a0,		//温度
	Doppler_Speed_perSecond = 0x00a2,	//每秒测速
	Doppler_Speed_10s_Avage = 0x00a4,	//10秒平均测速
}Doppler_RegAddr;

#pragma pack(pop)


#endif

int send_Doppler_start();

int send_Doppler_stop();

int Doppler_ReadDataCmd();


int Doppler_DataProcess_Modbus(KFIFO_ID pData);
