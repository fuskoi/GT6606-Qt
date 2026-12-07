#ifndef COULOMB_H_
#define COULOMB_H_

#include "Common.h"
#define READ_BATTERY_CODE   0X04
#pragma pack(push, 1)
typedef struct _ModbusSendFrame 
{
	uint8_t u8SubAddr;
	uint8_t u8Funcode;
	uint16_t u16RegAddr;
	uint16_t u16RegData;
	uint16_t u16CRC;
}ModbusSendFrame ;

typedef struct _RotatorRecDIStatus
{
	uint8_t u8SubAddr;
	uint8_t u8FuncCode;
	uint8_t u8DataByte;
	uint16_t u16RecData;
	uint16_t u16CRC;	
}RotatorRecDIStatus,BatteryRecStatus;
typedef struct _SensorFlag
{

	uint8_t u8Coulomb_SOC_Flag;
	uint8_t u8Coulomb_ChargeState_flag;
	uint8_t u8Coulomb_voltage_flag;
	uint8_t u8Coulomb_current_flag;
	uint8_t u8Coulomb_Remain_capa_flag;

}SensorFlag;
typedef struct _Coulomb_data
{
    uint16_t u16Current;					//电流
    uint16_t u16Voltage;                    //电压
	uint8_t u8Soc;							//电量百分比
	uint8_t u8ChargeState;					//充电状态
}Coulomb_data;
extern SensorFlag g_stCoulombFlag;
extern BatteryRecStatus g_stBatteryRecStatus;
extern Coulomb_data g_stCoulombData;
#define COULOMB_SOC_REG    0X0000//电量百分比
#define COULOMB_CHARGE_STATE_REG  0X001E  //充放电状态
#define COULOMB_VOLTAGE_REG    0X0002//电压
#define COULOMB_CURRENT_REG    0X0003//电流
#define COULOMB_REMAIN_CAPACITY_REG  0X0010//剩余容量mAh
#pragma pack(pop)

#endif

int SensorSendDataCmd(uint8_t SubAddr, uint8_t FuncCode, uint16_t RegAddr, uint16_t RegNum);

int ReadBatterySOCCmd();

int ReadBatteryVoltageCmd();

int ReadBatteryCurrentCmd();

int ReadBatteryChargeStateCmd();

int ReadBatteryRemainCapacityCmd();

void ReadBatteryState(void *arg);

int CoulombRecDataProc(KFIFO_ID pData);
