#include "Coulomb.h"
#include "log.h"
#include "CRC.h"
SensorFlag g_stCoulombFlag;
BatteryRecStatus g_stBatteryRecStatus;
Coulomb_data g_stCoulombData;
int g_batteryParaSeri = 0;

void printData(char *note,uint8_t * data,int datalen)
{
	int i = 0;
	printf("%s: ",note);
	for(i = 0;i< datalen;i++)
	{
		printf("%02x ",data[i]);
	}
	printf("\n");
}



/*
*函数名称:SensorSendDataCmd
*函数功能:通过串口发送MODBUS协议数据
*输   入:uint8_t SubAddr  从设备地址,uint8_t FuncCode  功能码, uint16_t RegAddr  寄存器地址,uint16_t RegNum    寄存器数量
*输   出: 
*返   回:成功       失败
*/

int SensorSendDataCmd(uint8_t SubAddr,uint8_t FuncCode, uint16_t RegAddr,uint16_t RegNum)
{
	uint8_t buffer[24] = {0};
	ModbusSendFrame stSendFrame;
	//printf("sizeof(ModbusSendFrame) is %d\n",sizeof(ModbusSendFrame));
	stSendFrame.u8SubAddr = SubAddr;
	stSendFrame.u8Funcode = FuncCode;
	stSendFrame.u16RegAddr = RegAddr;
	stSendFrame.u16RegData = RegNum;
	stSendFrame.u16RegAddr = swap_u16(stSendFrame.u16RegAddr);
	stSendFrame.u16RegData = swap_u16(stSendFrame.u16RegData);
	stSendFrame.u16CRC = CRC16_Modbus((uint8_t *)&stSendFrame, sizeof(ModbusSendFrame) - 2);
	stSendFrame.u16CRC = swap_u16(stSendFrame.u16CRC);
	memcpy(buffer,(uint8_t * )&stSendFrame,sizeof(ModbusSendFrame));
	LOG(LOG_DEBUG,"Coulomb send data is");
	LOG_ARRAY(LOG_DEBUG,buffer,sizeof(ModbusSendFrame),"%02x");
	IGNORE_RESULT(write(g_stDevicelist.UartList[g_stDevicelist.Coulomb].i32fd, buffer, sizeof(ModbusSendFrame)));
	return SUCCESS;
}
/*
*函数名称:ReadBatterySOCCmd
*函数功能:读取电池剩余容量百分比
*输   入:无
*输   出: 无
*返   回:成功       失败
*/

int ReadBatterySOCCmd()
{
	//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
	g_stCoulombFlag.u8Coulomb_SOC_Flag = 1;
	//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
	LOG(LOG_INFO,"Send Read Battery SOC Cmd");
	return SensorSendDataCmd(g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE,COULOMB_SOC_REG,1);
}

/*
*函数名称:ReadBatteryVoltageCmd
*函数功能:读取电池电压
*输   入:无
*输   出: 无
*返   回:成功       失败
*/

int ReadBatteryVoltageCmd()
{
	//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
	g_stCoulombFlag.u8Coulomb_voltage_flag = 1;
	//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
	LOG(LOG_INFO,"Send Read Battery Voltage Cmd");
	return SensorSendDataCmd(g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE,COULOMB_VOLTAGE_REG,1);
}

/*
*函数名称:ReadBatteryCurrentCmd
*函数功能:读取电池电流
*输   入:无
*输   出: 无
*返   回:成功       失败
*/

int ReadBatteryCurrentCmd()
{
	//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
	g_stCoulombFlag.u8Coulomb_current_flag = 1;
	//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
	LOG(LOG_INFO,"Send Read Battery Current Cmd");
	return SensorSendDataCmd(g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE,COULOMB_CURRENT_REG,1);
}

/*
*函数名称:ReadBatteryChargeStateCmd
*函数功能:读取电池充电状态
*输   入:无
*输   出: 无
*返   回:成功       失败
*/

int ReadBatteryChargeStateCmd()
{
	//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
	g_stCoulombFlag.u8Coulomb_ChargeState_flag = 1;
	//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
	LOG(LOG_INFO,"Send Read Battery Charge State Cmd");
	return SensorSendDataCmd(g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE,COULOMB_CHARGE_STATE_REG,1);

}

/*
*函数名称:ReadBatteryRemainCapacityCmd
*函数功能:读取电池剩余容量mAh
*输   入:无
*输   出: 无
*返   回:成功       失败
*/

int ReadBatteryRemainCapacityCmd()
{
	//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
	g_stCoulombFlag.u8Coulomb_Remain_capa_flag = 1;
	//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
	
	return SensorSendDataCmd(g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE,COULOMB_REMAIN_CAPACITY_REG,2);
}


void  ReadBatteryState(void *arg)
{

	switch (g_batteryParaSeri ++)
	{
		case 0:
			ReadBatterySOCCmd();
			break;
		case 1:
			ReadBatteryVoltageCmd();
			break;
		case 2:
			ReadBatteryCurrentCmd();
			break;
		case 3:
			ReadBatteryChargeStateCmd();
			break;
		/* case 4:
			ReadBatteryRemainCapacityCmd();
			break; */
		default:
			g_batteryParaSeri = 0;
			break;
		
	}

		
}


int CoulombRecDataProc(KFIFO_ID pData)
{
	
    uint16_t u16RecCRC = 0;
    uint8_t tempbuff[128] ={0};
    uint32_t u32fifolen = 0;
    u32fifolen = kfifo_len (pData);
	if(u32fifolen < 4)
	{
		return ERROR;
	}

	bool  bHeadflag = uartFindFrameHead(pData,g_stDeviceAddr.u8CoulombAddr,READ_BATTERY_CODE);
	if(!bHeadflag)
	{
		return ERROR;
	}
	
	u32fifolen = kfifo_len (pData);
	
	if(u32fifolen <  sizeof(BatteryRecStatus))
	{
		//LOG(LOG_DEBUG,"u32fifolen is %d < sizeof(BatteryRecStatus) %d",u32fifolen,sizeof(BatteryRecStatus));
		return ERROR;
	}
	if(1 == g_stCoulombFlag.u8Coulomb_SOC_Flag)//读取剩余容量百分比的指令返回的数据
	{
		//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
		g_stCoulombFlag.u8Coulomb_SOC_Flag = 0;
		//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
		kfifo_get(pData,tempbuff,7);//读取7个字节
		printData("Battery  SOCRec Data is :",tempbuff,sizeof(BatteryRecStatus));
		memcpy(&g_stBatteryRecStatus,tempbuff,sizeof(BatteryRecStatus));
		u16RecCRC = CRC16_Modbus(tempbuff,sizeof(BatteryRecStatus) -2);
		if(u16RecCRC != swap_u16( g_stBatteryRecStatus.u16CRC))
		{
			LOG(LOG_ERROR,"Battery SOC Rec Data CRC is note Equal");
			return ERROR;
		}
		uint16_t SOC =  swap_u16(g_stBatteryRecStatus.u16RecData );
		g_stCoulombData.u8Soc = (uint8_t)(SOC / 10);
		LOG(LOG_DEBUG,"Battery SOC is %d",g_stCoulombData.u8Soc);
		
		
	}
	if(1 == g_stCoulombFlag.u8Coulomb_voltage_flag)//读取电池电压的指令返回的数据
	{
		//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
		g_stCoulombFlag.u8Coulomb_voltage_flag = 0;
		//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
		kfifo_get(pData,tempbuff,7);//读取7个字节
		printData("Battery voltage_ Rec Data is :",tempbuff,sizeof(BatteryRecStatus));
		memcpy(&g_stBatteryRecStatus,tempbuff,sizeof(BatteryRecStatus));
		u16RecCRC = CRC16_Modbus(tempbuff,sizeof(BatteryRecStatus) -2);
		if(u16RecCRC != swap_u16( g_stBatteryRecStatus.u16CRC))
		{
			LOG(LOG_ERROR,"Battery voltage recData CRC is note Equal");
			return ERROR;
		}
		uint16_t u16CarVol = (uint16_t)(swap_u16(g_stBatteryRecStatus.u16RecData ) * 0.1);
		g_stCoulombData.u16Voltage = u16CarVol;
		LOG(LOG_DEBUG,"Battery Voltage is %.2f V ",(float) u16CarVol / 10); 
	}

	if(1 == g_stCoulombFlag.u8Coulomb_current_flag)//读取电池电流的指令返回的数据
	{
		//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
		g_stCoulombFlag.u8Coulomb_current_flag = 0;
		//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
		
		kfifo_get(pData,tempbuff,7);//读取7个字节
		printData("Battery current Rec Data is :",tempbuff,sizeof(BatteryRecStatus));
		memcpy(&g_stBatteryRecStatus,tempbuff,sizeof(BatteryRecStatus));
		u16RecCRC = CRC16_Modbus(tempbuff,sizeof(BatteryRecStatus) -2);
		if(u16RecCRC != swap_u16( g_stBatteryRecStatus.u16CRC))
		{
			LOG(LOG_ERROR,"Battery current recData CRC is note Equal");
			return ERROR;
		}
		uint16_t u16Current =(uint16_t) (swap_u16(g_stBatteryRecStatus.u16RecData ) * 0.1);
		g_stCoulombData.u16Current = u16Current;
		LOG(LOG_DEBUG,"Battery Current is %.2f A ",(float)(u16Current) /10);
	}
	

	if(1 == g_stCoulombFlag.u8Coulomb_ChargeState_flag)//读取电池充放电状态的指令返回的数据
	{
		//pthread_mutex_lock(&g_lock[g_stDevicelist.Relay]);
		g_stCoulombFlag.u8Coulomb_ChargeState_flag = 0;
		//pthread_mutex_unlock(&g_lock[g_stDevicelist.Relay]);
		
		kfifo_get(pData,tempbuff,7);//读取7个字节
		printData("Battery ChargeStat Rec Data is :",tempbuff,sizeof(BatteryRecStatus));
		memcpy(&g_stBatteryRecStatus,tempbuff,sizeof(BatteryRecStatus));
		u16RecCRC = CRC16_Modbus(tempbuff,sizeof(BatteryRecStatus) -2);
		if(u16RecCRC != swap_u16( g_stBatteryRecStatus.u16CRC))
		{
			LOG(LOG_ERROR,"Battery ChargeStat recData CRC is note Equal");
			return ERROR;
		}
		uint8_t u8ChargeState = swap_u16(g_stBatteryRecStatus.u16RecData ) & 0xff;
		g_stCoulombData.u8ChargeState = u8ChargeState;
		LOG(LOG_DEBUG,"Battery charge state  is %d (0:静止 1:放电 2:充电) ",u8ChargeState);
	}

		

		
		/* if(1 == g_stCoulombFlag.u8Coulomb_Remain_capa_flag)//读取电池电流的指令返回的数据
		{
			g_stCoulombFlag.u8Coulomb_Remain_capa_flag = 0;
			kfifo_get(pData,tempbuff,9);//读取9个字节
			printData("Battery Rec Data is :",tempbuff,sizeof(BatteryRecValue));
			memcpy(&g_BatteryRecValue,tempbuff,sizeof(BatteryRecValue));
			u16RecCRC = CRC16_Modbus(tempbuff,sizeof(BatteryRecValue) -2);
			if(u16RecCRC != swap_u16( g_BatteryRecValue.u16CRC))
			{
				printf("Battery recData CRC is note Equal\n");
				return ERROR;
			}
			printf("Battery Remain Capacity is %d mAh \n",swap_u32(g_BatteryRecValue.u32Value ));
		} */
		

		
	
	
	if(100 <= u32fifolen)
	{
		kfifo_clear(pData);//全部读取
	}
	
	return SUCCESS;
    
}