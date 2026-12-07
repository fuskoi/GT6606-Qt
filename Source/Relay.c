#include "Relay.h"
#include "CRC.h"
#include "log.h"
#include "WebSeriver.h"
#include "dma_5213.h"
#include "UartProcess.h"
#include "MeasureStateMachine.h"
/*
*函数名称:SendDataToRelay
*函数功能:向继电器发送数据
*输   入:uint16_t regAddr  寄存器地址,uint16_t regData  寄存器数据  
*输   出:无
*返   回:成功      失败
*/
float g_fRelay_RtuVoltage = 0;
uint8_t g_u8Relay_1_state = 0;
uint8_t g_u8Relay_2_state = 0;
ErrorState g_stErrorState;
RelayCmdFlag g_stRelayCmdFlag = {0};
int SendDataToRelay(uint8_t relayAddr,uint16_t regAddr,uint16_t regData)
{
    int WriteByte = 0;
    uint8_t buff[20] = {0};
    RelaySendFrame stSendData;
    stSendData.u8Addr = relayAddr;//RELAY_ADDR;
	stSendData.u8FUncCode = WRITE_SIGLE_COIL;
	stSendData.u16RegAddr = swap_u16(regAddr);
	stSendData.u16RegData = swap_u16(regData);
	stSendData.u16CRC = CRC16_Modbus((unsigned char *)&stSendData,sizeof(RelaySendFrame) - 2);
	stSendData.u16CRC = swap_u16(stSendData.u16CRC);
	WriteByte = UartWrite(g_stDevicelist.UartList[g_stDevicelist.Relay].i32fd,(unsigned char *)&stSendData,sizeof(RelaySendFrame));
    memcpy(buff,&stSendData,sizeof(RelaySendFrame));
    LOG(LOG_INFO,"Send Data to Relay is :");
    LOG_ARRAY(LOG_INFO,buff,sizeof(RelaySendFrame),"%02x");
    if(sizeof(RelaySendFrame)!= WriteByte)
    {
        LOG(LOG_ERROR,"Error :write %d uint8_ts\n",WriteByte);
        return ERROR;
    }
    return SUCCESS;
}



/*
*函数名称:Relay_MotorBreak
*函数功能:刹车
*输   入:uint16_t regAddr  寄存器地址
*输   出:无
*返   回:成功      失败
*/

int Relay_MotorBreak(uint16_t regAddr) 
{
    if(regAddr == RELAY_COM0_ADDR)
    {
        g_stRelayCmdFlag.relay_break_flag_1 = true;
    }
    else if(regAddr == RELAY_COM1_ADDR)
    {
        g_stRelayCmdFlag.relay_break_flag_2 = true;
    }
    
	return SendDataToRelay(g_stDeviceAddr.u8Relay_2_port2_break,regAddr,NC_NO);//刹车条件是继电器由常闭到常开,刹车断电失磁
}

/*
*函数名称:Relay_MotorUnbreak
*函数功能:取消刹车
*输   入:uint16_t regAddr  寄存器地址
*输   出:无
*返   回:成功      失败
*/

int Relay_MotorUnbreak(uint16_t regAddr)
{
    
    return SendDataToRelay(g_stDeviceAddr.u8Relay_2_port2_break,regAddr,NO_NC);//取消刹车条件是继电器常开到常闭,刹车通电励磁
        
}

/*
*函数名称:Relay_MotorDrivePowerON
*函数功能:电机驱动器上电
*输   入:uint8_t relayAddr    继电器地址,uint16_t regAddr   继电器端口
*输   出:无
*返   回:成功      失败
*/
int Relay_MotorDrivePowerON(uint8_t relayAddr,uint16_t regAddr)
{
    LOG(LOG_DEBUG,"MotorDrive %d Power ON",regAddr);
    return SendDataToRelay(relayAddr,regAddr,NO_NC);
}



/*
*函数名称:Relay_MotorDrivePowerOFF
*函数功能:电机驱动器断电
*输   入:uint8_t relayAddr    继电器地址,uint16_t regAddr   继电器端口
*输   出:无
*返   回:成功      失败
*/
int Relay_MotorDrivePowerOFF(uint8_t relayAddr,uint16_t regAddr)
{
    LOG(LOG_DEBUG,"MotorDrive %d PowerOFF",regAddr);
    return SendDataToRelay(relayAddr,regAddr,NC_NO);
}



int SendDataTo_8_Port_Relay(uint8_t relayAddr,uint8_t funcode,uint16_t regAddr,uint16_t regData)
{
    int Writeuint8_t = 0;
    uint8_t buff[20] = {0};
    RelaySendFrame stSendData;
    stSendData.u8Addr = relayAddr;//RELAY_ADDR;
	stSendData.u8FUncCode = funcode;
	stSendData.u16RegAddr = swap_u16(regAddr);
	stSendData.u16RegData = swap_u16(regData);
	stSendData.u16CRC = CRC16_Modbus((unsigned char *)&stSendData,sizeof(RelaySendFrame) - 2);
	stSendData.u16CRC = swap_u16(stSendData.u16CRC);
	Writeuint8_t = UartWrite(g_stDevicelist.UartList[g_stDevicelist.Relay].i32fd,(unsigned char *)&stSendData,sizeof(RelaySendFrame));
    memcpy(buff,&stSendData,sizeof(RelaySendFrame));
    LOG(LOG_DEBUG,"Send Data to  8_Port Relay is :");
    LOG_ARRAY(LOG_DEBUG,buff,sizeof(RelaySendFrame),"%02x ");
    if(sizeof(RelaySendFrame)!= Writeuint8_t)
    {
        printf("Error :write %d uint8_ts\n",Writeuint8_t);
        return ERROR;
    }
    return SUCCESS;
}
/**
 * @brief 警告扬声器控制函数
 * 
 * 该函数用于控制警告扬声器的状态,通过8路继电器模块来实现对指定端口的控制
 * 
 * @param portSeri 继电器端口号,指定要控制的继电器通道
 * @param portState 端口状态,指定继电器的开关状态
 * 
 * @return int 返回操作结果,成功返回0,失败返回非0值
 *         具体返回值含义由SendDataTo_8_Port_Relay函数定义
 */
int Warning_Speaker_Ctrl(uint8_t u8portState,uint8_t u8portSeri)
{
    int ret = 0;
    const uint16_t aportSeri[] = {RELAY_8_PORT_1,RELAY_8_PORT_2,RELAY_8_PORT_3,RELAY_8_PORT_4,RELAY_8_PORT_5,RELAY_8_PORT_6,RELAY_8_PORT_7,RELAY_8_PORT_8};
    if(u8portSeri < 1 || u8portSeri >= sizeof(aportSeri)/sizeof(aportSeri[0]))
    {
        LOG(LOG_ERROR,"Error :portSeri is error");
        return ERROR;
    }
    uint16_t u16portState  = 0;
    if(u8portState )
    {
        u16portState =  NO_NC ;
        ret = SendDataTo_8_Port_Relay(g_stDeviceAddr.u8Relay_8_port ,WRITE_SIGLE_COIL,aportSeri[u8portSeri],u16portState);
        mSleep(50);
        u16portState =  NC_NO ;
        ret &= SendDataTo_8_Port_Relay(g_stDeviceAddr.u8Relay_8_port ,WRITE_SIGLE_COIL,aportSeri[u8portSeri],u16portState);
    }
    else
    {
        u16portState =  NC_NO ;
        ret = SendDataTo_8_Port_Relay(g_stDeviceAddr.u8Relay_8_port ,WRITE_SIGLE_COIL,aportSeri[u8portSeri],u16portState);
    }
    return ret;
}

/**
 * @brief 探照灯控制函数
 * 
 * 该函数用于控制8路继电器端口上的探照灯状态
 * 
 * @param lightState 灯的状态值,用于设置继电器端口1的线圈状态
 *                   0: 关闭状态,非0: 开启状态
 * 
 * @return int 返回操作结果
 *              0: 操作成功
 *              非0: 操作失败,具体错误码由SendDataTo_8_Port_Relay函数定义
 */
int Searchlight_Ctrl(uint8_t u8lightState)
{
    uint16_t u6lightState = u8lightState ? NO_NC : NC_NO;
    return SendDataTo_8_Port_Relay(g_stDeviceAddr.u8Relay_8_port ,WRITE_SIGLE_COIL,RELAY_8_PORT_1,u6lightState);
}





int Relay_LightCtrl(uint16_t LightColor,uint16_t State)
{   //03 0F 00 FA 00 08 01 00 A7 58 
    uint8_t sendbuff[10]= {0x03, 0x0f, 0x00, 0xfa, 0x00, 0x08, 0x01, 0x00, 0xA7, 0x58};

    int Writeuint8_t = UartWrite(g_stDevicelist.UartList[g_stDevicelist.Relay].i32fd,sendbuff,sizeof(sendbuff));//全关
    if(Writeuint8_t != sizeof(sendbuff))
    {
        LOG(LOG_ERROR,"8 PORT Realy turn all port off error");
        return ERROR;
    }
    mSleep(100);
    
    return SendDataTo_8_Port_Relay(g_stDeviceAddr.u8Relay_8_port ,WRITE_SIGLE_COIL,LightColor,State);
}

void ErrorStateProc(void * arg)
{
    g_i32GetWaterFrameCount ++;
    if(g_i32GetWaterFrameCount > 24)  // 水面信号异常
    {
        g_stErrorState.bWaterFlagError = true;
        reset_measurement_state_machine();
        //stop_all_movements();
    }   
    else
    {
        g_stErrorState.bWaterFlagError = false;
    }
    g_i32GetfishLimitFrameCount ++;
    if(g_i32GetfishLimitFrameCount > 3)
    {
        g_stErrorState.bFishLimitError = true;
    }
    else
    {
        g_stErrorState.bFishLimitError = false;
    }
}









int Relay_dma_recData_Proc(KFIFO_ID pData)
{
    uint32_t u32fifolen = kfifo_len(pData);
    uint16_t u16ReadFishVoltage = 0;
    
    if (u32fifolen >= MAX_DATA_LEN) 
    {
        LOG(LOG_ERROR, "fifo len %d is out of range (max is %d)", u32fifolen, MAX_DATA_LEN - 1);
        kfifo_clear(pData);
        return ERROR;
    }

    if (u32fifolen < 5) 
    {
        return ERROR;
    }

    uint8_t tempbuff[2048] = {0};
    if (u32fifolen > 5) 
    {
        if (kfifo_preview(pData, tempbuff, u32fifolen) == 0) 
        {
            LOG(LOG_ERROR, "Failed to preview data from FIFO");
            return ERROR;
        }
    }
    
    uint8_t DeviceType = uartFindDeviceType(pData, g_stDeviceAddr.u8Relay_2_port_power, MODBUS_READ_CODE, g_stDeviceAddr.u8DMA_5213, MODBUS_READ_CODE);
    if (DeviceType == 0) 
    {
        // 清理FIFO中的无效数据
        //kfifo_clear(pData);
        return ERROR;
    }
    

    switch (DeviceType) 
    {
        case 1:
            if(kfifo_get(pData, tempbuff, sizeof(MODBUS_RECFRAME)) == sizeof(MODBUS_RECFRAME)) {
                memcpy(&u16ReadFishVoltage, tempbuff + 3, 2);
                u16ReadFishVoltage = swap_u16(u16ReadFishVoltage);
                LOG(LOG_DEBUG, "Voltage is : %d", u16ReadFishVoltage);
                g_stReportState.u16FishVol = (float)u16ReadFishVoltage / 1000.0;
            } 
            else {
                LOG(LOG_ERROR, "Failed to get voltage data from FIFO");
                return ERROR;
            }
            break;

        case 2: 
        {
            kfifo_preview(pData, tempbuff, 3);
            uint8_t recframelen = tempbuff[2] + 5;
            if (recframelen > u32fifolen) 
            {
                //kfifo_clear(pData);
                //LOG(LOG_ERROR, "relay_dma Frame length %d exceeds available data %d", recframelen, u32fifolen);
                return ERROR;
            }
            kfifo_get(pData, tempbuff, recframelen);
            
            //LOG(LOG_DEBUG, "SENSOR rec data is:");
            //LOG_ARRAY(LOG_DEBUG, tempbuff, recframelen, "%02x"); // 限制日志输出长度
            uint16_t u16DIStatus = 0;
            memcpy(&u16DIStatus, tempbuff + 3, sizeof(uint16_t));
            u16DIStatus = swap_u16(u16DIStatus);
            DMA_5213_RecDIStatusProc(*(uint16_t*)&u16DIStatus, &g_stDIStatusFlag);
            memcpy(&g_stDMA_5213_Para_Group.stDIStatus, tempbuff + 3, sizeof(uint16_t));
            uint32_t u32Value = 0;
            memcpy(&u32Value,tempbuff + 3 + sizeof(uint16_t),sizeof(uint32_t));
            u32Value = swap_u32(u32Value);
            g_stDMA_5213_Para_Group.stDIValue.u32DI0Value = u32Value;
            if(g_stRotatorContext.preReadFlag == 1 )
            {
                g_stRotatorContext.preReadFlag = 0;
                g_stRotatorContext.preRotatorValue = g_stDMA_5213_Para_Group.stDIValue.u32DI0Value;
                LOG(LOG_DEBUG, "preRotatorValue: %d", g_stRotatorContext.preRotatorValue);
            }
            else if(g_stRotatorContext.afterReadFlag == 1 )
            {
                g_stRotatorContext.afterReadFlag =0;
                g_stRotatorContext.afterRotatorValue = g_stDMA_5213_Para_Group.stDIValue.u32DI0Value;
                LOG(LOG_DEBUG, "afterRotatorValue: %d", g_stRotatorContext.afterRotatorValue);
            }
            
        }
        break;

        default:
            break;
    }

    return 0; // SUCCESS
}


int RelayRecDataProc(KFIFO_ID pData)
{
    uint32_t u32fifolen = kfifo_len(pData);
    uint16_t u16ReadFishVoltage = 0;
    uint16_t u16Relay_status;
    DMA_5213_DOSTATUS stDOStatus;
    if (u32fifolen >= MAX_DATA_LEN) 
    {
        LOG(LOG_ERROR, "fifo len %d is out of range (max is %d)", u32fifolen, MAX_DATA_LEN - 1);
        kfifo_clear(pData);
        return ERROR;
    }

    if (u32fifolen < 5) 
    {
        return ERROR;
    }

    uint8_t tempbuff[2048] = {0};
    if (u32fifolen > 5) 
    {
        if (kfifo_preview(pData, tempbuff, u32fifolen) == 0) 
        {
            LOG(LOG_ERROR, "Failed to preview data from FIFO");
            return ERROR;
        }
    }
    
    uint8_t DeviceType = uartFindDeviceType(pData, g_stDeviceAddr.u8Relay_2_port_power, MODBUS_READ_CODE, g_stDeviceAddr.u8Relay_2_port2_break, MODBUS_READ_CODE);
    if (DeviceType == 0) 
    {
        static int s_miss;
        if ((s_miss++ % 20) == 0) {
            LOG(LOG_DEBUG, "RelayRecDataProc: no match, fifo=%u peek=%02x %02x %02x",
                (unsigned)u32fifolen,
                tempbuff[0], tempbuff[1], tempbuff[2]);
        }
        kfifo_get(pData, tempbuff, 1);
        // 清理FIFO中的无效数据
        //kfifo_clear(pData);
        return ERROR;
    }
    

    switch (DeviceType) 
    {
        case 1:
        {
            kfifo_preview(pData, tempbuff, 4);
            uint8_t recframelen = tempbuff[2] + 5;
            if(recframelen >50)
            {
                kfifo_get(pData, tempbuff, 1);
                LOG(LOG_ERROR, "relay_dma Frame length %d exceeds available data 50", recframelen);
                return ERROR;
            }
            if(kfifo_get(pData, tempbuff, recframelen) == recframelen) 
            {
                memcpy(&u16ReadFishVoltage, tempbuff + 3, 2);
                u16ReadFishVoltage = swap_u16(u16ReadFishVoltage);
                g_fRelay_RtuVoltage = (float)u16ReadFishVoltage / 1000.0;
                /* 所有 RTU 电压字段统一用本机采样（0.1V 单位） */
                {
                    uint16_t u16RtuVol = (uint16_t)(g_fRelay_RtuVoltage * 10.0f);
                    g_stReportState.u16RTUVol = u16RtuVol;
                    g_stUpCommandGroup.stBasicState.u16RTUVol = u16RtuVol;
                }
                memcpy(&u16Relay_status, tempbuff + 19, sizeof(uint16_t));
                u16Relay_status = swap_u16(u16Relay_status);
                memcpy(&stDOStatus,&u16Relay_status,sizeof(DMA_5213_DOSTATUS));
                g_u8Relay_1_state = stDOStatus.u16DO0_STATUS;
                g_u8Relay_2_state = stDOStatus.u16DO1_STATUS;
                
                LOG(LOG_DEBUG, "RTU Voltage is : %.3f V, relay_1 %s, relay_2 %s",
                    g_fRelay_RtuVoltage,
                    g_u8Relay_1_state == 1 ? "ON" : "OFF",
                    g_u8Relay_2_state == 1 ? "ON" : "OFF");

            } 
        
            else 
            {
                LOG(LOG_ERROR, "Failed to get voltage data from FIFO");
                return ERROR;
            }

        }
            
            break;

        case 2: 
        {
        }
        break;

        default:
            break;
    }

    return 0; // SUCCESS


}

int Relay_powerSendDataCmd(uint8_t SubAddr,uint8_t FuncCode, uint16_t RegAddr,uint16_t RegNum)
{
	uint8_t buffer[24] = {0};
	MODBUS_FRAME stSendFrame;
	//printf("sizeof(ModbusSendFrame) is %d\n",sizeof(ModbusSendFrame));
	stSendFrame.u8SlaveAddr = SubAddr;
	stSendFrame.u8FunctionCode = FuncCode;
	stSendFrame.u16StartAddr = RegAddr;
	stSendFrame.u16data = RegNum;
	stSendFrame.u16StartAddr = swap_u16(stSendFrame.u16StartAddr);
    stSendFrame.u16data = swap_u16(stSendFrame.u16data);
	stSendFrame.u16CRC = CRC16_Modbus((uint8_t *)&stSendFrame, sizeof(MODBUS_FRAME) - 2);
	stSendFrame.u16CRC = swap_u16(stSendFrame.u16CRC);
	memcpy(buffer,(uint8_t * )&stSendFrame,sizeof(MODBUS_FRAME));
	//LOG(LOG_DEBUG,"Sensor send data is");
	//LOG_ARRAY(LOG_DEBUG,buffer,sizeof(MODBUS_FRAME),"%02x");
    write(g_stDevicelist.UartList[g_stDevicelist.Relay].i32fd, buffer, sizeof(MODBUS_FRAME));
    
    
    
	
	return SUCCESS;
}