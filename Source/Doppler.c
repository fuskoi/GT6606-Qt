#include "Doppler.h"
#include "log.h"
#include "CRC.h"
#include "UartProcess.h"
#include "sensor_proc.h"
#include "MeasurementDataStore.h"
#include "SL651_2014.h"
#include "dma_5213.h"
const uint8_t DopplerSigPoint_Start[] = {0xFE, 0x10, 0x00,0xD0, 0x00, 0x02, 0x04, 0x3F, 0x80, 0x00, 0x00, 0xC0, 0x18};//多普勒单点测流开始指令
const uint8_t DopplerSigPoint_Stop[]  = {0xFE, 0x10, 0x00,0xD0, 0x00, 0x02, 0x04, 0x40, 0x00, 0x00, 0x00, 0xD8, 0x24};//多普勒单点测流结束指令

int send_Doppler_start()
{
	LOG(LOG_DEBUG, "send Doppler_ReadDataCmd, fd is %d",g_stDevicelist.UartList[g_stDevicelist.Doppler].i32fd);
	int writeuint8_t = 0;	
	writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.Doppler].i32fd, DopplerSigPoint_Start, sizeof(DopplerSigPoint_Start));
	if(writeuint8_t < sizeof(DopplerSigPoint_Start))
	{
		LOG(LOG_ERROR,"send DopplerSigPoint_Start ERROR");
		return ERROR;
	}
	return SUCCESS;
}

int send_Doppler_stop()
{
	int writeuint8_t = 0;
	
	writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.Doppler].i32fd, DopplerSigPoint_Stop, sizeof(DopplerSigPoint_Stop));
	if(writeuint8_t < sizeof(DopplerSigPoint_Stop))
	{
		LOG(LOG_ERROR,"send DopplerSigPoint_Stop ERROR");
		return ERROR;
	}
	return SUCCESS;
}

/**
 * @brief 读取多普勒设备数据命令函数
 * @details 构造Modbus读取命令帧,用于读取多普勒设备的温度数据
 * @param 无
 * @return int UART写入操作的返回值,表示写入的字节数,负值表示写入失败
 */
int Doppler_ReadDataCmd()
{ 
	/* 构造Modbus帧结构体 */
	MODBUS_FRAME stModbusFrame;
	
	/* 设置从设备地址 */
	stModbusFrame.u8SlaveAddr = g_stDeviceAddr.u8Doppler;
	
	/* 设置功能码为读取寄存器 */
	stModbusFrame.u8FunctionCode = MODBUS_READ_CODE;
	
	/* 设置起始地址为多普勒温度寄存器 */
	stModbusFrame.u16StartAddr = Doppler_temperature;
	stModbusFrame.u16StartAddr = swap_u16(stModbusFrame.u16StartAddr);
	/* 设置数据长度为6个寄存器 */
	stModbusFrame.u16data = 0x0006;
	stModbusFrame.u16data = swap_u16(stModbusFrame.u16data);
	/* 计算并设置CRC校验码 */
	stModbusFrame.u16CRC = CRC16_Modbus((uint8_t*)&stModbusFrame,sizeof(MODBUS_FRAME) - 2);
	stModbusFrame.u16CRC = swap_u16(stModbusFrame.u16CRC);
	/* 通过UART发送Modbus帧到多普勒设备 */
	return UartWrite(g_stDevicelist.UartList[g_stDevicelist.Doppler].i32fd, (uint8_t*)&stModbusFrame, sizeof(MODBUS_FRAME));
	
}


int Doppler_DataProcess_Modbus(KFIFO_ID pData)
{
    Doppler_RecFrame_Modbus stDoppler_RecFrame_Modbus;
    uint8_t tempbuff[128] = {0};
    uint32_t u32fifolen = 0;
    
    u32fifolen = kfifo_len(pData);
    if(u32fifolen < sizeof(Doppler_RecFrame_Modbus))
    {
        return ERROR;
    }
    
    kfifo_preview(pData, tempbuff, sizeof(Doppler_RecFrame_Modbus));
    LOG(LOG_DEBUG, "Doppler_DataProcess_Modbus");
    LOG_ARRAY(LOG_DEBUG, tempbuff, sizeof(Doppler_RecFrame_Modbus), "%02x");
    
    bool bFindHead = uartFindFrameHead(pData, g_stDeviceAddr.u8Doppler, MODBUS_READ_CODE);
    if(bFindHead)
    {
        kfifo_get(pData, tempbuff, sizeof(Doppler_RecFrame_Modbus));
        
        // 解析帧头
        stDoppler_RecFrame_Modbus.u8SlaveAddr = tempbuff[0];
        stDoppler_RecFrame_Modbus.u8FunctionCode = tempbuff[1];
        stDoppler_RecFrame_Modbus.u8DataLen = tempbuff[2];
        
        // 解析数据部分（12字节：3个浮点数）
        // 注意：Modbus通常使用大端序,需要转换为小端序
        uint8_t temp_float[4];
        
        // 解析温度（第1个浮点数,位置3-6）
        temp_float[0] = tempbuff[6];
        temp_float[1] = tempbuff[5];
        temp_float[2] = tempbuff[4];
        temp_float[3] = tempbuff[3];
        memcpy(&stDoppler_RecFrame_Modbus.stdata.fTempterature, temp_float, 4);
        
        // 解析当前流速（第2个浮点数,位置7-10）
        temp_float[0] = tempbuff[10];
        temp_float[1] = tempbuff[9];
        temp_float[2] = tempbuff[8];
        temp_float[3] = tempbuff[7];
        memcpy(&stDoppler_RecFrame_Modbus.stdata.fSpeed, temp_float, 4);
        
        // 解析10秒平均流速（第3个浮点数,位置11-14）
        temp_float[0] = tempbuff[14];
        temp_float[1] = tempbuff[13];
        temp_float[2] = tempbuff[12];
        temp_float[3] = tempbuff[11];
        memcpy(&stDoppler_RecFrame_Modbus.stdata.fAvagereSpeed, temp_float, 4);
        
        // 解析CRC（最后2字节）
        stDoppler_RecFrame_Modbus.u16CRC = (tempbuff[sizeof(Doppler_RecFrame_Modbus)-1] << 8) | tempbuff[sizeof(Doppler_RecFrame_Modbus)-2];
        
        // CRC校验（校验前n-2个字节）
        if(CRC16_Modbus(tempbuff, sizeof(Doppler_RecFrame_Modbus) - 2) != swap_u16(stDoppler_RecFrame_Modbus.u16CRC))
        {
            LOG(LOG_ERROR, "Doppler_DataProcess_Modbus CRC ERROR");
            return ERROR;
        }
        
        // 将解析的数据保存到全局变量中
        g_stSensorData.fDopplerValue = stDoppler_RecFrame_Modbus.stdata.fAvagereSpeed; // 使用当前流速
        // 或者使用平均流速：g_stSensorData.fDopplerValue = stDoppler_RecFrame_Modbus.stdata.fAvagereSpeed;
		// g_stSensorData.fDopplerValue = holt_update(&g_stUartDataTool[g_stDevicelist.Doppler].smoothstate, 
		// 	stDoppler_RecFrame_Modbus.stdata.fSpeed, g_alpha, g_beta, 
		// 	&g_stUartDataTool[g_stDevicelist.Doppler].smoothbuffer, 
		// 	++g_stSensorData.u16DopplerValueNum );
		// 	g_stSensorData.u16DopplerValueNum = g_stSensorData.u16DopplerValueNum %30;
        
        LOG(LOG_DEBUG, "Doppler_DataProcess_Modbus - Temperature: %.2f, Current Speed: %.2f, Average Speed: %.2f",
            stDoppler_RecFrame_Modbus.stdata.fTempterature,
            stDoppler_RecFrame_Modbus.stdata.fSpeed,
            stDoppler_RecFrame_Modbus.stdata.fAvagereSpeed);
			if (g_stSimpleSensorContext.bDopplerWorking && g_stFishWaterStatus.u8Down_surface_status == 1 && g_stFishWaterStatus.u8Up_surface_status == 1) 
			{
				DopplorResult dopplorData = {
					.fSpeed = stDoppler_RecFrame_Modbus.stdata.fAvagereSpeed,
					.u64GetDataTime = getCurrentTimeMs()
				};
				HEX_DATETIME stTime ;
				get_hex_time(&stTime);
				AddADCPMeasurement(&dopplorData, &stTime);	

			}
        return SUCCESS;
    }
    else
    {
        return ERROR;
    }
}