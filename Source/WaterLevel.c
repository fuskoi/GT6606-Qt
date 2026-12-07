#include "WaterLevel.h"
#include "log.h"
#include "WebSeriver.h"
#include "CRC.h"
#include "UartProcess.h"
/*
*函数名称:ReadWaterLevel
*函数功能:读取雷达水位计指令
*输   入:void *arg
*输   出:无
*返   回:无
*/
void  ReadWaterLevel(void * arg)
{ 
    uint8_t buff[20] = {0};
    MODBUS_FRAME sendData;
    
    sendData.u8SlaveAddr = g_stDeviceAddr.u8WaterLevel;
    sendData.u8FunctionCode = MODBUS_READ_CODE;
    if(g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_RADAR)  //雷达水位计
    {
        sendData.u16StartAddr = 0x03e8;
        sendData.u16data = 0x0001;
    }
    else if(g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_PASSIVE_SELF_COMPANY) //  被动式自己公司
    {
        sendData.u16StartAddr = 0x0001;
        sendData.u16data = 0x0002;
    }
    else if(g_stTyls_config.stWaterLevelConfig.u16WaterType ==  WATER_TYPE_PASSIVE_YILINENG )           // 被动亿立能//被动式其他公司,直接监听
    {
        LOG(LOG_DEBUG,"READ_YILINENG_WATER_LEVEL");
        sendData.u16StartAddr = 0x0000;
        sendData.u16data = 0x0002;
        
    }
    else
    {
        return;
    }
    
    
    
    sendData.u16StartAddr = swap_u16(sendData.u16StartAddr);
    sendData.u16data = swap_u16(sendData.u16data);
    sendData.u16CRC = CRC16_Modbus((uint8_t * )&sendData,sizeof(MODBUS_FRAME) - 2);
    sendData.u16CRC = swap_u16(sendData.u16CRC);
    memcpy(buff,(unsigned char *)&sendData,sizeof(MODBUS_FRAME));
    if(UartWrite(g_stDevicelist.UartList[g_stDevicelist.WaterLevel].i32fd,(unsigned char *)&sendData,sizeof(MODBUS_FRAME)) < 0)
    {
        LOG(LOG_ERROR,"UartWrite error");
        return ;
    }
    LOG(LOG_DEBUG,"ReadWaterLevel Send data is ");
    LOG_ARRAY(LOG_DEBUG,buff,sizeof(MODBUS_FRAME),"%02x");
    g_stTyls_config.stWaterLevelConfig.u16waterLevelCount ++;
    g_stTyls_config.stWaterLevelConfig.u16waterLevelCount = g_stTyls_config.stWaterLevelConfig.u16waterLevelCount % 12;
}

/*
*函数名称:ReadWaterLevelper5min
*函数功能:每5秒读取一次水位信息回调函数
*输   入:void *arg
*输   出:无
*返   回:无
*/
void ReadWaterLevelper5min(void * arg)
{

    time_t now = time(NULL);
    struct tm *tm = gmtime(&now);
    if((tm->tm_min % 5)== 0 && tm->tm_sec== 0)
    {
        ReadWaterLevel(arg);
        
    }
    else
    {
        return;
    }
}


uint32_t GetCurrentWaterLevel()
{
	uint32_t waterLevel = 0;
	waterLevel = (g_WebSendWaterLevel == 1000000) ? g_u32waterLevel : g_WebSendWaterLevel;
	//g_stTouchScreenReportData.u16WaterLevelData = (uint16_t) (waterLevel);
	
	return waterLevel;
}

int WaterLevelRecProc(KFIFO_ID pData )
{
    uint16_t u16Airdraft;
    uint8_t tempbuff[2048] ={0};
    uint32_t u32fifolen = 0;
    uint16_t dataLen = 0;
    bool bHeadFlag  = 0;
    u32fifolen = kfifo_len(pData);
    if (MAX_SOFTWARE_SIZE <= u32fifolen )
    {
        LOG(LOG_ERROR,"fifo len %d is out of range (max is %d)",u32fifolen,2000);
        kfifo_clear(pData);
        return ERROR;
    }
    if(u32fifolen <5)
    {
        return ERROR;
    }
    if(u32fifolen > 5)
    {
        kfifo_preview(pData,tempbuff,u32fifolen);
        LOG(LOG_INFO,"WaterLevel rec data is:");
        LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");
    }
    if(g_stTyls_config.stWaterLevelConfig.u16WaterType ==   WATER_TYPE_RADAR //雷达
        || g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_PASSIVE_SELF_COMPANY)//被动式(自己公司)
    
    {
        bHeadFlag = uartFindFrameHead(pData,g_stDeviceAddr.u8WaterLevel,MODBUS_READ_CODE);
        if(bHeadFlag)
        {   
            kfifo_preview(pData, tempbuff,3);
            LOG(LOG_INFO,"Receive WaterLevel Data");
            u32fifolen = kfifo_len(pData);
            dataLen = tempbuff[2] + 5;
            if(dataLen > u32fifolen)
            {
                kfifo_clear(pData);
                LOG(LOG_ERROR,"Waterlevel received data len %d is langer than u32fifolen %d",dataLen,u32fifolen);

                return ERROR;
            }
            kfifo_get(pData,tempbuff,dataLen);
            if(g_stTyls_config.stWaterLevelConfig.u16WaterType ==   WATER_TYPE_RADAR)//雷达  
            {

                u16Airdraft = tempbuff [3];
                u16Airdraft = u16Airdraft <<8;
                u16Airdraft  = u16Airdraft + tempbuff[4];
                g_u32waterLevel = (uint32_t)g_stTyls_config.stWaterLevelConfig.fWaterBase - (u16Airdraft / 10);
                LOG(LOG_INFO,"Receive Rador Data,u16Airdraft level is %d,water level is %d ",u16Airdraft,g_u32waterLevel);
            }
            else if(g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_PASSIVE_SELF_COMPANY) // 被动式
            {
                g_u32waterLevel = (tempbuff[3] << 24) + (tempbuff[4] << 16) + (tempbuff[5] << 8) + tempbuff[6];
            }
            
            else
            {
                g_u32waterLevel = 0;
            }
        }
        
        
        //g_stTouchScreenReportData.u16WaterLevelData = (uint16_t)g_u32waterLevel;
        
        //g_u16WaterLevelArray[g_waterLevelCount] = (uint16_t)g_u32waterLevel;
    
    }
    else if(g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_PASSIVE_OTHER_COMPANY)//第三方公司（沙道观）
    {
        bool bHeadFlag = uartFindFrameHead(pData, '0', '+');
        if(!bHeadFlag)
        {
            return ERROR;
        }
        
        // 获取完整帧（2字节帧头 + 8字节水位数据 = 10字节）
        uint8_t frameData[11] = {0}; // 多1字节用于字符串结束符
        kfifo_get(pData, frameData, 10);
        
        LOG(LOG_DEBUG, "Passive other company water level frame received:");
        LOG_ARRAY(LOG_DEBUG, frameData, 10, "%c");
        
        // 验证数据长度和格式
        if(strlen((char*)frameData) < 10)
        {
            LOG(LOG_ERROR, "Invalid frame length for passive other company water level");
            return ERROR;
        }
        
        // 提取水位数据部分（跳过"0+"前缀）
        char waterLevelStr[9] = {0};
        memcpy(waterLevelStr, frameData + 2, 8);
        
        LOG(LOG_DEBUG, "Water level string: %s", waterLevelStr);
        
        // 验证水位数据格式（应该为XXXX.XXX格式）
        int dotCount = 0;
        for(int i = 0; i < 8; i++)
        {
            if(waterLevelStr[i] == '.')
            {
                dotCount++;
            }
            else if(waterLevelStr[i] < '0' || waterLevelStr[i] > '9')
            {
                LOG(LOG_ERROR, "Invalid character in water level data: %c", waterLevelStr[i]);
                return ERROR;
            }
        }
        
        if(dotCount != 1)
        {
            LOG(LOG_ERROR, "Invalid format: should contain exactly one decimal point");
            return ERROR;
        }
        
        // 转换为浮点数水位值（单位：米）
        float waterLevelFloat = 0.0f;
        if(sscanf(waterLevelStr, "%f", &waterLevelFloat) != 1)
        {
            LOG(LOG_ERROR, "Failed to convert water level string to float");
            return ERROR;
        }
        
        // 将浮点数水位转换为整数（乘以100,单位：厘米）
        g_u32waterLevel = (uint32_t)(waterLevelFloat * 100);
        
        LOG(LOG_DEBUG, "Passive other company water level: %s m -> %u cm", 
            waterLevelStr, g_u32waterLevel);
    }
    else if(g_stTyls_config.stWaterLevelConfig.u16WaterType == WATER_TYPE_PASSIVE_YILINENG) // 被动式亿立能
    {
        bHeadFlag = uartFindFrameHead(pData,0x01,MODBUS_READ_CODE);
        if(bHeadFlag)
        {   
            kfifo_preview(pData, tempbuff,3);
            
            u32fifolen = kfifo_len(pData);
            if(tempbuff[2] == 4)
            {
                dataLen = tempbuff[2] + 5;
                if(dataLen > u32fifolen)
                {
                    kfifo_clear(pData);
                    LOG(LOG_ERROR,"Waterlevel received data len %d is langer than u32fifolen %d",dataLen,u32fifolen);

                    return ERROR;
                }
                kfifo_get(pData,tempbuff,dataLen);
                uint32_t waterDepth = 0;
                LOG(LOG_DEBUG,"Waterlevel received data len %d",dataLen);
                LOG_ARRAY(LOG_DEBUG,tempbuff,dataLen,"%02x");
                
                memcpy(&waterDepth,tempbuff+3,4);  //得到单位为mm
                waterDepth = swap_u32(waterDepth);
                g_u32waterLevel = g_stTyls_config.stWaterLevelConfig.fWaterBase * 1000  + waterDepth;
                g_u32waterLevel = (uint32_t)(g_u32waterLevel / 10);
                LOG(LOG_DEBUG,"Receive YILINENG WaterLevel Data ,waterDepth  %08x,water level is %d",waterDepth,g_u32waterLevel);
            }
            else
            {
                kfifo_get(pData,tempbuff,1);
            }
        }
            

    }
    g_stReportState.u32CurWaterLevel = g_u32waterLevel;
    return SUCCESS;
}