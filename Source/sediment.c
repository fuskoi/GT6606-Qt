#include "sediment.h"
#include "CRC.h"
#include "UartProcess.h"
#include"log.h"
#include "Sensor_data.h"
#include "deepth_temp.h"
#include "MeasurementDataStore.h"
#include "SL651_2014.h"
#include "sensor_proc.h"
#include "dma_5213.h"

    
void sed_wipe_lens()
{
    LOG(LOG_DEBUG,"Send wipe lens command");
    send_modbus_frame(g_stDeviceAddr.u8SedimentAddr, MODBUS_WRITE_CODE, SED_WIPE_LENS_REG, START_CLEAN,g_stDevicelist.Sediment_Depth_Temp);
    
}



void sed_get_measure_value()
{
    send_modbus_frame(g_stDeviceAddr.u8SedimentAddr, MODBUS_READ_CODE, SED_MEASURE_VALUE, 2,g_stDevicelist.Sediment_Depth_Temp);
    
}





static char * errorstr[] = {"FUNC_CODE_ERROR","START_ADDR_ERROR","VALUE_ERROR","SUB_ADDR_ERROR","SUB_PAULSE","SUB_IN_DEALING"};
void sed_error_process(uint8_t errorCode)
{
    LOG(LOG_ERROR, "sed_error_process: %s", errorstr[errorCode]);
}


int Sediment_recData_Proc(KFIFO_ID pData)
{
    uint8_t tempbuff[2048] ={0};
    uint32_t u32fifolen = 0;
    bool  bHeadFlag  = false;
    float fOriginalValue = 0;   //原始数据
    SEDIMENT_VALUE_FRAME stSedimentValueFrame;
    u32fifolen = kfifo_len(pData);
    if (MAX_DATA_LEN <= u32fifolen )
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
        
        LOG(LOG_INFO,"SENSOR rec data is:");
        LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");
    }

    bHeadFlag = uartFindFrameHead(pData,g_stDeviceAddr.u8SedimentAddr,MODBUS_READ_CODE);
    if(!bHeadFlag)  // 出现错误数据
    {
        kfifo_get(pData,tempbuff,5);
        sed_error_process(tempbuff[2]);
        
        return ERROR;
    }
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm *tm = localtime(&ts.tv_sec);
    memset(&stSedimentValueFrame,0,sizeof(SEDIMENT_VALUE_FRAME));
    kfifo_preview(pData,tempbuff,u32fifolen);
    LOG(LOG_INFO,"Sediment rec data is:");
    LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");
    kfifo_get(pData,tempbuff,sizeof(SEDIMENT_VALUE_FRAME));
    //memcpy(&stSedimentValueFrame,tempbuff,sizeof(SEDIMENT_VALUE_FRAME));
    //g_stSensorValue.fSedimentValue = stSedimentValueFrame.fSedimentValue  ;

    uint32_t temp = ((uint32_t)tempbuff[3] << 24) | 
                    ((uint32_t)tempbuff[4] << 16) | 
                    ((uint32_t)tempbuff[5] << 8)  | 
                    tempbuff[6];


    memcpy(&fOriginalValue,&temp,sizeof(float));
    fOriginalValue = fOriginalValue / 1000;
    g_stSensorData.stSedimentValue.atDtailResult[g_stSensorData.stSedimentValue.u8detailResultNum].u8Hour = tm->tm_hour;
    g_stSensorData.stSedimentValue.atDtailResult[g_stSensorData.stSedimentValue.u8detailResultNum].u8Minute = tm->tm_min;
    g_stSensorData.stSedimentValue.atDtailResult[g_stSensorData.stSedimentValue.u8detailResultNum].u8Second = tm->tm_sec;
    g_stSensorData.stSedimentValue.atDtailResult[g_stSensorData.stSedimentValue.u8detailResultNum].u32Result = fOriginalValue;
    g_stSensorData.stSedimentValue.u8detailResultNum ++;
    g_stSensorData.stSedimentValue.fAvagMuds = holt_update(&g_stUartDataTool[g_stDevicelist.Sediment].smoothstate, 
                                                fOriginalValue, g_alpha, g_beta, 
                                                &g_stUartDataTool[g_stDevicelist.Sediment].smoothbuffer, 
                                                ++g_stSensorData.u16SedimentValueNum );
    g_stSensorData.u16SedimentValueNum = g_stSensorData.u16SedimentValueNum %30;
    LOG(LOG_DEBUG,"Sensor original Value: %.04f mg/L,smoothed SedimentData is %.04f mg/L",fOriginalValue,g_stSensorData.stSedimentValue.fAvagMuds);    
        
    return SUCCESS; 
}




int Sediment_depth_temp_Rec_Proc(KFIFO_ID pData)
{

    uint8_t tempbuff[2048] ={0};
    uint32_t u32fifolen = 0;
    uint8_t DeviceType  = 0;
    SEDIMENT_VALUE_FRAME stSedimentValueFrame;
    //DEEPTH_VALUE_FRAME   stDepthValueFrame;
    TEMP_VALUE_FRAME    stTempValueFrame;
    u32fifolen = kfifo_len(pData);
    //LOG(LOG_DEBUG,"Sediment_depth_temp_Rec_Proc");
    if (MAX_DATA_LEN <= u32fifolen )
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
        
        LOG(LOG_DEBUG,"SEDIMENT SENSOR rec data is:");
        LOG_ARRAY(LOG_DEBUG,tempbuff,u32fifolen,"%02x");
    }

    DeviceType = uartFindDeviceType(pData,g_stDeviceAddr.u8SedimentAddr,MODBUS_READ_CODE,g_stDeviceAddr.u8deepth_temp,MODBUS_READ_CODE);
    if(DeviceType == 0)  // 出现错误数据
    {
        int ErrorDeviceType = uartFindDeviceType(pData,g_stDeviceAddr.u8SedimentAddr,MODBUS_READ_CODE + 0x80,g_stDeviceAddr.u8deepth_temp,MODBUS_READ_CODE +0x80);//查找出错传感器
        
        switch(ErrorDeviceType)
        {
            case 1:  //泥沙传感器错误
                kfifo_get(pData,tempbuff,5);
                sed_error_process(tempbuff[2]);
            
            break;
            case 2:  //深度温度传感器错误
                kfifo_get(pData,tempbuff,5);
                deepth_temp_error_process(tempbuff[2]);
            break;
            default:

            break;
        }
        return ERROR;
    }
    switch(DeviceType)//正常数据处理
    {
        case 1:  //泥沙数据
            memset(&stSedimentValueFrame,0,sizeof(SEDIMENT_VALUE_FRAME));
            kfifo_preview(pData,tempbuff,u32fifolen);
            LOG(LOG_INFO,"Sediment rec data is:");
            LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");
            kfifo_get(pData,tempbuff,sizeof(SEDIMENT_VALUE_FRAME));
            //memcpy(&stSedimentValueFrame,tempbuff,sizeof(SEDIMENT_VALUE_FRAME));
            //g_stSensorValue.fSedimentValue = stSedimentValueFrame.fSedimentValue  ;
            LOG_ARRAY(LOG_DEBUG,tempbuff,sizeof(SEDIMENT_VALUE_FRAME),"%02x");
            uint32_t temp = ((uint32_t)tempbuff[3] << 24) | 
                            ((uint32_t)tempbuff[4] << 16) | 
                            ((uint32_t)tempbuff[5] << 8)  | 
                            tempbuff[6];

            if(temp == 0)
            {
                temp = 1;
            }
            float fOriginalValue;
            memcpy(&fOriginalValue,&temp,sizeof(float));
            LOG(LOG_DEBUG,"Sensor original Value(SensorRec): %.04f mg/L",fOriginalValue);
            if(fOriginalValue == 0)
            {
                fOriginalValue = 1;
            }
            fOriginalValue = fOriginalValue / 1000;
            

            g_stSensorData.stSedimentValue.fAvagMuds = holt_update(&g_stUartDataTool[g_stDevicelist.Sediment_Depth_Temp].smoothstate, 
                                                        fOriginalValue, g_alpha, g_beta, 
                                                        &g_stUartDataTool[g_stDevicelist.Sediment_Depth_Temp].smoothbuffer, 
                                                        ++g_stSensorData.u16SedimentValueNum );
                                                        g_stSensorData.u16SedimentValueNum = g_stSensorData.u16SedimentValueNum %30;
            //存储获得的泥沙值
            if (/* g_stSimpleSensorContext.bMudsWorking && */ g_stFishWaterStatus.u8Down_surface_status == 1 /* && g_stFishWaterStatus.u8Up_surface_status == 1 */) 
            {
                SedimentResult mudsData;
                mudsData.fResult =(g_stSensorData.stSedimentValue.fAvagMuds) ;
                mudsData.u64GetDataTime = getCurrentTimeMs();
                HEX_DATETIME stTime;
                get_hex_time(&stTime);
                AddMudsMeasurement(&mudsData,&stTime);
            }
            

            LOG(LOG_DEBUG,"Sensor original Value: %.04f mg/L,smoothed SedimentData is %.04f mg/L",fOriginalValue,g_stSensorData.stSedimentValue.fAvagMuds); 
        break;
        case 2:  //深度温度数据
            memset(&stTempValueFrame,0,sizeof(TEMP_VALUE_FRAME));
            kfifo_preview(pData,tempbuff,u32fifolen);
            LOG(LOG_INFO,"deepth rec data is:");
            LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");

            kfifo_get(pData,tempbuff,sizeof(TEMP_VALUE_FRAME));
            memcpy(&stTempValueFrame,tempbuff,sizeof(TEMP_VALUE_FRAME));

            g_stSensorData.fTemperature =(float)(swap_i16(stTempValueFrame.i16value) /10)   ;
            //存储温度数据
            if (g_stSimpleSensorContext.bTempWorking) 
            {
                TemperatureResult stTempResult;
                stTempResult.ftemperature = g_stSensorData.fTemperature;
                stTempResult.u64GetDataTime = getCurrentTimeMs();
                HEX_DATETIME stTime;
                get_hex_time(&stTime);
                AddTemperatureMeasurement(&stTempResult, &stTime);
            }
            LOG(LOG_INFO,"temperature is %d",g_stSensorData.fTemperature); 

        break;
        default:


        break;
    }
    return SUCCESS;
}
