#include "deepth_temp.h"
#include "CRC.h"
#include "UartProcess.h"
#include"log.h"
#include "Sensor_data.h"






void deepth_temp_get_temp_value()
{
    send_modbus_frame(g_stDeviceAddr.u8deepth_temp, MODBUS_READ_CODE, DEEPTH_TEMP_TEMP_REG, 1,g_stDevicelist.Deepth);
}


static char* deepth_Error_str[] = {"DEEPTH_TEMP_FUNC_CODE_ERROR","DEEPTH_TEMP_REG_ADDR_ERROR","DEEPTH_TEMP_REG_NUM_ERROR"};
void deepth_temp_error_process(uint8_t u8ErrorCode  )
{
    LOG(LOG_ERROR, "deepth_temp_error_process: %s", deepth_Error_str[u8ErrorCode]);
}


/**
 * @brief 处理沉积物温度数据接收的函数
 * 
 * 该函数从指定的KFIFO缓冲区中读取并处理温度传感器返回的数据帧。
 * 包括数据校验、帧头查找、数据解析和滤波处理等步骤。
 *
 * @param[in] pData KFIFO缓冲区ID,用于存储接收到的原始数据
 * @return SUCCESS 表示处理成功；ERROR 表示处理失败或数据异常
 */
int Tempeture_recData_Proc(KFIFO_ID pData)
{
    uint8_t tempbuff[2048] ={0};           // 临时缓冲区,用于预览或取出数据
    uint32_t u32fifolen = 0;               // 存储当前FIFO中的数据长度
    bool  bHeadFlag  = false;              // 标志位,表示是否找到正确的帧头
    float fOriginalValue = 0;              // 原始未滤波的温度值
    TEMP_VALUE_FRAME   stTempValueFrame;   // 用于存储解析后的温度数据帧结构体

    u32fifolen = kfifo_len(pData);

    // 检查FIFO长度是否超过最大允许值
    if (MAX_DATA_LEN <= u32fifolen )
    {
        LOG(LOG_ERROR,"fifo len %d is out of range (max is %d)",u32fifolen,2000);
        kfifo_clear(pData);  // 清空FIFO以避免后续错误
        return ERROR;
    }

    // 数据长度不足一帧最小长度（5字节）,无法处理
    if(u32fifolen <5)
    {
        return ERROR;
    }

    // 如果数据长度大于5字节,则打印调试信息
    if(u32fifolen > 5)
    {
        kfifo_preview(pData,tempbuff,u32fifolen);
        
        LOG(LOG_INFO,"depth_temp  rec data is:");
        LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");
    }

    // 查找MODBUS协议帧头
    bHeadFlag = uartFindFrameHead(pData,g_stDeviceAddr.u8deepth_temp,MODBUS_READ_CODE);
    if(!bHeadFlag)  // 找不到有效帧头,说明数据异常
    {
        kfifo_get(pData,tempbuff,5);         // 取出错误帧的前5个字节
        deepth_temp_error_process(tempbuff[2]); // 对错误码进行处理
        
        return ERROR;
    }
    
    memset(&stTempValueFrame,0,sizeof(TEMP_VALUE_FRAME)); // 初始化帧结构体
    kfifo_preview(pData,tempbuff,u32fifolen);             // 预览当前FIFO中的所有数据
    LOG(LOG_INFO,"temperature rec data is:");
    LOG_ARRAY(LOG_INFO,tempbuff,u32fifolen,"%02x");

    // 正确获取一帧完整的温度数据
    kfifo_get(pData,tempbuff,sizeof(TEMP_VALUE_FRAME));
    memcpy(&stTempValueFrame,tempbuff,sizeof(TEMP_VALUE_FRAME));

    // 将高低字节交换后转换为实际温度值（除以10）
    fOriginalValue = swap_u32(stTempValueFrame.i16value) /10;

    // 使用Holt滤波算法对原始温度值进行平滑处理
    g_stSensorData.fTemperature = holt_update(&g_stUartDataTool[g_stDevicelist.Deepth].smoothstate, 
                                              fOriginalValue, 
                                              g_alpha, 
                                              g_beta, 
                                              &g_stUartDataTool[g_stDevicelist.Deepth].smoothbuffer, 
                                              ++g_stSensorData.u16TemperatureNum );

    // 循环计数器,防止溢出
    g_stSensorData.u16TemperatureNum = g_stSensorData.u16TemperatureNum %30;

    // 打印原始值和平滑后的温度值
    LOG(LOG_DEBUG,"Sensor original Value: %.04f mg/L,smoothed SedimentData is %.04f mg/L",fOriginalValue,g_stSensorData.fTemperature);    
        
    return SUCCESS; 
}