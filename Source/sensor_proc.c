#include "sensor_proc.h"
#include "ringfifo.h"
#include "log.h"
#include "CRC.h"
#include "smoothmonitor.h"
#include "Sensor_data.h"
#include "dma_5213.h"
#include "zigbee_Data_proc.h"
#include "Radar_Speed.h"
#include "Relay.h"
#include "Doppler.h"
#include "lingkuai_adcp.h"
#include "SL651_2014.h"
#include "send_queue.h"
#include "RDI_ADCP.h"
SENSOR_DATA_GROUP g_stSensorData;
uint8_t g_u8Sensorseri = 0;
int g_ValueCount = 0;
RotatorContext g_stRotatorContext = {0};
SensorContext g_stDopplerContext = {0};
SensorContext g_stSedimentContext = {0};
SensorContext g_stDeepthTempContext = {0};
SensorContext g_stNCSContext = {0};



// 全局状态机上下文
SensorStateMachineContext g_stSensorSMContext = {0};
// 简单传感器状态机上下文
SimpleSensorStateMachineContext g_stSimpleSensorContext = {0};


void Sed_wipe_proc(void *arg)
{
    if(g_stDIStatusFlag.u8Down_WaterSurface_flag == 1 || g_stDIStatusFlag.u8UP_WaterSurface_flag == 1)
    {
        sed_wipe_lens();
    }
    
}




/**
 * 上报手动旋转子的值
 * 
 * @param stDataBody 包含手动转子数据的结构体
 * 
 * 此函数负责组装并发送手动旋转器的数据报告它首先初始化一个ReportManuRotatorSpeed结构体,
 * 然后填充命令头信息,包括命令类型、命令长度、命令序列号以及站点ID随后,将手动旋转器的数据
 * 复制到报告结构体中最后,将组装好的数据发送到指定的目的地
 */
int  report_manu_Rotator_value(uint8_t u8Source,uint8_t u8Dest,ReportManuRotatorBody stDataBody)
{

    // 初始化报告数据结构体
    ReportManuRotatorSpeed stReportData;
    memset(&stReportData, 0, sizeof(ReportManuRotatorSpeed));
    
    // 填充命令头信息
    stReportData.stCommandHead.u32Command = REPORT_MANU_ROTATOR_DATA;
    stReportData.stCommandHead.u32CommandLen = sizeof(ReportManuRotatorSpeed )  + sizeof(SeriverCommandTail);
    stReportData.stCommandHead.u32CommandSeri= ++g_u32CommansSeri;
    
    // 复制站点ID到命令头
    memcpy(&stReportData.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    
    // 将手动旋转器的数据复制到报告结构体中
    memcpy(&stReportData.stResultBody,&stDataBody,sizeof(ReportManuRotatorBody));
    
    // 发送数据到目的地
    int ret =  SendDataToDes((uint8_t *)&stReportData,sizeof(ReportManuRotatorSpeed),u8Source,u8Dest);
    return ret == ERROR? ERROR:SUCCESS;
    //SendReportDatawithResponse((uint8_t *)&stReportData,sizeof(ReportManuRotatorSpeed),u8Source,u8Dest,3,6000);
}



/**
 * @brief 上报手动非接触式速度数据
 * @param u8Source 数据源地址
 * @param u8Dest 数据目标地址
 * @param stNCSData 非接触式数据结构体
 * @return 无返回值
 */
int report_manu_NCS_value(uint8_t u8Source,uint8_t u8Dest,ReportManuNoTouchSpeedBody stNCSBody)
{

    ReportManuNoTouchSpeed stNCSData;
    // 填充命令头信息
    stNCSData.stCommandHead.u32Command = REPORT_MANU_NCS_DATA;
    stNCSData.stCommandHead.u32CommandLen = sizeof(ReportManuNoTouchSpeed) + sizeof(SeriverCommandTail);
    stNCSData.stCommandHead.u32CommandSeri= ++g_u32CommansSeri;
    
    // 复制站点ID到命令头
    memcpy(&stNCSData.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    memcpy(&stNCSData.stNCSBody,&stNCSBody,sizeof(ReportManuNoTouchSpeedBody));
    // 发送数据到目的地
    int ret  = SendDataToDes((uint8_t *)&stNCSData,sizeof(ReportManuNoTouchSpeed),u8Source,u8Dest);
    return ret == ERROR? ERROR:SUCCESS;
}

int  report_manu_sediment_value(uint8_t u8Source,uint8_t u8Dest,ReportManuMudsBody stSedimentBody)
{
    ReportManuMuds stSedimentData;
    memset(&stSedimentData,0,sizeof(ReportManuMuds));   
    // 填充命令头信息
    stSedimentData.stCommandHead.u32Command = REPORT_MANU_MUDS_DATA;
    stSedimentData.stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + sizeof(SeriverCommandTail) + 10 + sizeof(MudsDetailResult) * stSedimentBody.u8detailResultNum;
    stSedimentData.stCommandHead.u32CommandSeri= ++g_u32CommansSeri; 
    memcpy(&stSedimentData.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    memcpy(&stSedimentData.stSedimentBody,&stSedimentBody,sizeof(ReportManuMudsBody));
    int ret = SendDataToDes((uint8_t *)&stSedimentData,stSedimentData.stCommandHead.u32CommandLen - 4,u8Source,u8Dest);
    return ret == ERROR? ERROR:SUCCESS;

}

int  report_manu_Doppler_value(uint8_t u8Source,uint8_t u8Dest,ReportManuDopplerBody stDopplerBody)
{
    ReportManuADCPSpeed stDopplerData;
    memset(&stDopplerData,0,sizeof(ReportManuADCPSpeed));   
    // 填充命令头信息
    stDopplerData.stCommandHead.u32Command = REPORT_MANU_ADCP_SPEED;
    stDopplerData.stCommandHead.u32CommandLen = sizeof(ReportManuADCPSpeed) + sizeof(SeriverCommandTail);
    stDopplerData.stCommandHead.u32CommandSeri= ++g_u32CommansSeri; 
    memcpy(&stDopplerData.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    memcpy(&stDopplerData.stResultBody,&stDopplerBody,sizeof(ReportManuDopplerBody));
    int ret = SendDataToDes((uint8_t *)&stDopplerData,sizeof(ReportManuADCPSpeed),u8Source,u8Dest);
    return ret == ERROR? ERROR:SUCCESS;
    //SendReportDatawithResponse((uint8_t *)&stDopplerData,sizeof(ReportManuADCPSpeed),u8Source,u8Dest,3,6000);
}


void report_VE_ADCP_value(uint8_t u8Source,uint8_t u8Dest,ReportVE_ADCPSpeedBody stVE_ADCPody)
{
    ReportveADCPSpeed stVE_ADCPData;
    memset(&stVE_ADCPData,0,sizeof(ReportveADCPSpeed));   
    // 填充命令头信息
    stVE_ADCPData.stCommandHead.u32Command = REPORT_VE_ADCP_SPEED;
    stVE_ADCPData.stCommandHead.u32CommandLen = sizeof(ReportveADCPSpeed) + sizeof(SeriverCommandTail);
    stVE_ADCPData.stCommandHead.u32CommandSeri= ++g_u32CommansSeri; 
    memcpy(&stVE_ADCPData.stCommandHead.au8StationID,g_aStationID,sizeof(g_aStationID));
    memcpy(&stVE_ADCPData.stResultBody,&stVE_ADCPody,sizeof(ReportVE_ADCPSpeedBody));
    SendDataToDes((uint8_t *)&stVE_ADCPData,sizeof(ReportveADCPSpeed),u8Source,u8Dest);

}








// 初始化简化的状态机
void init_simple_sensor_context(SimpleSensorStateMachineContext* context) {
    if (!context) return;
    
    memset(context, 0, sizeof(SimpleSensorStateMachineContext));
    context->ve_adcp_state = VE_ADCP_STATE_IDLE;
    pthread_mutex_init(&context->mutex, NULL);
    
    LOG(LOG_INFO, "Simple sensor state machine context initialized");
}

/**
 * @brief 简化的转子状态机处理
 * 收到启动信号开始工作,有新数据就存储,收到停止信号就停止
 */
void handle_simple_rotator_state(Start_stop_Sensor_Signal *signal) {
    
    
    if(!(signal->u32Element & ROTATOR))
    {
        return;
    }
    if (signal->u8Start_stop_signal == START_SIGNAL) 
    {
        // 启动信号：开始工作
        if (!g_stSimpleSensorContext.bRotatorWorking) 
        {
            g_stSimpleSensorContext.bRotatorWorking = true;
            LOG(LOG_DEBUG, "Rotator started working");    
            // 初始化转子测量
            
            g_stRotatorContext.preReadFlag = 1;
        }
    } 
    else if (signal->u8Start_stop_signal == STOP_SIGNAL) 
    {
        // 停止信号：停止工作
        if (g_stSimpleSensorContext.bRotatorWorking) 
        {
            g_stSimpleSensorContext.bRotatorWorking = false;
            LOG(LOG_DEBUG, "Rotator stopped working");
            
            // 重置转子上下文
            memset(&g_stRotatorContext, 0, sizeof(RotatorContext));
        }
    }
    
    
    
    
}

/**
 * @brief 简化的非接触式传感器状态机处理
 */
void handle_simple_ncs_state(Start_stop_Sensor_Signal *signal) {
    if(!(signal->u32Element & NCS))
    {
        return;
    }
    if (signal->u8Start_stop_signal == START_SIGNAL) 
    {
        if (!g_stSimpleSensorContext.bNCSWorking) 
        {
            g_stSimpleSensorContext.bNCSWorking = true;
            LOG(LOG_DEBUG, "NCS started working");
            
            // 开始NCS测量
            SendQueryCmd(g_stDeviceAddr.u8Radar_Speed);
            SendQueryCmd(g_stDeviceAddr.u8Radar_Speed);
        }
    } 
    else if (signal->u8Start_stop_signal == STOP_SIGNAL) 
    {
        if (g_stSimpleSensorContext.bNCSWorking) 
        {
            g_stSimpleSensorContext.bNCSWorking = false;
            LOG(LOG_DEBUG, "NCS stopped working");
        }
    }
    
  
    
}

/**
 * @brief 简化的泥沙传感器状态机处理
 */
void handle_simple_muds_state(Start_stop_Sensor_Signal *signal) {
    
    if(!(signal->u32Element & MUDS))
    {
        return;
    }
    if (signal->u8Start_stop_signal == START_SIGNAL) 
    {
        if (!g_stSimpleSensorContext.bMudsWorking) {
            g_stSimpleSensorContext.bMudsWorking = true;
            LOG(LOG_DEBUG, "Muds started working");
            
            // 开始泥沙测量
            if(!DMA_5213_Relay_isPowered(RS485_COM))
            {
                LOG(LOG_DEBUG, "DMA5213 Relay RS485_COM is not powered, powering on...");
                DMA_5213_POWER_ON(RS485_COM);
            }
            sed_get_measure_value();
        }
    } 
    else if (signal->u8Start_stop_signal == STOP_SIGNAL) 
    {
        if (g_stSimpleSensorContext.bMudsWorking) {
            g_stSimpleSensorContext.bMudsWorking = false;
            LOG(LOG_DEBUG, "Muds stopped working");
        }
    }
    

    
    // 如果正在工作,处理数据采集和存储
    if (g_stSimpleSensorContext.bMudsWorking) 
    {
        // 定期读取泥沙数据
        if (g_stSensorSMContext.u8SedimentLoopCount >= 59)
        {
            sed_get_measure_value();
            g_stSensorSMContext.u8SedimentLoopCount = 0;
        } 
        else 
        {
            g_stSensorSMContext.u8SedimentLoopCount++;
        }
        
        
    }
}

/**
 * @brief 简化的温度传感器状态机处理
 */
void handle_simple_temp_state(Start_stop_Sensor_Signal *signal) 
{

    
    if(!(signal->u32Element & TEMPRATURE))
    {
        return;
    }
    if (signal->u8Start_stop_signal == START_SIGNAL) {
        if (!g_stSimpleSensorContext.bTempWorking) {
            g_stSimpleSensorContext.bTempWorking = true;
            LOG(LOG_DEBUG, "Temperature sensor started working");
            
            // 开始温度测量
            if(!DMA_5213_Relay_isPowered(RS485_COM))
            {
                LOG(LOG_DEBUG, "DMA5213 Relay RS485_COM is not powered, powering on...");
                DMA_5213_POWER_ON(RS485_COM);
            }
            deepth_temp_get_temp_value();
        }
    } 
    else if (signal->u8Start_stop_signal == STOP_SIGNAL) {
        if (g_stSimpleSensorContext.bTempWorking) {
            g_stSimpleSensorContext.bTempWorking = false;
            LOG(LOG_DEBUG, "Temperature sensor stopped working");
        }
    }
    
    
    // 如果正在工作,处理数据采集和存储
    if (g_stSimpleSensorContext.bTempWorking) 
    {
        // 定期读取温度数据
        if (g_stSensorSMContext.u8SDepthTempLoopCount >= 99) 
        {
            if(!g_stSimpleSensorContext.bMudsWorking)
            {
                
                deepth_temp_get_temp_value();
            }
            
            g_stSensorSMContext.u8SDepthTempLoopCount = 0;
        }
        else 
        {
            g_stSensorSMContext.u8SDepthTempLoopCount++;
        }
        
    }
}


/**
 * @brief 简化的单波束ADCP状态机处理
 */
void handle_simple_doppler_state(Start_stop_Sensor_Signal *signal) 
{

    //LOG(LOG_DEBUG, "Doppler ADCP state machine handling,ELEMENT %d,SIGAL %d",signal->u32Element, signal->u8Start_stop_signal);
    if(!(signal->u32Element & ADCP))
    {
        return;
    }

    if (signal->u8Start_stop_signal == START_SIGNAL) 
    {
        if(!g_stSimpleSensorContext.bDopplerWorking)
        {
            g_stSimpleSensorContext.bDopplerWorking = true;
            LOG(LOG_DEBUG, "Doppler ADCP started working");
            
            // 开始ADCP测量
            if(!DMA_5213_Relay_isPowered(RS485_COM))
            {
                LOG(LOG_DEBUG, "DMA5213 Relay RS485_COM is not powered, powering on...");
                DMA_5213_POWER_ON(RS485_COM);
            }
            
            send_Doppler_start();
        }
        
        
        

    } 
    else if (signal->u8Start_stop_signal == STOP_SIGNAL) 
    {
        if(g_stSimpleSensorContext.bDopplerWorking)
        {
            g_stSimpleSensorContext.bDopplerWorking = false;
            LOG(LOG_DEBUG, "Doppler ADCP stopped working");
            
            // 停止ADCP测量
            send_Doppler_stop();
        }
        
        
        
    }
      
    // 如果正在工作,处理数据采集和存储
    if (g_stSimpleSensorContext.bDopplerWorking) 
    {
        // 定期读取ADCP数据
        static time_t last_read_time = 0;
        time_t current_time = time(NULL);
        
        if (current_time - last_read_time >= 1) 
        {
            Doppler_ReadDataCmd();
            last_read_time = current_time;
        }
    }
}

/**
 * @brief 简化的传感器状态机轮询函数
 */
void simple_sensor_state_machine_poll(void *arg) {
    LOG(LOG_DEBUG, "Simple sensor state machine poll task started");
    
    // 初始化简化状态机
    init_simple_sensor_context(&g_stSimpleSensorContext);
    Start_stop_Sensor_Signal signal;
    while (1) 
    {
        // 获取当前信号信息
        
        memcpy(&signal, &g_stSimpleSensorContext.signal_info, sizeof(Start_stop_Sensor_Signal));
        //LOG(LOG_DEBUG, "Simple sensor state machine poll task,ELEMENT %d,SIGAL %d",g_stSimpleSensorContext.signal_info.u32Element, g_stSimpleSensorContext.signal_info.u8Start_stop_signal);
        // 调用简化的状态机处理函数
        #ifdef FISH_DEVICE
        if((signal.u32Element & ROTATOR))

            handle_simple_rotator_state(&g_stSimpleSensorContext.signal_info);
        if((signal.u32Element & MUDS))
            handle_simple_muds_state(&g_stSimpleSensorContext.signal_info);
        if((signal.u32Element & ADCP))
            handle_simple_doppler_state(&g_stSimpleSensorContext.signal_info);
        
        if((signal.u32Element & TEMPRATURE))
            handle_simple_temp_state(&g_stSimpleSensorContext.signal_info);
        if (g_stSimpleSensorContext.ve_adcp_state != VE_ADCP_STATE_IDLE) //走航ADCP
        {
            handle_ve_adcp_state(&g_stSimpleSensorContext.signal_info);
        }
        #elif defined(CAR_DEVICE)
            handle_simple_ncs_state(&g_stSimpleSensorContext.signal_info);
        #endif
        
        usleep(10000); // 休眠10ms
    }
}

/**
 * @brief 处理走航ADCP传感器状态转换
 * 
 * @param signal 传感器启动/停止信号
 */
void handle_ve_adcp_state(Start_stop_Sensor_Signal *signal) {
    
    if(!(signal->u32Element | VE_ADCP))
    {
        return;
    }

    if(g_stTyls_config.u8ADCP_type == LINGKUAI_ADCP)
    {
        switch (g_stSimpleSensorContext.ve_adcp_state) {
            case VE_ADCP_STATE_IDLE:
                if (signal->u8Start_stop_signal == START_SIGNAL) {
                    // 开始走航ADCP测量
                    set_adcp_start_signal(true);
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_STARTED;
                    LOG(LOG_DEBUG, "VE ADCP measurement started");
                }
                break;
                
            case VE_ADCP_STATE_STARTED:
                if (signal->u8Start_stop_signal == STOP_SIGNAL) {
                    // 停止走航ADCP测量
                    set_adcp_stop_signal(true);
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_STOPPED;
                    LOG(LOG_DEBUG, "VE ADCP measurement stopped");
                }
                break;
                
            case VE_ADCP_STATE_STOPPED:
                // 等待ADCP完全停止
                if (g_adcpSM.state == ADCP_STATE_IDLE) {
                    LOG(LOG_DEBUG, "VE ADCP data processing completed");
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_IDLE;
                }
                break;
        }

    }
    else if(g_stTyls_config.u8ADCP_type == RDI_ADCP)
    { 
        switch (g_stSimpleSensorContext.ve_adcp_state) {
            case VE_ADCP_STATE_IDLE:
                if (signal->u8Start_stop_signal == START_SIGNAL) {
                    // 开始RDI ADCP测量
                    set_rdi_start_signal(true);
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_STARTED;
                    LOG(LOG_DEBUG, "RDI ADCP measurement started");
                }
                break;
                
            case VE_ADCP_STATE_STARTED:
                if (signal->u8Start_stop_signal == STOP_SIGNAL) {
                    // 停止RDI ADCP测量
                    set_rdi_stop_signal(true);
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_STOPPED;
                    LOG(LOG_DEBUG, "RDI ADCP measurement stopped");
                }
                break;
                
            case VE_ADCP_STATE_STOPPED:
                // 等待RDI ADCP完全停止
                if (g_rdiSM.state == RDI_STATE_IDLE) {
                    LOG(LOG_DEBUG, "RDI ADCP data processing completed");
                    g_stSimpleSensorContext.ve_adcp_state = VE_ADCP_STATE_IDLE;
                }
                break;
        }
    }


    
}






uint32_t Generate_rotator_speed(uint32_t u32signalNun,uint16_t u16duration)
{

    float temp = 0.0f;
    uint32_t value;	
    if(0 == u32signalNun || u16duration ==0)
    {
        value = 0;
    }
    else
    {
        u32signalNun = u32signalNun/2;
        temp = g_stTyls_config.stRotatorConfig.fa_value + g_stTyls_config.stRotatorConfig.fb_value * (u32signalNun* (float)g_stTyls_config.stRotatorConfig.u16n_value / u16duration); 
        LOG(LOG_DEBUG,"temp is %f",temp);
        
        temp = temp *10000;
        value = (uint32_t)temp;
        LOG(LOG_DEBUG,"value is %d",value);
        if((value  %  10 )  % 2 == 0) 
        {
            value = value  / 10 ;

        }
        else
        {
            value = value  /10 + 1;
        }
        LOG(LOG_DEBUG,"value is %d",value);
    }
    return value;

}


// 初始化状态机上下文
void init_sensor_sm_context(SensorStateMachineContext* context) {
    if (!context) return;
    
    memset(context, 0, sizeof(SensorStateMachineContext));
    context->rotator_state = ROTATOR_STATE_IDLE;
    context->ncs_state = NCS_STATE_IDLE;
    context->muds_state = MUDS_STATE_IDLE;
    context->doppler_state = DOPPLER_STATE_IDLE;
    context->ve_adcp_state = VE_ADCP_STATE_IDLE;
    context->temp_state = TEMP_STATE_IDLE;
    pthread_mutex_init(&context->mutex, NULL);
    
    LOG(LOG_INFO, "Sensor state machine context initialized");
}
// 更新状态机信号信息
void update_sensor_sm_signal(SensorStateMachineContext* context, const Start_stop_signal_inner* signal) 
{
    if (!context || !signal) 
        return;
    
    pthread_mutex_lock(&context->mutex);
    memcpy(&context->signal_info, signal, sizeof(Start_stop_signal_inner));
    pthread_mutex_unlock(&context->mutex);
    
    LOG(LOG_DEBUG, "Sensor state machine signal updated");
}


// 获取状态机信号信息
void get_sensor_sm_signal(SensorStateMachineContext* context, Start_stop_signal_inner* signal) {
    if (!context ) 
    {
        LOG(LOG_ERROR, "Invalid context parameter");
        return;

    }
    else if (!signal)
    {
        LOG(LOG_ERROR, "Invalid signal parameter");
        return;
    }
    
    uint16_t  u16ElementCount = context->signal_info.u16ElementCount;
    size_t signalSize = sizeof(Start_stop_signal_inner) + u16ElementCount * sizeof(Element_Param);
    //LOG(LOG_DEBUG, "Getting sensor state machine signal,element count %d",u16ElementCount);
    pthread_mutex_lock(&context->mutex);
    memcpy(signal, &context->signal_info, signalSize);
    pthread_mutex_unlock(&context->mutex);
}




