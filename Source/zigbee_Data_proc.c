#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "log.h"
#include "simple_measure.h"
#include "CRC.h"
#include "UartProcess.h"
#include "SL651_2014.h"
#include "ringfifo.h"
#include "dma_5213.h"
#include "lingkuai_adcp.h"
#include "sensor_proc.h"
#include "zigbee_Data_proc.h"
#include "dacai.h"
#include "MeasurementDataStore.h"
#include "tcp_interface.h"
#include "send_queue.h"
#include "UM982.h"
#include "traditional_rotator.h"
#include "RDI_ADCP.h"
#include "Encoder.h"
#include "Delta_Motor.h"
#include "Relay.h"
// 在包含头文件之后,定义全局变量之前添加
// ADCP 原始数据异步处理队列
#define ADCP_TASK_QUEUE_SIZE 10

typedef struct {
    uint8_t *data;
    size_t len;
    uint8_t source;
    uint8_t dest;
} AdcpRawDataTask;

static AdcpRawDataTask g_adcpTaskQueue[ADCP_TASK_QUEUE_SIZE];
static int g_adcpTaskQueueIn = 0, g_adcpTaskQueueOut = 0, g_adcpTaskQueueCount = 0;
static pthread_mutex_t g_adcpTaskMutex = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t g_adcpTaskCond = PTHREAD_COND_INITIALIZER;

static pthread_t g_adcpProcessorThread;
static volatile int g_adcpProcessorRunning = 1;      // 线程运行标志（程序退出时设为0）
static volatile int g_adcpProcessingEnabled = 0;     // 0=停止处理,1=开始处理（测量中）

MultiFrameContext g_stMultiFrameContext = {0};
uint16_t g_u16Datalen;

// 初始化全局响应上下文
FrameResponseContext g_stFrameResponse = {
    .mutex = PTHREAD_MUTEX_INITIALIZER,
    .cond = PTHREAD_COND_INITIALIZER,
    .response_received = false,
    .expected_frame_seri = 0,
    .response_result = 0
};


/**
 * @brief 根据垂直电机转速获取运动方向
 * @return 1:下降, -1:上升, 0:静止
 */
int8_t get_vertical_motion_direction(void)
{
    int32_t rpm = GetFishMotorRpm();
    if (rpm > 0) return 1;
    if (rpm < 0) return -1;
    return 0;
}


/*
*函数名称:SendDataToDes
*函数功能:向指定目的地发送数据（增强TCP发送安全性）
*输   入:uint8_t *pData - 数据指针, uint16_t u16datalen - 数据长度, uint8_t u8Source - 源地址, uint8_t u8Dest - 目标地址
*输   出:无
*返   回:成功返回发送的字节数,失败返回-1
*/
// int SendDataToDes(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest)
// {
//     uint8_t *tempbuffer = NULL;
//     uint32_t u32tail = SeriverCommandtail;
//     int ret = ERROR;

//     // 输入参数检查
//     if (pData == NULL) 
//     {
//         LOG(LOG_ERROR, "SendDataToDes: null data pointer");
//         return ERROR;
//     }

//     // 数据长度合法性检查
//     if (u16datalen == 0 || u16datalen > MAX_FILE_LEN) 
//     {
//         LOG(LOG_ERROR, "SendDataToDes: invalid data length: %d", u16datalen);
//         return ERROR;
//     }

//     // 计算帧总长度
//     size_t headSize = sizeof(INNER_COMMUNICATION_HEAD);
//     size_t tailSize = sizeof(INNER_COMMUNICATION_TAIL);
//     int frameLength = headSize + u16datalen + sizeof(uint32_t) + tailSize;

//     // 检查帧长度是否合理
//     if (frameLength > 2048) { // 限制最大帧长度
//         LOG(LOG_ERROR, "SendDataToDes: frame too large: %d bytes", frameLength);
//         return ERROR;
//     }

//     // 分配内存并检查
//     tempbuffer = (uint8_t *)malloc(frameLength);
//     if (tempbuffer == NULL)
//     {
//         LOG(LOG_ERROR, "SendDataToDes: failed to allocate memory for frame buffer");
//         return ERROR;
//     }

//     // 初始化结构体
//     INNER_CONMUNICATION stInnerCommunication;
//     memset(&stInnerCommunication, 0, sizeof(stInnerCommunication));

//     // 填充头部信息
//     stInnerCommunication.stInnerHead.u16Head = (uint16_t)(INNER_HEAD1 << 8) | INNER_HEAD2;
//     stInnerCommunication.stInnerHead.u8Source = u8Source;
//     stInnerCommunication.stInnerHead.u8Dest = u8Dest;
//     stInnerCommunication.stInnerHead.u16DataLen = u16datalen + sizeof(uint32_t);
//     get_bcd_time(&stInnerCommunication.stInnerHead.stBcdTime); //加上发送时间
//     // 拷贝头部到缓冲区
//     memcpy(tempbuffer, &stInnerCommunication.stInnerHead, headSize);

//     // 拷贝数据到缓冲区
//     memcpy(tempbuffer + headSize, pData, u16datalen);

//     // 拷贝尾部标识到缓冲区
//     memcpy(tempbuffer + headSize + u16datalen, &u32tail, sizeof(uint32_t));

//     // 计算 CRC 校验值
//     stInnerCommunication.stInnerTail.u16CRC = CRC16_Modbus(tempbuffer + headSize, stInnerCommunication.stInnerHead.u16DataLen);
//     stInnerCommunication.stInnerTail.u16tail = INNER_TAIL;

//     // 拷贝尾部到缓冲区
//     memcpy(tempbuffer + headSize + u16datalen + sizeof(uint32_t), &stInnerCommunication.stInnerTail, tailSize);

//     // 获取发送方向（用于串口发送）
//     int SendDirection = u8Source > u8Dest ? g_stDevicelist.ZigBee_up : g_stDevicelist.ZigBee_down;
    
//     uint32_t Command = 0;
//     memcpy(&Command, pData + 8, sizeof(Command));
    
//     // 打印发送数据前确保 tempbuffer 非空
//     if(tempbuffer != NULL && Command != REPORT_STATE && Command != REPORT_FISH_LIMIT_POS && Command != REPORT_FISH_SURFACE_POS  )
//     {
//         LOG(LOG_DEBUG, "SendDirection:%s, data is", SendDirection == g_stDevicelist.ZigBee_up ? "ZigBee_up" : "ZigBee_down");
//         LOG_ARRAY(LOG_DEBUG, tempbuffer, frameLength, "%02x");
//     }
//     #ifdef DRIVE_DEVICE
//     {
//         if(SendDirection == g_stDevicelist.ZigBee_up)
//         {
//             ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//         }
//         else
//         {
//             // 检查TCP模式并选择发送方式
//             if(g_stTcpConfig.mode != TCP_MODE_NONE)
//             {
//                 // TCP模式：使用TCP发送数据
//                 pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                
//                 if (g_stTcpConfig.connected && g_stTcpConfig.sockfd > 0) 
//                 {
//                     ret = tcp_send_data(g_stTcpConfig.sockfd, tempbuffer, frameLength);
//                     if (ret > 0) 
//                     {
//                         LOG(LOG_DEBUG, "TCP data sent successfully, length: %d", ret);
//                     } 
//                     else {
//                         LOG(LOG_ERROR, "TCP data send failed, falling back to UART");
//                         // TCP发送失败时,回退到串口发送
//                         ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                     }
//                 } 
//                 else 
//                 {
//                     LOG(LOG_WARNING, "TCP not connected, using UART instead");
//                     ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                 }
                
//                 pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
//             }
//             else
//             {
//                 // 非TCP模式：使用原来的串口发送
//                 ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                 if (ret < 0)
//                 {
//                     LOG(LOG_ERROR, "UartWrite failed with error code: %d", ret);
//                 }
//             }

//         }
//     }
//     #elif defined(CAR_DEVICE)
//     {
//         if(SendDirection == g_stDevicelist.ZigBee_down)
//         {
//             ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//         }
//         else
//         {
//             // 检查TCP模式并选择发送方式
//             if(g_stTcpConfig.mode != TCP_MODE_NONE)
//             {
//                 // TCP模式：使用TCP发送数据
//                 pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                
//                 if (g_stTcpConfig.connected && g_stTcpConfig.sockfd > 0) 
//                 {
//                     ret = tcp_send_data(g_stTcpConfig.sockfd, tempbuffer, frameLength);
//                     if (ret > 0) 
//                     {
//                         //LOG(LOG_DEBUG, "TCP data sent successfully, length: %d", ret);
//                     } 
//                     else {
//                         LOG(LOG_ERROR, "TCP data send failed, falling back to UART");
//                         // TCP发送失败时,回退到串口发送
//                         ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                     }
//                 } 
//                 else 
//                 {
//                     LOG(LOG_WARNING, "TCP not connected, using UART instead");
//                     ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                 }
                
//                 pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
//             }
//             else
//             {
//                 // 非TCP模式：使用原来的串口发送
//                 ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//                 if (ret < 0)
//                 {
//                     LOG(LOG_ERROR, "UartWrite failed with error code: %d", ret);
//                 }
//             }

//         }

//     }
//     #else
//     {
//         ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//     }
//     #endif
    
    
   

//     // 释放内存
//     free(tempbuffer);
//     tempbuffer = NULL;
    
//     return ret;
// }


static void process_adcp_raw_data_task(AdcpRawDataTask *task) 
{
    if (!task->data || task->len <= sizeof(SeriverCommandHead)) 
    {
        //SendDataToDes(task->data, task->len, task->source, task->dest);
        LOG(LOG_ERROR, "process_adcp_raw_data_task: Invalid task data");
        return;
    }

    uint8_t *adcp_data = task->data + sizeof(SeriverCommandHead);
    size_t adcp_len = task->len - sizeof(SeriverCommandHead);

    char gga_str[128];
    int gga_len = get_current_gpgga_string(gga_str, sizeof(gga_str));
    uint8_t *new_adcp = NULL;
    size_t new_adcp_len = 0;
    int ret = -1;

    if (gga_len > 0) 
    {
        ret = replace_and_adjust_gga_in_rdi_packet(adcp_data, adcp_len,&new_adcp, &new_adcp_len,gga_str, gga_len);
    }

    if (ret == 0 && new_adcp != NULL) {
        size_t new_total_len = sizeof(SeriverCommandHead) + new_adcp_len;
        uint8_t *send_buf = malloc(new_total_len);
        if (send_buf) {
            memcpy(send_buf, task->data, sizeof(SeriverCommandHead));
            memcpy(send_buf + sizeof(SeriverCommandHead), new_adcp, new_adcp_len);
            // 更新命令头中的数据长度
            SeriverCommandHead *head = (SeriverCommandHead *)send_buf;
            head->u32CommandLen = new_total_len + 4;  // 包含尾部标识
            SendDataToDes(send_buf, new_total_len, task->source, task->dest);
            free(send_buf);
        }
        free(new_adcp);
    } else {
        SendDataToDes(task->data, task->len, task->source, task->dest);
    }
}





/**
 * @brief 发送带应答的数据报告帧,并根据需要等待设备响应
 *
 * 该函数用于构造一个通信帧,包含头部、数据、尾部标识和CRC校验信息,
 * 然后通过串口发送,并根据配置等待对方设备的应答。支持超时重传机制。
 *
 * @param pData         指向要发送的数据缓冲区的指针
 * @param u16datalen    要发送的数据长度（不包括帧头、帧尾等附加信息）
 * @param u8Source      数据来源地址
 * @param u8Dest        数据目标地址
 * @param max_retries   最大重试次数
 * @param timeout_ms    等待响应的超时时间（单位：毫秒）,若为0则不等待响应
 *
 * @return 成功返回 SUCCESS,失败返回 ERROR
 */
int SendReportDatawithResponse(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest, int max_retries, int timeout_ms)
{
    uint8_t *tempbuffer = NULL;
    uint32_t u32tail = SeriverCommandtail;
    int ret = ERROR;
    int retry_count = 0;
    bool send_success = false;

    // 输入参数检查
    if (pData == NULL) 
    {
        return ERROR;
    }

    if (u16datalen == 0 || u16datalen > MAX_FILE_LEN) 
    {
        return ERROR;
    }

    // 计算帧总长度
    size_t headSize = sizeof(INNER_COMMUNICATION_HEAD);
    size_t tailSize = sizeof(INNER_COMMUNICATION_TAIL);
    int frameLength = headSize + u16datalen + sizeof(uint32_t) + tailSize;

    // 分配内存
    tempbuffer = (uint8_t *)malloc(frameLength);
    if (tempbuffer == NULL)
    {
        LOG(LOG_ERROR, "Failed to allocate memory for frame buffer.");
        return ERROR;
    }

    // 初始化结构体
    INNER_CONMUNICATION stInnerCommunication;
    memset(&stInnerCommunication, 0, sizeof(stInnerCommunication));

    // 填充头部信息
    stInnerCommunication.stInnerHead.u16Head = (uint16_t)(INNER_HEAD1 << 8) | INNER_HEAD2;
    stInnerCommunication.stInnerHead.u8Source = u8Source;
    stInnerCommunication.stInnerHead.u8Dest = u8Dest;
    stInnerCommunication.stInnerHead.u16DataLen = u16datalen + sizeof(uint32_t);

    // 拷贝头部到缓冲区
    memcpy(tempbuffer, &stInnerCommunication.stInnerHead, headSize);

    // 拷贝数据到缓冲区
    memcpy(tempbuffer + headSize, pData, u16datalen);

    // 拷贝尾部标识到缓冲区
    memcpy(tempbuffer + headSize + u16datalen, &u32tail, sizeof(uint32_t));

    // 计算 CRC 校验值
    stInnerCommunication.stInnerTail.u16CRC = CRC16_Modbus(tempbuffer + headSize, stInnerCommunication.stInnerHead.u16DataLen);
    stInnerCommunication.stInnerTail.u16tail = INNER_TAIL;

    // 拷贝尾部到缓冲区
    memcpy(tempbuffer + headSize + u16datalen + sizeof(uint32_t), &stInnerCommunication.stInnerTail, tailSize);

    // 发送方向选择
    int SendDirection = u8Source > u8Dest ? g_stDevicelist.ZigBee_up : g_stDevicelist.ZigBee_down;
    
    uint32_t Command = 0;
    memcpy(&Command, pData + 8, sizeof(Command));
    
    if( tempbuffer != NULL && Command != REPORT_STATE && Command != REPORT_FISH_LIMIT_POS)
    {
        LOG(LOG_DEBUG, "SendDirection:%s,data is", SendDirection == g_stDevicelist.ZigBee_up ? "ZigBee_up" : "ZigBee_down");
        LOG_ARRAY(LOG_DEBUG, tempbuffer, frameLength, "%02x");
    }

    // 重传机制
    while (retry_count < max_retries && !send_success) 
    {
        // 发送数据
        bool send_success = false;

        // 检查TCP模式并选择发送方式
        if(g_stTcpConfig.mode != TCP_MODE_NONE)
        {
            // TCP模式：使用TCP发送数据
            pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
            
            if (g_stTcpConfig.connected && g_stTcpConfig.sockfd > 0) {
                ret = tcp_send_data(g_stTcpConfig.sockfd, tempbuffer, frameLength);
                if (ret > 0) {
                    LOG(LOG_DEBUG, "TCP data sent successfully, length: %d", ret);
                    send_success = true;
                } else {
                    LOG(LOG_ERROR, "TCP data send failed");
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    g_stTcpConfig.connected = false;
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                }
            } 
            else 
            {
                // TCP发送失败时,如果配置允许,可以回退到串口发送
                #ifdef TCP_FALLBACK_TO_UART
                LOG(LOG_WARNING, "TCP send failed, falling back to UART");
                ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
                #endif
            }
            
            pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
        }
        else
        {
            // 非TCP模式：使用原来的串口发送
            ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
            if (ret >= 0)
            {
                send_success = true;
            }
            else
            {
                LOG(LOG_ERROR, "UartWrite failed with error code: %d", ret);
            }
        }

        // 如果需要等待应答且设置了超时时间
        if (timeout_ms > 0) 
        {
            // 等待应答
            pthread_mutex_lock(&g_stFrameResponse.mutex);
            g_stFrameResponse.response_received = false;
            // 这里需要根据具体协议设置期望的帧序号
            g_stFrameResponse.expected_frame_seri  = g_u32CommansSeri;
            
            struct timespec timeout;
            clock_gettime(CLOCK_REALTIME, &timeout);
            timeout.tv_sec += timeout_ms / 1000;
            timeout.tv_nsec += (timeout_ms % 1000) * 1000000;
            
            int wait_ret = 0;
            while (!g_stFrameResponse.response_received) 
            {
                wait_ret = pthread_cond_timedwait(&g_stFrameResponse.cond, &g_stFrameResponse.mutex, &timeout);
                if (wait_ret == ETIMEDOUT) 
                {
                    LOG(LOG_WARNING, "Response timeout (retry %d/%d)", retry_count + 1, max_retries);
                    break;
                } 
                else if (wait_ret != 0) 
                {
                    LOG(LOG_ERROR, "Wait response failed (err=%d)", wait_ret);
                    break;
                }
            }
            
            if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0) 
            {
                send_success = true;
            }
            pthread_mutex_unlock(&g_stFrameResponse.mutex);
        }
        else 
        {
            // 不需要等待应答,直接认为发送成功
            send_success = true;
        }
        
        if (!send_success) 
        {
            retry_count++;
            mSleep(200); // 重试前等待200ms
        }
    }

    // 释放内存
    free(tempbuffer);
    tempbuffer = NULL;
    
    return send_success ? SUCCESS : ERROR;
}





int SendSubdeviceConfig_inner(uint8_t subDeviceType, const char* filename, uint32_t command_seri)
{
    uint32_t commandtail = SeriverCommandtail   ;
    if (filename == NULL) 
    {
        LOG(LOG_ERROR, "Invalid filename");
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_OPEN_ERROR, FILE_OPEN_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return ERROR;
    }

    int bytesend = 0;
    int SendframeCount = 0;
    uint8_t *pSendbuffer = NULL;
    uint8_t *fileDataBuffer = NULL;

    int fd = open(filename, O_RDONLY);
    if (fd < 0) 
    {
        LOG(LOG_ERROR, "Failed to open file: %s", filename);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_OPEN_ERROR, FILE_OPEN_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return ERROR;
    }

    off_t file_size = lseek(fd, 0, SEEK_END);
    if (file_size < 0) 
    {
        LOG(LOG_ERROR, "Failed to get file size");
        close(fd);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_READ_ERROR, FILE_READ_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return ERROR;
    }
    lseek(fd, 0, SEEK_SET);

    fileDataBuffer = malloc(file_size);
    if (!fileDataBuffer) 
    {
        LOG(LOG_ERROR, "Failed to malloc file buffer");
        close(fd);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return ERROR;
    }

    ssize_t bytes_read = read(fd, fileDataBuffer, file_size);
    close(fd);
    if (bytes_read != file_size) 
    {
        LOG(LOG_ERROR, "Failed to read file");
        free(fileDataBuffer);
        SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_READ_ERROR, FILE_READ_ERROR, SD_DRIVE_ID, SD_RTU_ID);
        return ERROR;
    }

    uint16_t totalFrameCount = ceil_func(file_size / MAX_SINGLE_FRAME_SIZE);

    while (1) 
    {
        if (bytesend >= file_size) 
        {
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, NO_ERROR, NO_ERROR, subDeviceType, subDeviceType - 1);
            break;
        }

        ReportSubDeviceConfig_Inner stSubDeviceConfig;
        memset(&stSubDeviceConfig, 0, sizeof(ReportSubDeviceConfig_Inner));

        stSubDeviceConfig.stCommandHead.u32CommandSeri = command_seri;
        stSubDeviceConfig.stCommandHead.u32Command = REPORT_SUB_DEVICE_CONFIG_INNER;
        memcpy(&stSubDeviceConfig.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        stSubDeviceConfig.stConfigBody.u16FileLen = file_size;
        stSubDeviceConfig.stConfigBody.u8SubDevice = subDeviceType;
        stSubDeviceConfig.stConfigBody.u16TotalFrameCount = totalFrameCount;
        stSubDeviceConfig.stConfigBody.u16CurrentFrameSeri = SendframeCount;
        stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen = (MAX_SINGLE_FRAME_SIZE >file_size - bytesend)? file_size - bytesend : MAX_SINGLE_FRAME_SIZE;

        uint32_t command_len = sizeof(SeriverCommandHead) + sizeof(ReportSubDeviceConfigbody_inner) +
                               stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen + sizeof(commandtail);
        stSubDeviceConfig.stCommandHead.u32CommandLen = command_len;

        uint8_t* frameData = malloc(command_len - sizeof(commandtail));
        if (!frameData) 
        {
            LOG(LOG_ERROR, "Failed to malloc frame data");
            free(fileDataBuffer);
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            return ERROR;
        }
        memcpy(frameData, fileDataBuffer + bytesend, stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen);

        pSendbuffer = malloc(command_len - sizeof(commandtail));
        if (!pSendbuffer) 
        {
            LOG(LOG_ERROR, "Failed to malloc send buffer");
            free(frameData);
            free(fileDataBuffer);
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            return ERROR;
        }

        uint8_t* ptr = pSendbuffer;
        memcpy(ptr, &stSubDeviceConfig.stCommandHead, sizeof(SeriverCommandHead));
        ptr += sizeof(SeriverCommandHead);
        memcpy(ptr, &stSubDeviceConfig.stConfigBody, sizeof(ReportSubDeviceConfigbody_inner));
        ptr += sizeof(ReportSubDeviceConfigbody_inner);
        memcpy(ptr, frameData, stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen);
  
        LOG(LOG_DEBUG, "SendSubdeviceConfig_inner datalen is %d",command_len);
        

        int retry_count = 0;
        bool send_success = false;
        
        while (retry_count < 3 && !send_success) 
        {
            // 发送当前帧
            #ifdef DRIVE_DEVICE
            SendDataToDes(pSendbuffer, command_len - sizeof(commandtail), SD_DRIVE_ID, SD_RTU_ID);
            #elif defined(CAR_DEVICE)
            SendDataToDes(pSendbuffer, command_len - sizeof(commandtail), SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
            SendDataToDes(pSendbuffer, command_len - sizeof(commandtail), SD_FISH_ID, SD_CAR_ID);
            #endif

            // 等待上一级响应
            pthread_mutex_lock(&g_stFrameResponse.mutex);
            g_stFrameResponse.response_received = false;
            g_stFrameResponse.expected_frame_seri = SendframeCount;  // 期望当前帧的响应
            g_stFrameResponse.response_result = -1;                  // 初始化为失败

            // 设置超时时间（1秒）
            struct timespec timeout;
            clock_gettime(CLOCK_REALTIME, &timeout);
            timeout.tv_sec += MAX_RESEND_TIMEOUT_TIME;

            int wait_ret = 0;
            while (!g_stFrameResponse.response_received) 
            {
                wait_ret = pthread_cond_timedwait(&g_stFrameResponse.cond, &g_stFrameResponse.mutex, &timeout);
                if (wait_ret == ETIMEDOUT) 
                {
                    // 超时：记录日志,准备重试
                    LOG(LOG_WARNING, "Frame %d timeout (retry %d/3)", SendframeCount, retry_count + 1);
                    retry_count++;
                    break;  // 跳出等待循环,准备重发
                } 
                else if (wait_ret != 0) 
                {
                    // 其他错误：不重试,直接失败
                    LOG(LOG_ERROR, "Wait response failed (err=%d), frame %d", wait_ret, SendframeCount);
                    retry_count = 3;  // 强制退出重试循环
                    break;
                }
            }

            // 检查响应结果
            if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0) 
            {
                // 响应成功
                send_success = true;
            }
            pthread_mutex_unlock(&g_stFrameResponse.mutex);

            // 重试前短暂延时（避免频繁发送）
            if (!send_success && retry_count < 3) 
            {
                mSleep(200);  // 200ms间隔后重试
            }
        }

        // 检查最终发送结果
        if (!send_success) 
        {
            // 三次重试都失败
            LOG(LOG_ERROR, "Frame %d failed after 3 retries", SendframeCount);
            free(frameData);
            free(pSendbuffer);
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, RESPONSE_TIMEOUT, RESPONSE_TIMEOUT, subDeviceType, subDeviceType - 1);
            return ERROR;
        }

        // 响应成功,继续发送下一帧
        SendframeCount++;
        bytesend += stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen;

        free(frameData);
        free(pSendbuffer);
    }
    return SUCCESS;
}

int SendSetSubdeviceConfig_inner(uint8_t command_seri,uint8_t subDeviceType, uint16_t file_size, uint8_t * pfiledata)
{
    
    int bytesend = 0;
    int SendframeCount = 0;
    uint32_t commandtail = SeriverCommandtail;

    uint16_t totalFrameCount = ceil_func(file_size / MAX_SINGLE_FRAME_SIZE);

    while (1) 
    {
        if (bytesend >= file_size) 
        {
            SendExecutionResult(SET_SUB_DEVICE_CONFIG, command_seri, NO_ERROR, NO_ERROR, SD_RTU_ID,SD_WEB_ID);
            break;
        }

        SetSubDeviceConfig_Inner stSubDeviceConfig;
        memset(&stSubDeviceConfig, 0, sizeof(SetSubDeviceConfig_Inner));

        stSubDeviceConfig.stCommandHead.u32CommandSeri = command_seri;
        stSubDeviceConfig.stCommandHead.u32Command = INNER_SET_SUB_DEVICE_CONFIG;
        memcpy(&stSubDeviceConfig.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        stSubDeviceConfig.stConfigBody.u16FileLen = file_size;
        stSubDeviceConfig.stConfigBody.u8SubDevice = subDeviceType;
        stSubDeviceConfig.stConfigBody.u16TotalFrameCount = totalFrameCount;
        stSubDeviceConfig.stConfigBody.u16CurrentFrameSeri = SendframeCount;
        stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen = (MAX_SINGLE_FRAME_SIZE >file_size - bytesend)? file_size - bytesend : MAX_SINGLE_FRAME_SIZE;

        uint32_t command_len = sizeof(SeriverCommandHead) + sizeof(SetSubDeviceConfig_Inner) + stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen + 4;
        stSubDeviceConfig.stCommandHead.u32CommandLen = command_len;

        uint8_t* frameData = malloc(stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen);
        if (!frameData) 
        {
            LOG(LOG_ERROR, "Failed to malloc frame data");
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            return ERROR;
        }
        memcpy(frameData, pfiledata + bytesend, stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen);
        uint8_t *pSendbuffer = malloc(command_len);
        if (!pSendbuffer) 
        {
            LOG(LOG_ERROR, "Failed to malloc send buffer");
            free(frameData);
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
            return ERROR;
        }


        uint8_t* ptr = pSendbuffer;
        memcpy(ptr, &stSubDeviceConfig.stCommandHead, sizeof(SeriverCommandHead));
        ptr += sizeof(SeriverCommandHead);
        memcpy(ptr, &stSubDeviceConfig.stConfigBody, sizeof(SetSubDeviceConfig_body_Inner));
        ptr += sizeof(SetSubDeviceConfig_body_Inner);
        memcpy(ptr, frameData, stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen);
        ptr += stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen;
        memcpy(ptr,&commandtail,sizeof(commandtail));

        int retry_count = 0;
        bool send_success = false;
        
        while (retry_count < 3 && !send_success) 
        {
            // 发送当前帧
            #ifdef RTU_DEVICE
            SendDataToDes(pSendbuffer, command_len, SD_RTU_ID, SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)
            SendDataToDes(pSendbuffer, command_len, SD_DRIVE_ID, SD_CAR_ID);
            #elif defined(CAR_DEVICE)
            SendDataToDes(pSendbuffer, command_len, SD_CAR_ID, SD_FISH_ID);
            #endif

            // 等待下一级响应
            pthread_mutex_lock(&g_stFrameResponse.mutex);
            g_stFrameResponse.response_received = false;
            g_stFrameResponse.expected_frame_seri = SendframeCount;  // 期望当前帧的响应
            g_stFrameResponse.response_result = -1;                  // 初始化为失败

            // 设置超时时间（1秒）
            struct timespec timeout;
            clock_gettime(CLOCK_REALTIME, &timeout);
            if(stSubDeviceConfig.stConfigBody.u8SubDevice == SD_FISH_ID)
            {
                timeout.tv_sec += (MAX_RESEND_TIMEOUT_TIME * 2);
            }
            else
            {
                timeout.tv_sec += MAX_RESEND_TIMEOUT_TIME;
            }
            

            int wait_ret = 0;
            while (!g_stFrameResponse.response_received) 
            {
                wait_ret = pthread_cond_timedwait(&g_stFrameResponse.cond, &g_stFrameResponse.mutex, &timeout);
                if (wait_ret == ETIMEDOUT) 
                {
                    // 超时：记录日志,准备重试
                    LOG(LOG_WARNING, "Frame %d timeout (retry %d/3)", SendframeCount, retry_count + 1);
                    retry_count++;
                    break;  // 跳出等待循环,准备重发
                } 
                else if (wait_ret != 0) 
                {
                    // 其他错误：不重试,直接失败
                    LOG(LOG_ERROR, "Wait response failed (err=%d), frame %d", wait_ret, SendframeCount);
                    retry_count = 3;  // 强制退出重试循环
                    break;
                }
            }

            // 检查响应结果
            if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0) 
            {
                // 响应成功
                send_success = true;
            }
            pthread_mutex_unlock(&g_stFrameResponse.mutex);

            // 重试前短暂延时（避免频繁发送）
            if (!send_success && retry_count < 3) 
            {
                mSleep(200);  // 200ms间隔后重试
            }
        }

        // 检查最终发送结果
        if (!send_success) 
        {
            // 三次重试都失败
            LOG(LOG_ERROR, "Frame %d failed after 3 retries", SendframeCount);
            free(frameData);
            free(pSendbuffer);
            SendExecutionResult(GET_SUB_DEVICE_CONFIG, command_seri, RESPONSE_TIMEOUT, RESPONSE_TIMEOUT, subDeviceType, subDeviceType - 1);
            return ERROR;
        }

        // 响应成功,继续发送下一帧
        SendframeCount++;
        bytesend += stSubDeviceConfig.stConfigBody.u16CurrentFrameDataLen;

        free(frameData);
        free(pSendbuffer);
    }
    return SUCCESS;

}






















/**
 * @brief 处理主机之间接收到的Zigbee数据
 * 
 * 该函数从KFIFO队列中读取数据,并根据内部通信协议进行处理
 * 它首先检查KFIFO队列中的数据长度是否足够,然后尝试找到帧头
 * 如果帧头有效,它会读取帧头信息,并根据帧头中的数据长度读取相应数量的数据
 * 
 * @param pData KFIFO队列的标识符,用于指定待处理的数据队列
 * @return int 函数执行结果,ERROR表示执行失败,其他值表示执行成功
 */
int Zigbee_Down_RecDataProc_InnerCmuc(KFIFO_ID pData) ////下级ZIGBEE发来的数据处理
{
    int up_downflag = 0;                // 上行或下行标志,用于指示数据是上行还是下行   source < dest为下行,source >  dest为上行
    int ret = ERROR;                    // 初始化返回值为错误,表示未成功处理数据
    bool bheadFlag = false;             // 帧头标志,用于指示是否找到有效的帧头
    uint16_t u16Datalen = 0;            // 数据长度,根据帧头信息获取
    uint8_t tempbuffer[MAX_INNER_FRAME_SIZE] = {0};     // 临时缓冲区,用于存储从KFIFO队列中读取的数据
    INNER_CONMUNICATION stInnerCommunication; // 内部通信结构体,用于解析接收到的数据

    // 检查KFIFO队列中的数据长度是否足够读取内部通信协议头
    u16Datalen = kfifo_len(pData);
   // kfifo_preview(pData, tempbuffer, u16Datalen);
    //LOG(LOG_DEBUG, "Zigbee_Down_RecDataProc_InnerCmuc: u16Datalen = %d", u16Datalen);
    //LOG_ARRAY(LOG_DEBUG, tempbuffer, u16Datalen, "%02x");
    if(u16Datalen < sizeof(INNER_COMMUNICATION_HEAD))
    {
        return ret; // 如果数据长度不足,返回错误
    }
    if(u16Datalen > MAX_INNER_FRAME_SIZE)
    {
        LOG(LOG_DEBUG, "Zigbee_Down_RecDataProc_InnerCmuc: u16Datalen is %d > %d",u16Datalen,MAX_INNER_FRAME_SIZE);
        kfifo_clear(pData);
        return ret;
    }
    // 尝试在KFIFO队列中找到帧头
    bheadFlag = uartFindFrameHead(pData, INNER_HEAD2, INNER_HEAD1);
    if (!bheadFlag)
    {
        return ret; // 如果未找到有效的帧头,返回错误
    }
    u16Datalen = kfifo_len(pData);
    if(u16Datalen < sizeof(INNER_COMMUNICATION_HEAD))
    {
        return ERROR;
    }
    
    // 预览帧头
    kfifo_preview(pData, tempbuffer, sizeof(INNER_COMMUNICATION_HEAD));
    memcpy(&stInnerCommunication.stInnerHead, tempbuffer, sizeof(INNER_COMMUNICATION_HEAD));
    if(stInnerCommunication.stInnerHead.u8Source > SD_FISH_ID || stInnerCommunication.stInnerHead.u8Dest > SD_FISH_ID || 
    stInnerCommunication.stInnerHead.u8Source < SD_WEB_ID || stInnerCommunication.stInnerHead.u8Dest < SD_WEB_ID)
    {
        kfifo_get(pData, tempbuffer, 2);
        LOG(LOG_ERROR, "Zigbee_Down_RecDataProc_InnerCmuc: u8Source = %d, u8Dest = %d", stInnerCommunication.stInnerHead.u8Source, stInnerCommunication.stInnerHead.u8Dest);
        return ERROR;
    }

    uint16_t u16ContextLen = stInnerCommunication.stInnerHead.u16DataLen; // 获取帧头中的数据长度
    uint16_t frame_len  = sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen + sizeof(INNER_COMMUNICATION_TAIL);
    if (frame_len > MAX_INNER_FRAME_SIZE ||  u16ContextLen > MAX_INNER_FRAME_SIZE || u16ContextLen < sizeof(SeriverCommandHead))
    {
        kfifo_clear(pData);
        LOG(LOG_ERROR,"Zigbee_down_rec frame_len 0x%x is lager than %d,data error,cleared",frame_len,MAX_INNER_FRAME_SIZE);
    }


    // 根据帧头中的数据长度,从KFIFO队列中读取完整数内容到临时缓冲区
    
    //读取完整的帧数据,从aa bb 到ee ff
    u16Datalen = kfifo_len(pData);
    if(u16Datalen < frame_len)
    {
        return ERROR;
    }
    if(frame_len > sizeof(tempbuffer))
    {
        kfifo_clear(pData);
        return ERROR;
    }
    
    kfifo_get(pData, tempbuffer, frame_len);

    //LOG(LOG_DEBUG,"kfifo get Datalen:%04x,frame_len len is %04x,Zigbee_rec need proc data is",u16Datalen,frame_len);
    //LOG_ARRAY(LOG_DEBUG,tempbuffer,frame_len,"%02x");
    
    uint16_t u16GenerateCRC = CRC16_Modbus(tempbuffer + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen );
    uint16_t u16RecCRC = 0;
    memcpy(&u16RecCRC, tempbuffer + sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen,2);
    if(u16GenerateCRC != u16RecCRC )
    {
        LOG(LOG_ERROR,"Zigbee_DOWN rec CRC error,Genarate CRC is %04x,CRC is %04x",u16GenerateCRC,u16RecCRC);
        //LOG_ARRAY(LOG_DEBUG, ptempbuffer, u16ContextLen, "%02x");
        kfifo_clear(pData);
        
        return ERROR;
    }
    uint8_t  * pContextData = malloc(u16ContextLen);
    if (pContextData == NULL)
    {
        LOG(LOG_ERROR, "Zigbee_rec malloc error");
        return ERROR;
    }
    memcpy(pContextData, tempbuffer + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen);
    
    SeriverCommandHead stCommandHead;
    memcpy(&stCommandHead, pContextData, sizeof(SeriverCommandHead));
    if(stCommandHead.u32Command == INNER_SET_SUB_DEVICE_CONFIG)
    {
        SetSubDeviceConfig_Inner stSetSubDeviceConfig;
        memcpy(&stSetSubDeviceConfig,pContextData + sizeof(SeriverCommandHead),sizeof(SetSubDeviceConfig_Inner));

        Receive_Response_inner stReceive_Response;
        memset(&stReceive_Response,0,sizeof(Receive_Response_inner));
        stReceive_Response.u32RecCommand = stCommandHead.u32Command;
        stReceive_Response.u8Result = (u16GenerateCRC == u16RecCRC) ? SUCCESS: ERROR;
        //LOG(LOG_DEBUG," u16GenarateCRC = %04x, u16RecCRC = %04x",u16GenerateCRC,u16RecCRC);    
        stReceive_Response.u16RecSeri = stSetSubDeviceConfig.stConfigBody.u16CurrentFrameSeri;
        stReceive_Response.u8Source = stSetSubDeviceConfig.stConfigBody.u8SubDevice;        //要设置的子设备类型
        stReceive_Response.u8Dest = SD_RTU_ID;
        #ifdef DRIVE_DEVICE
        if(stReceive_Response.u8Source == SD_DRIVE_ID)
        {
            SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
        }
        #elif defined(CAR_DEVICE)
        if(stReceive_Response.u8Source == SD_CAR_ID)
        {
            SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
        }
        #elif defined(FISH_DEVICE)
        if(stReceive_Response.u8Source == SD_FISH_ID)
        {
            SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
        }
        #endif
        
    
    }



    // 判断数据是上行还是下行,设备源 > 设备目标为上行
    up_downflag = stInnerCommunication.stInnerHead.u8Source > stInnerCommunication.stInnerHead.u8Dest ? UP_FRAME : DOWN_FRAME;
    
    if(up_downflag == DOWN_FRAME)
    {
        ret = RecCommandProc(pContextData , u16ContextLen - sizeof(SeriverCommandTail));  //处理下行指令
    }
    else if(up_downflag == UP_FRAME)
    {
        //LOG(LOG_DEBUG,"DEAL UP_FRAME");
        ret = RecReportProc(pContextData , u16ContextLen); //处理上行数据
    }

    free(pContextData);

    return ret; // 返回处理结果
}





int Zigbee_Up_RecDataProc_InnerCmuc(KFIFO_ID pData)
{
    int up_downflag = 0;
    int ret = ERROR;
    bool bheadFlag = false;
    uint16_t u16Datalen = 0;
    uint8_t *ptempbuffer = NULL;
    uint8_t *pContextData = NULL;
    INNER_CONMUNICATION stInnerCommunication;
    
    // 参数检查
    if (!pData) {
        LOG(LOG_ERROR, "Zigbee_Up_RecDataProc_InnerCmuc: NULL pointer");
        return ERROR;
    }
    
    // 获取数据长度
    u16Datalen = kfifo_len(pData);
    
    // 检查最小长度
    if (u16Datalen < sizeof(INNER_COMMUNICATION_HEAD)) {
        //LOG(LOG_DEBUG, "Zigbee_rec: insufficient data %d < %zu", u16Datalen, sizeof(INNER_COMMUNICATION_HEAD));
        return ERROR;
    }
    
    // 查找帧头
    bheadFlag = uartFindFrameHead(pData, INNER_HEAD2, INNER_HEAD1);
    if (!bheadFlag) 
    {
        //LOG(LOG_DEBUG, "Zigbee_rec: frame head not found");
        return ERROR;
    }
    
    // 再次获取数据长度
    u16Datalen = kfifo_len(pData);
    if (u16Datalen < sizeof(INNER_COMMUNICATION_HEAD)) {
        LOG(LOG_ERROR, "Zigbee_rec: data loss after finding head");
        return ERROR;
    }
    
    // 预览帧头
    uint8_t head_buffer[sizeof(INNER_COMMUNICATION_HEAD)];
    if (kfifo_preview(pData, head_buffer, sizeof(INNER_COMMUNICATION_HEAD)) != sizeof(INNER_COMMUNICATION_HEAD)) {
        LOG(LOG_ERROR, "Zigbee_rec: failed to preview head");
        return ERROR;
    }
    
    memcpy(&stInnerCommunication.stInnerHead, head_buffer, sizeof(INNER_COMMUNICATION_HEAD));
    
    // 验证源地址和目的地址
    if (stInnerCommunication.stInnerHead.u8Source > SD_FISH_ID || 
        stInnerCommunication.stInnerHead.u8Dest > SD_FISH_ID || 
        stInnerCommunication.stInnerHead.u8Source < SD_WEB_ID || 
        stInnerCommunication.stInnerHead.u8Dest < SD_WEB_ID) {
        LOG(LOG_ERROR, "Zigbee_rec: invalid addresses source=%d, dest=%d", 
            stInnerCommunication.stInnerHead.u8Source, 
            stInnerCommunication.stInnerHead.u8Dest);
        uint8_t discard;
        kfifo_get(pData, &discard, 1); // 丢弃1字节
        return ERROR;
    }
    
    // 计算完整帧长度
    uint16_t u16ContextLen = stInnerCommunication.stInnerHead.u16DataLen;
    uint16_t frame_len = sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen + sizeof(INNER_COMMUNICATION_TAIL);
    
    // 验证帧长度
    if (frame_len > MAX_INNER_FRAME_SIZE) {
        LOG(LOG_ERROR, "Zigbee_rec: frame too long %u > %u", frame_len, MAX_INNER_FRAME_SIZE);
        kfifo_clear(pData);
        free(ptempbuffer);
        free(pContextData);
        return ERROR;
    }
    
    if (u16ContextLen > 4096 || u16ContextLen < sizeof(SeriverCommandHead)) {
        LOG(LOG_ERROR, "Zigbee_rec: invalid context length %u", u16ContextLen);
        kfifo_clear(pData);
        return ERROR;
    }
    
    // 检查FIFO中是否有足够的完整帧数据
    uint16_t u16fifolen = kfifo_len(pData);
    if (u16fifolen < frame_len) {
        //LOG(LOG_DEBUG, "Zigbee_rec: incomplete frame %u < %u", u16fifolen, frame_len);
        return ERROR;
    }
    
    // 分配内存存储完整帧
    ptempbuffer = malloc(frame_len);
    if (!ptempbuffer) {
        LOG(LOG_ERROR, "Zigbee_rec: malloc failed for frame buffer");
        return ERROR;
    }
    
    // 分配内存存储上下文数据
    pContextData = malloc(u16ContextLen);
    if (!pContextData) {
        LOG(LOG_ERROR, "Zigbee_rec: malloc failed for context buffer");
        free(ptempbuffer);
        return ERROR;
    }
    
    // 读取完整帧数据
    if (kfifo_get(pData, ptempbuffer, frame_len) != frame_len) {
        LOG(LOG_ERROR, "Zigbee_rec: failed to get full frame");
        free(ptempbuffer);
        free(pContextData);
        return ERROR;
    }
    
    LOG(LOG_DEBUG, "Zigbee_rec: processing frame length %u", frame_len);
    LOG_ARRAY(LOG_DEBUG, ptempbuffer, frame_len, "%02x");
    
    // 计算并验证CRC
    uint16_t u16GenerateCRC = CRC16_Modbus(ptempbuffer + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen);
    uint16_t u16RecCRC = 0;
    memcpy(&u16RecCRC, ptempbuffer + sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen, sizeof(u16RecCRC));
    
    if (u16GenerateCRC != u16RecCRC) {
        LOG(LOG_ERROR, "Zigbee_rec: CRC error, generate=%04x, received=%04x", u16GenerateCRC, u16RecCRC);
        free(ptempbuffer);
        free(pContextData);
        return ERROR;
    }
    
    // 时间处理逻辑
    time_t local_time;
    time_t recv_time;
    struct tm recv_tm = {0};
    const int TIME_THRESHOLD = 1;
    BCD_TIME stbcd_time;
    
    memcpy(&stbcd_time, &stInnerCommunication.stInnerHead.stBcdTime, sizeof(BCD_TIME));
    
    recv_tm.tm_year = (stbcd_time.u8Year >> 4) * 10 + (stbcd_time.u8Year & 0x0F) + 100;
    recv_tm.tm_mon = (stbcd_time.u8Month >> 4) * 10 + (stbcd_time.u8Month & 0x0F) - 1;
    recv_tm.tm_mday = (stbcd_time.u8Day >> 4) * 10 + (stbcd_time.u8Day & 0x0F);
    recv_tm.tm_hour = (stbcd_time.u8Hour >> 4) * 10 + (stbcd_time.u8Hour & 0x0F);
    recv_tm.tm_min = (stbcd_time.u8Minutes >> 4) * 10 + (stbcd_time.u8Minutes & 0x0F);
    recv_tm.tm_sec = (stbcd_time.u8Second >> 4) * 10 + (stbcd_time.u8Second & 0x0F);

    /* 帧内 BCD 时间是"本地时间"(get_bcd_time 取的 localtime)，必须用 mktime 按本地时区换算；
       原来用 timegm 当成 UTC 解释，在东八区会固定差 28800 秒（日志 diff=28800）。
       本机时区由 main() 里 setenv("TZ","CST-8") 保证。 */
    recv_time = mktime(&recv_tm);
    if (recv_time == (time_t)-1) {
        LOG(LOG_ERROR, "Zigbee_rec: invalid received time, conversion failed");
    } else {
        local_time = time(NULL);
        int time_diff = abs((int)(local_time - recv_time));
        
        LOG(LOG_DEBUG, "Zigbee_rec: local=%lld, received=%lld, diff=%d seconds", 
            (long long)local_time, (long long)recv_time, time_diff);
        
        if (time_diff > TIME_THRESHOLD) {
            if (SUCCESS != set_system_time(&stbcd_time)) {
                LOG(LOG_ERROR, "Zigbee_rec: set system time failed");
            } else {
                LOG(LOG_INFO, "Zigbee_rec: system time updated (diff: %d seconds)", time_diff);
            }
        } else {
            LOG(LOG_DEBUG, "Zigbee_rec: time diff %d <= %d, no update", time_diff, TIME_THRESHOLD);
        }
    }
    
    // 复制上下文数据
    memcpy(pContextData, ptempbuffer + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen);
    
    // 处理特定命令
    SeriverCommandHead stCommandHead;
    memcpy(&stCommandHead, pContextData, sizeof(SeriverCommandHead));
    
    if (stCommandHead.u32Command == INNER_SET_SUB_DEVICE_CONFIG) {
        SetSubDeviceConfig_Inner stSetSubDeviceConfig;
        if (u16ContextLen >= sizeof(SeriverCommandHead) + sizeof(SetSubDeviceConfig_Inner)) {
            memcpy(&stSetSubDeviceConfig, pContextData + sizeof(SeriverCommandHead), sizeof(SetSubDeviceConfig_Inner));
            
            Receive_Response_inner stReceive_Response;
            memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
            stReceive_Response.u32RecCommand = stCommandHead.u32Command;
            stReceive_Response.u8Result = SUCCESS; // CRC已验证通过
            stReceive_Response.u16RecSeri = stSetSubDeviceConfig.stConfigBody.u16CurrentFrameSeri;
            stReceive_Response.u8Source = stSetSubDeviceConfig.stConfigBody.u8SubDevice;
            stReceive_Response.u8Dest = SD_RTU_ID;
            
            // 根据设备类型发送响应
            #ifdef DRIVE_DEVICE
            if (stReceive_Response.u8Source == SD_DRIVE_ID) {
                SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
            }
            #elif defined(CAR_DEVICE)
            if (stReceive_Response.u8Source == SD_CAR_ID) {
                SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
            }
            #elif defined(FISH_DEVICE)
            if (stReceive_Response.u8Source == SD_FISH_ID) {
                SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
            }
            #endif
        } else {
            LOG(LOG_ERROR, "Zigbee_rec: insufficient data for SetSubDeviceConfig");
        }
    }
    
    // 判断上行/下行并处理
    up_downflag = stInnerCommunication.stInnerHead.u8Source > stInnerCommunication.stInnerHead.u8Dest ? UP_FRAME : DOWN_FRAME;
    
    if (up_downflag == DOWN_FRAME) {
        ret = RecCommandProc(pContextData, u16ContextLen - sizeof(SeriverCommandTail));
    } else if (up_downflag == UP_FRAME) {
        ret = RecReportProc(pContextData, u16ContextLen);
    } else {
        LOG(LOG_ERROR, "Zigbee_rec: invalid frame direction");
        ret = ERROR;
    }
    
    // 清理内存
    free(ptempbuffer);
    free(pContextData);
    
    return ret;
}





//上行数据处理  

int RecReportProc(uint8_t *pData,uint16_t dwLength)
{
	int ret = 0;
	uint8_t aStation[12];
	uint32_t u32CommandCode;
    uint32_t paraStartdiff ;
    
    SeriverCommandHead stCommandHead;
    CommandProcParam stCommandPara;

    memset(&stCommandPara,0,sizeof(CommandProcParam));
    memcpy(&stCommandHead.u32CommandSeri,pData,sizeof(SeriverCommandHead) );
    u32CommandCode = stCommandHead.u32Command;//swap_u32(stCommandHead.u32Command);
    
    if(u32CommandCode == REPORT_RESULT)
    {
        ReportResult stReportResult;
        memset(&stReportResult, 0, sizeof(ReportResult));
        
        LOG(LOG_DEBUG, "RecReportProc  REPORT_RESULT datalen is %04x, data is", dwLength);
        LOG_ARRAY(LOG_DEBUG, pData, dwLength, "%02x");
        
        // 验证数据长度是否足够避免缓冲区溢出
        if(dwLength < sizeof(ReportResult))
        {
            LOG(LOG_ERROR, "Invalid data length for ReportResult: expected %zu, got %lu", 
                sizeof(ReportResult), (unsigned long)dwLength);
            return ERROR; // 或其他适当的错误码
        }
        
        memcpy(&stReportResult, pData, sizeof(ReportResult));
        
        if(stReportResult.u32ExeCommmand == UPDATE_SOFTWARE)
        {
            if(stReportResult.u8Result != SUCCESS || stReportResult.u16ResultDetail == UPDATE_SUCCESS)
            {
                g_upgradeState.is_upgrading = false;
                g_passbyState.is_upgrading = false;
            }
            
        }
        
    #ifdef RTU_DEVICE
        {
            SendWeb_ICD_Data(UP_EXPAND_CODE, pData, dwLength -4 , SD_RTU_ID, SD_WEB_ID);
        }
    #elif defined(DRIVE_DEVICE)
        SendDataToDes(pData, dwLength -4, SD_DRIVE_ID, SD_RTU_ID);
    #elif defined(CAR_DEVICE)  
        // 小车收到此信息后上报给控制主机
        SendDataToDes(pData, dwLength - 4, SD_CAR_ID, SD_DRIVE_ID);
    #elif defined(FISH_DEVICE)  
        // 铅鱼主机上报此信息,不会接收到此信息
    #endif
        return SUCCESS;
    }
    //LOG(LOG_DEBUG,"RecReportProc DATA is ");
    //LOG_ARRAY(LOG_DEBUG,pData,dwLength,"%02x");
	if( 0 != memcmp(stCommandHead.au8StationID,g_aStationID,sizeof(aStation)))//站码不匹配,返回错误
	{
        LOG(LOG_ERROR,"Seriver send StationID is not equal to tyls.conf StationID,Seriver send StationID is");
        LOG_ARRAY(LOG_ERROR,stCommandHead.au8StationID,12,"%02x");
		return ERROR;
	}



    uint16_t u16GenarateCRC = 0XFFFF;
    uint16_t u16RecCRC = 0;
    memcpy(&u16RecCRC, pData + dwLength - sizeof(INNER_COMMUNICATION_TAIL),sizeof(u16RecCRC));
    Receive_Response_inner stReceive_Response;
    memset(&stReceive_Response,0,sizeof(Receive_Response_inner));
    stReceive_Response.u32RecCommand = stCommandHead.u32Command;
    stReceive_Response.u8Result = (u16GenarateCRC == u16RecCRC) ? SUCCESS: ERROR;
    if(ERROR == stReceive_Response.u8Result)
    {
        LOG(LOG_ERROR," u16GenarateCRC = %04x, u16RecCRC = %04x,Miss match",u16GenarateCRC,u16RecCRC);
    }
    

    //LOG(LOG_DEBUG," Recevie RecReportProc is COMMAND CODE :%x  data length:%d", u32CommandCode, dwLength); //! 输出数据的类型和数据的长度
    paraStartdiff = sizeof(SeriverCommandHead);
    
    dwLength = dwLength  - sizeof(SeriverCommandTail);
    switch (u32CommandCode)
    {
        case REPORT_TRADITIONAL_ROTATOR_DATA_INNER:
            LOG(LOG_DEBUG, "CMD_REPORT_TRADITIONAL_ROTATOR_DATA_INNER");
            #ifdef CAR_DEVICE
                SendDataToDes(pData, dwLength, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)
                {
                    static uint32_t last_rotator_count = 0;
                    
                    Traditional_Rotator_data stRotator_Data;
                    memcpy(&stRotator_Data, pData, sizeof(Traditional_Rotator_data));
                    ret = Handle_Traditional_Rotator_data_Receive(stRotator_Data, &g_stRotatorManager_Receive);
                    
                    uint32_t current_count = stRotator_Data.u32Rotator_value;
                    uint64_t current_time_ms = getCurrentTimeMs();
                    int8_t direction = get_vertical_motion_direction();
                    
                    // ========== 新增：更新全局最后接收时间 ==========
                    g_measureCtx.last_rotator_data_time_ms = current_time_ms;
                    
                    // 记录方向变化
                    
                    // 下降时：计数值增加 → 入水
                    if (direction == 1 && current_count > last_rotator_count) {
                        if (g_stDIStatusFlag.u8UP_WaterSurface_flag == 0) {
                            LOG(LOG_DEBUG, "Rotator count increased while descending (%u -> %u) -> water entered",
                                last_rotator_count, current_count);
                            g_stDIStatusFlag.u8UP_WaterSurface_flag = 1;
                            g_stFishWaterStatus.u8Up_surface_status = 1;
                            reportFishSurfacesStatus(g_stFishWaterStatus);
                        }
                    }
                    // 上升时：计数值无增加且超时 → 出水（超时检测放在状态机中,此处仅记录）
                    else if (direction == -1) {
                        // 可选：如果上升且计数值不变,可以立即清除？但更安全的方式是在状态机中超时处理
                        // 这里不做立即清除,留给状态机判断
                    }
                    
                    last_rotator_count = current_count;
                }
            #endif
            break;


        case SICHUAN_MEA_POINT_INNER:   //四川规约：单测点结果(RTU 实时上报 V 帧)
        {
            #if defined(RTU_DEVICE)
            {
                if (dwLength >= sizeof(SICHUAN_MEA_POINT_PKT))
                {
                    SICHUAN_MEA_POINT_PKT *pIn = (SICHUAN_MEA_POINT_PKT *)pData;
                    SichuanAmsOnPoint(&pIn->point);
                }
                else
                {
                    LOG(LOG_ERROR, "SICHUAN_MEA_POINT 帧过短(%u < %u)，丢弃",
                        (unsigned)dwLength, (unsigned)sizeof(SICHUAN_MEA_POINT_PKT));
                }
            }
            #endif
            break;
        }

        case SICHUAN_MEA_DONE_INNER:    //四川规约：测流结束(RTU 汇总上报 VTD)
        {
            #if defined(RTU_DEVICE)
            {
                if (dwLength >= sizeof(SICHUAN_MEA_DONE_PKT))
                {
                    SICHUAN_MEA_DONE_PKT *pIn = (SICHUAN_MEA_DONE_PKT *)pData;
                    SichuanAmsOnMeasureDone(pIn->u8Code, pIn->u16Count, pIn->u32WaterLevel);
                    SichuanAms_EndSession();
                }
                else
                {
                    LOG(LOG_ERROR, "SICHUAN_MEA_DONE 帧过短(%u < %u)，丢弃",
                        (unsigned)dwLength, (unsigned)sizeof(SICHUAN_MEA_DONE_PKT));
                }
            }
            #endif
            break;
        }

        case REPORT_RADAR_DATA_INNER: //上报雷达
        {
            LOG(LOG_DEBUG,"CMD_REPORT_RADAR_DATA_INNER");
            #ifdef CAR_DEVICE   //  小车收到数据,发给控制主机
            SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID ); 
            #elif defined(DRIVE_DEVICE) // 控制主机收到数据,处理数据
            {
                if (dwLength < sizeof(RadarData))
                {
                    LOG(LOG_ERROR, "雷达帧过短(%u < %u)，丢弃",
                        (unsigned)dwLength, (unsigned)sizeof(RadarData));
                    break;
                }
                RadarData stRadar_Data;
                memcpy(&stRadar_Data,pData,sizeof(RadarData));
                ret = Handle_Radar_data_Receive(stRadar_Data,&g_stRadar_Manager);
                /* 供简化状态机"转子和雷达一起测"取本测点雷达流速 */
                SimpleMeasure_NotifyRadarSample(stRadar_Data.fSpeed);
            }
            #endif

            
        }
        break;

        case REPORT_ADCP_RAW_DATA:
            #ifdef RTU_DEVICE
                SendWeb_ICD_Data(UP_EXPAND_CODE, pData, dwLength, SD_RTU_ID, SD_WEB_ID);
                LOG_ARRAY(LOG_DEBUG, pData, dwLength, "%02x");
            #elif defined(DRIVE_DEVICE)
                LOG(LOG_DEBUG, "Received ADCP raw data packet, length: %d", dwLength);
                if (g_measureCtx.u8MeasureState != MEASURE_IDLE) {
                    // 复制数据到任务队列
                    AdcpRawDataTask *task = malloc(sizeof(AdcpRawDataTask));
                    if (task) 
                    {
                        task->data = malloc(dwLength);
                        if (task->data) 
                        {
                            memcpy(task->data, pData, dwLength);
                            task->len = dwLength;
                            task->source = SD_DRIVE_ID;
                            task->dest = SD_RTU_ID;

                            pthread_mutex_lock(&g_adcpTaskMutex);
                            if (g_adcpTaskQueueCount < ADCP_TASK_QUEUE_SIZE) 
                            {
                                g_adcpTaskQueue[g_adcpTaskQueueIn] = *task;
                                g_adcpTaskQueueIn = (g_adcpTaskQueueIn + 1) % ADCP_TASK_QUEUE_SIZE;
                                g_adcpTaskQueueCount++;
                                pthread_cond_signal(&g_adcpTaskCond);
                            } 
                            else 
                            {
                                LOG(LOG_ERROR, "ADCP task queue full, dropping packet");
                                free(task->data);
                            }
                            pthread_mutex_unlock(&g_adcpTaskMutex);
                        }
                        free(task);
                    }
                }
            #elif defined(CAR_DEVICE)
                SendDataToDes(pData, dwLength, SD_CAR_ID, SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)
                // 铅鱼不会收到自己发送的数据
            #endif
                break;
        case CMD_REPORT_SENSOR_DATA: //上报传感器数据
        {
            LOG(LOG_DEBUG,"CMD_REPORT_SENSOR_DATA");
            #ifdef CAR_DEVICE   //  小车收到数据,发给控制主机
            SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID ); 
            #elif defined(DRIVE_DEVICE) // 控制主机收到数据,处理数据
            {
                HandleReceivedSensorData(pData+paraStartdiff,dwLength);
            }
            #endif

            
        }

        break;
        case INNER_RECEIVE_RESPONSE_UP:
        {

            Receive_Response_inner stReceive_Response;
            memcpy(&stReceive_Response,pData + paraStartdiff,sizeof(Receive_Response_inner));
            LOG(LOG_DEBUG,"INNER_RECEIVE_RESPONSE_UP,seri:%d,result:%d,source:%d,dest:%d",stReceive_Response.u16RecSeri,stReceive_Response.u8Result,
                                        stReceive_Response.u8Source,stReceive_Response.u8Dest);
            #ifdef RTU_DEVICE
            if(stReceive_Response.u8Dest == SD_RTU_ID)
            {
                pthread_mutex_lock(&g_stFrameResponse.mutex);
                // 检查是否是当前等待的帧序号
                if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                {
                    g_stFrameResponse.response_received = true;
                    g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                    pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                }
                pthread_mutex_unlock(&g_stFrameResponse.mutex);
            }
            
            #elif defined(DRIVE_DEVICE)
                if(stReceive_Response.u8Dest == SD_DRIVE_ID)
                {
                    pthread_mutex_lock(&g_stFrameResponse.mutex);
                    // 检查是否是当前等待的帧序号
                    if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                    {
                        g_stFrameResponse.response_received = true;
                        g_stFrameResponse.response_emelent = stReceive_Response.u32Element;
                        g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                        pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                    }
                    pthread_mutex_unlock(&g_stFrameResponse.mutex);
                }
                else
                {
                    SendDataToDes(pData,dwLength,stReceive_Response.u8Source,stReceive_Response.u8Dest); 
                }

            
            #elif defined(CAR_DEVICE)
                if(stReceive_Response.u8Dest == SD_CAR_ID)
                {
                    pthread_mutex_lock(&g_stFrameResponse.mutex);
                    // 检查是否是当前等待的帧序号
                    if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                    {
                        g_stFrameResponse.response_received = true;
                        g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                        pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                    }
                    pthread_mutex_unlock(&g_stFrameResponse.mutex);
                }
                else
                {
                    SendDataToDes(pData,dwLength,stReceive_Response.u8Source,stReceive_Response.u8Dest); 
                }

            #elif defined(FISH_DEVICE)  
                if(stReceive_Response.u8Source == SD_FISH_ID)
                {
                    pthread_mutex_lock(&g_stFrameResponse.mutex);
                    // 检查是否是当前等待的帧序号
                    if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                    {
                        g_stFrameResponse.response_received = true;
                        g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                        pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                    }
                    pthread_mutex_unlock(&g_stFrameResponse.mutex);
                }
                

            
            #endif

        }

        break;
        case REPORT_SUB_DEVICE_CONFIG_INNER:
            LOG(LOG_DEBUG," Recevie RecReportProc is REPORT_SUB_DEVICE_CONFIG_INNER");
            ReportSubDeviceConfig_Inner stReportSubDeviceConfig;
            memcpy(&stReportSubDeviceConfig,pData,sizeof(ReportSubDeviceConfig_Inner));
            stReceive_Response.u16RecSeri = stReportSubDeviceConfig.stConfigBody.u16CurrentFrameSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = stReportSubDeviceConfig.stConfigBody.u8SubDevice;
            stReceive_Response.u8Result = SUCCESS;
            #ifdef RTU_DEVICE
                SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, stReportSubDeviceConfig.stConfigBody.u8SubDevice);
                //if(stReceive_Response.u8Result == SUCCESS)
                    ReportSubdeviceConfigProc(pData,dwLength);
                //SendWeb_ICD_Data(UP_EXPAND_CODE,pData, dwLength,SD_RTU_ID,SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                //控制主机发送给RTU
                
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)  
                //小车收到此信息后上报给控制主机
                
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)  
                //铅鱼主机上报此信息,不会接收到此信息
            #endif

            

        break;
        case REPORT_SUB_DEVICE_CONFIG:                  //上报子设备配置文件
            LOG(LOG_INFO," Recevie RecReportProc is REPORT_SUB_DEVICE_CONFIG");
            #ifdef RTU_DEVICE
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData, dwLength,SD_RTU_ID,SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                //控制主机发送给RTU
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)  
                //小车收到此信息后上报给控制主机
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
            #elif defined(FISH_DEVICE)  
                //铅鱼主机上报此信息,不会接收到此信息
            #endif

        break;
        case REPORT_AUTO_ROTATOR_VLUE:                  //上报自动转子测流值(带层数)
            SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
            //memcpy(&g_stUpCommandGroup.stManuADCPSpeed,pData,sizeof(ReportManuADCPSpeed));
            //st_dfmt.dataSize = 4;
            //st_dfmt.decimalPlaces = 3;
            SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
        break;
        case REPORT_AUTO_DOPPLER_VALUE:                 //上报自动单波束ADCP值(带层数)
            SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
            //memcpy(&g_stUpCommandGroup.stManuADCPSpeed,pData,sizeof(ReportManuADCPSpeed));
            //st_dfmt.dataSize = 4;
            //st_dfmt.decimalPlaces = 3;
            SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
        break;
        case REPORT_AUTO_SEDIMENT_VALUE:                //上报泥沙值(带层数)
        {
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                //memcpy(&g_stUpCommandGroup.stManuADCPSpeed,pData,sizeof(ReportManuADCPSpeed));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif
        }
        break;
        case REPORT_LOG:                                //上报日志
        break;
        case    REQUEST_FINAL_RESULT:                   //请求最终结果
        break;
        case    REPORT_MANU_MODE_SPEED:                 //上报手动模式速度
        break;
        case    REPORT_ADCP_DATA:                       //上报ADCP数据
        {
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                memcpy(&g_stUpCommandGroup.stManuADCPSpeed,pData,sizeof(ReportManuADCPSpeed));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif
        }

            
        break;
        case    REPORT_SENSOR_ERROR:                    //上报传感器出错
        break;
        case    REPORT_MUDS_CURR_DATA:                  //上报泥沙即时数据
        
        break;
        case    REPORT_AUTO_ROTATOR_DATA:               //上报转子自动流量
        break;
        case    REPORT_AUTO_ADCP_DATA:                  //上报单波束ADCP自动流量   
        break;
        case    REPORT_AUTO_MUDS_DATA:                  //上报自动测沙数据
        break;
        case    REPORT_AUTO_NCS_DATA:                   //上报自动非接触测流数据
        {
            #ifdef RTU_DEVICE
            send_recDataAck(AUTO_MEASUREMENT_NCS,SD_RTU_ID,SD_CAR_ID);//确认接收数据,发送接收响应
           // memcpy(&g_stUpCommandGroup.stAutoNoTouchSpeed,pData,sizeof(ReportVE_ADCPSpeedBody));
            SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif

        }
        break;

        break;
        case    REPORT_MEASUREANDSECTION_SERI:          //上报测流和断面序号
        break;
        case    REPORT_FISH_CONFIG:                     //上报铅鱼本地配置文件
        break;
        case    REPORT_CAR_CONFIG:                      //上报运行车本地配置参数
        break;
        case    REPORT_VE_ADCP_SPEED:                   //上报走航ADCP流速
        {
            #ifdef RTU_DEVICE
            send_recDataAck(AUTO_MEASUREMENT_DOPPLOR,SD_RTU_ID,SD_FISH_ID);//确认接收数据,发送接收响应
            memcpy(&g_stUpCommandGroup.stveADCPSpeed,pData,sizeof(ReportVE_ADCPSpeedBody));
            SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif

        }
        break;
        case    REPORT_MANU_ADCP_SPEED:                 //上报手动单波束流速
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                //SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                send_recDataAck(AUTO_MEASUREMENT_DOPPLOR,SD_RTU_ID,SD_FISH_ID);//确认接收数据,发送接收响应
                memcpy(&g_stUpCommandGroup.stManuADCPSpeed,pData,sizeof(ReportManuADCPSpeed));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif
        break;
        case    REPORT_MANU_NCS_DATA:                   //上报手动非接触流速测流
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                //SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                send_recDataAck(AUTO_MEASUREMENT_NCS,SD_RTU_ID,SD_CAR_ID);//确认接收数据,发送接收响应
                memcpy(&g_stUpCommandGroup.stManuNoTouchSpeed,pData,sizeof(ReportManuNoTouchSpeed));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                //SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif
        break;
        case    REPORT_MANU_ROTATOR_DATA:               //上报手动转子流速仪测流结果
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                send_recDataAck(AUTO_MEASUREMENT_ROTATOR,SD_RTU_ID,SD_FISH_ID);//确认接收数据,发送接收响应
               //SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                memcpy(&g_stUpCommandGroup.stManuRotatorSpeed,pData,sizeof(ReportManuRotatorSpeed));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif

        break;
        case    REPORT_MANU_MUDS_DATA:                  //上报手动测沙结果
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_RTU_ID;
            stReceive_Response.u8Dest = SD_FISH_ID;
            #ifdef RTU_DEVICE
                send_recDataAck(AUTO_MEASUREMENT_MUDS,SD_RTU_ID,SD_FISH_ID);//确认接收数据,发送接收响应
               //SendReceiveResponse_Inner(stReceive_Response, SD_RTU_ID, SD_FISH_ID);
                memcpy(&g_stUpCommandGroup.stManuMuds,pData,sizeof(ReportManuMuds));
                //st_dfmt.dataSize = 4;
                //st_dfmt.decimalPlaces = 3;
                SendWeb_ICD_Data(UP_EXPAND_CODE,pData,dwLength,SD_RTU_ID,SD_WEB_ID);
                //sl651_send_specified_element_report(&g_stM2UpFramepara,INSTANT_VELOCITY,st_dfmt,g_stUpCommandGroup.stManuRotatorSpeed.stResultBody.u16Speed);
                    
            #elif defined(DRIVE_DEVICE)
                SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_RTU_ID);
            #elif defined(CAR_DEVICE)   
                SendDataToDes(pData,dwLength,SD_CAR_ID,SD_DRIVE_ID);
                
            #elif defined(FISH_DEVICE)  
                
            #endif

        break;
        case REPORT_STATE:
            if (dwLength < sizeof(ReportState))
            {
                LOG(LOG_ERROR, "REPORT_STATE 帧过短(%u < %u)，丢弃",
                    (unsigned)dwLength, (unsigned)sizeof(ReportState));
                break;
            }
            #ifdef RTU_DEVICE
                memcpy(&g_stReportState, pData, sizeof(ReportState));
                /* RTU 电压始终用本机采样，不被 DRIVE 上报覆盖 */
                g_stReportState.u16RTUVol = (uint16_t)(g_fRelay_RtuVoltage * 10.0f);
                g_stUpCommandGroup.stBasicState.u16RTUVol = g_stReportState.u16RTUVol;
            #elif defined(DRIVE_DEVICE)
                memcpy(&g_stReportState, pData, sizeof(ReportState));
                
                // 如果垂直电机触发上限位错误码0x0015,更新基准为当前上报高度
                if (g_stMotorErrorCode.u16FishErrorCode == 0x0015) {
                    g_i16FishHeightBase = g_stReportState.i16FishToCarhight;
                    LOG(LOG_DEBUG, "Fish top limit triggered, set base offset = %d", g_i16FishHeightBase);
                }
                // 计算调整后的高度（上报值 - 基准）,使触顶时位置为0
                int16_t adjustedHeight = g_stReportState.i16FishToCarhight - g_i16FishHeightBase;
                g_i16CarReportEncoderFishHigh = adjustedHeight;
                // LOG(LOG_DEBUG, "Raw fish height=%d, adjusted=%d, base=%d", 
                //     g_stReportState.i16FishToCarhight, adjustedHeight, g_i16FishHeightBase);
            #elif defined(CAR_DEVICE)
                memcpy(&g_stReportState, pData, sizeof(ReportState));
            #elif defined(FISH_DEVICE)
            #endif
            break;
        case    REPORT_RESULT:                          //上报执行结果指令
           
        break;
        case REPORT_FISH_SURFACE_POS:
        #ifdef RTU_DEVICE
                // RTU不做任何处理
        #elif defined(DRIVE_DEVICE)
            {
                ReportFishWaterStatus_Inner stfishwaterStatus;
                memcpy(&stfishwaterStatus, pData + paraStartdiff, sizeof(ReportFishWaterStatus_Inner));
                
                int8_t direction = get_vertical_motion_direction();
                uint8_t raw_surface = stfishwaterStatus.u8Up_surface_status;
                uint8_t new_surface = g_stDIStatusFlag.u8UP_WaterSurface_flag; // 默认保持原值
                
                if (raw_surface == 1) 
                {
                    if (direction == 1) // 正在下降 → 入水
                    {      
                        new_surface = 1;
                        LOG(LOG_DEBUG, "Surface signal received while descending -> water entered");
                    } 
                    else if (direction == -1) // 正在上升 → 出水
                    { 
                        new_surface = 0;
                        LOG(LOG_DEBUG, "Surface signal received while ascending -> water left");
                    } 
                    else // 方向静止,保持原状态（依赖转子信号辅助）
                    {
                        
                        LOG(LOG_DEBUG, "Surface signal but motor stopped, keep current state=%d", new_surface);
                    }
                } 
                else 
                {
                    // 收到0信号（无信号）,不主动改变状态
                    LOG(LOG_DEBUG, "Surface signal=0 received, no change");
                }
                
                // ========== 关键修复：将计算后的状态写入全局标志 ==========
                g_stDIStatusFlag.u8UP_WaterSurface_flag = new_surface;
                g_stDIStatusFlag.u8Traditional_Bottom_limit_flag = stfishwaterStatus.u8Down_surface_status;
                g_i32GetWaterFrameCount = 0;
            }
        #elif defined(CAR_DEVICE)
            SendDataToDes(pData, dwLength, SD_CAR_ID, SD_DRIVE_ID);
        #elif defined(FISH_DEVICE)
            // 铅鱼主机不会收到此消息
        #endif
        break;

        case    REPORT_FISH_LIMIT_POS://上报铅鱼限位位置	
            
            #ifdef RTU_DEVICE
                //RTU不做任何处理
            #elif defined(DRIVE_DEVICE)
                //控制主机来处理限位信息,控制电机升降、计算位置等
                {
                    g_i32GetfishLimitFrameCount = 0;
                    ReportFishLimitStatus_Inner stFishLimit ;
                    memcpy(&stFishLimit, pData + paraStartdiff, sizeof(ReportFishLimitStatus_Inner));
                    fishLimitStatusRecProc(stFishLimit);

                }
                
            #elif defined(CAR_DEVICE)  
                //小车上报给控制主机,不会收到这个消息
            #elif defined(FISH_DEVICE)  
                //铅鱼主机不会接收到此信息
            #endif
        break;

        default:
        break;

    }
    return ret;
}






/**
 * 上报鱼限位置信息
 * 
 * 该函数用于构建并发送包含鱼限位置信息的命令数据包
 * 它首先初始化命令头,然后分配内存以构建完整的命令数据包,
 * 最后发送数据包并释放分配的内存
 * 
 * @param stFishLimit 鱼限状态信息,包含需要上报的位置数据
 */
void reportFishLimitPos(ReportFishLimitStatus_Inner stFishLimit)
{
    SeriverCommandHead stCommandHead;
    uint8_t *tempbuffer;

    size_t totalSize = sizeof(SeriverCommandHead) + sizeof(ReportFishLimitStatus_Inner)  ;
    // 初始化命令头
    stCommandHead.u32Command = REPORT_FISH_LIMIT_POS;
    stCommandHead.u32CommandLen = totalSize  + sizeof(SeriverCommandTail);
    stCommandHead.u32CommandSeri = ++g_u32CommansSeri;
    memcpy(&stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    // 分配完整内存
    
    tempbuffer = (uint8_t *)malloc(totalSize);
    if (tempbuffer == NULL) 
    {
        // 处理内存分配失败的情况
        return;
    }

    // 填充数据
    uint8_t *p = tempbuffer;
    memcpy(p, &stCommandHead, sizeof(SeriverCommandHead));
    p += sizeof(SeriverCommandHead);
    memcpy(p, &stFishLimit, sizeof(ReportFishLimitStatus_Inner));

    // 发送数据
    SendDataToDes(tempbuffer, totalSize, SD_CAR_ID, SD_DRIVE_ID);
    // 释放内存
    free(tempbuffer);
}

void reportFishLimitPostask(void * arg)
{
    ReportFishLimitStatus_Inner *stFishLimit = (ReportFishLimitStatus_Inner *)arg;
    reportFishLimitPos(*stFishLimit);

}

/**
 * fishLimitStatusRecProc函数用于处理铅鱼限位状态的报告
 * 该函数是一个回调函数或任务处理函数,负责将铅鱼限位状态更新到全局状态标志中
 * 
 * @param arg 传递给函数的参数,期望是一个ReportFishLimitStatus_Inner类型的指针
 *            该参数包含了铅鱼限位状态的上限和下限状态
 */
void fishLimitStatusRecProc(ReportFishLimitStatus_Inner stFishLimit)
{
   
    // 获取 ZigBee_up 索引并检查合法性
    int zigBeeIndex = g_stDevicelist.ZigBee_up;
    if (zigBeeIndex < 0 || zigBeeIndex >= MAX_UART_NUM) { // 假设 MAX_UART_LIST_SIZE 是最大数量
        return;
    }

    // 加锁,确保线程安全
    pthread_mutex_lock(&g_stUartDataTool[zigBeeIndex].logic_mutex);

    // 更新全局状态标志中的上限和下限状态
    g_stDIStatusFlag.u8Top_limit_flag = stFishLimit.u8Top_limit_status;
    g_stDIStatusFlag.u8Bottom_limit_flag = stFishLimit.u8Bottom_limit_status;
    //LOG(LOG_DEBUG,"fish send TOP limit is %d,Bottom limit is %d",g_stDIStatusFlag.u8Top_limit_flag,g_stDIStatusFlag.u8Bottom_limit_flag);
    if(g_stDIStatusFlag.u8Top_limit_flag == 1)
    {
        //g_stUpCommandGroup.stBasicState.u8FishState = TOUCH_TOP_STATE;
    }
    else if(g_stDIStatusFlag.u8Bottom_limit_flag == 1)
    {
        g_stUpCommandGroup.stBasicState.u8FishState = TOUCH_BOTTOM_STATE;
    }
    else
    {
        g_stUpCommandGroup.stBasicState.u8FishState = NORMAL_STATE;
    }
    
    // 解锁
    pthread_mutex_unlock(&g_stUartDataTool[zigBeeIndex].logic_mutex);
}

/**
 * 上报铅鱼水面状态信息
 * 
 * 该函数用于构建并发送包含铅鱼水面状态的命令数据包
 * 它首先初始化命令头,然后分配内存以构建完整的命令数据包,
 * 最后发送数据包并释放分配的内存
 * 
 * @param stFishSurface 铅鱼水面状态信息,包含需要上报的位置数据
 */
void reportFishSurfacesStatus(ReportFishWaterStatus_Inner stFishSurface)
{
    SeriverCommandHead stCommandHead;
    uint32_t CommandTail = SeriverCommandtail;
    uint8_t *tempbuffer;
    size_t totalSize = sizeof(SeriverCommandHead) + sizeof(ReportFishWaterStatus_Inner) + sizeof(CommandTail);
    // 初始化命令头
    stCommandHead.u32Command = REPORT_FISH_SURFACE_POS;
    stCommandHead.u32CommandLen = totalSize;
    stCommandHead.u32CommandSeri = ++g_u32CommansSeri;
    memcpy(&stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    // 分配完整内存
    
    tempbuffer = (uint8_t *)malloc(totalSize - 4);
    if (tempbuffer == NULL) {
        // 处理内存分配失败的情况
        return;
    }

    // 填充数据
    uint8_t *p = tempbuffer;
    memcpy(p, &stCommandHead, sizeof(SeriverCommandHead));
    p += sizeof(SeriverCommandHead);
    memcpy(p, &stFishSurface, sizeof(ReportFishWaterStatus_Inner));
    p += sizeof(ReportFishWaterStatus_Inner);
    

    // 发送数据
    SendDataToDes(tempbuffer, totalSize - 4, SD_FISH_ID, SD_DRIVE_ID);
    // 释放内存
    free(tempbuffer);
}


/**
 * fishSurfaceStatusRecProc 函数处理铅鱼水面状态报告。
 * 该函数根据接收到的数据更新全局状态标志中的铅鱼水面状态。
 * 
 * @param arg 传递给函数的参数,期望是 ReportFishWaterStatus_Inner 类型的指针。
 * 如果参数为 NULL,则函数直接返回。
 */
void fishSurfaceStatusRecProc(void * arg)
{
    // 检查输入参数是否合法
    if (arg == NULL) {
        return;
    }

    ReportFishWaterStatus_Inner *stfishSurface = (ReportFishWaterStatus_Inner *)arg;

    // 获取 ZigBee_up 索引并检查合法性
    int zigBeeIndex = g_stDevicelist.ZigBee_up;
    if (zigBeeIndex < 0 || zigBeeIndex >= MAX_UART_NUM) { // 假设 MAX_UART_LIST_SIZE 是最大数量
        return;
    }

    // 获取 UART 设备队列头指

    // 加锁,确保线程安全
    //pthread_mutex_lock(&g_stUartDataTool[zigBeeIndex].logic_mutex);

    // 更新全局状态标志中的上限和下限状态
    /* 水面：只在"来 1"时置位。触底报文里的 up 位是 0，
       不能拿它把"在水中"状态抹掉（原来这里直接赋值）。 */
    if (stfishSurface->u8Up_surface_status != 0)
    {
        g_stDIStatusFlag.u8UP_WaterSurface_flag = 1;
    }
    if(g_stTyls_config.u8Fish_type == TRADITION_FISH)  // 传统型
    {
        /* 触底标志必须取"下"状态；原来误用了 u8Up_surface_status，
           导致"接触水面"也会被当成"触底"。 */
        g_stDIStatusFlag.u8Traditional_Bottom_limit_flag = stfishSurface->u8Down_surface_status;
    }
    else
    {
        g_stDIStatusFlag.u8Down_WaterSurface_flag = stfishSurface->u8Down_surface_status;
    }
    
    //LOG(LOG_DEBUG,"UP water surface is %d,Down water surface is %d",g_stDIStatusFlag.u8UP_WaterSurface_flag,g_stDIStatusFlag.u8Down_WaterSurface_flag);
    // 解锁
    //pthread_mutex_unlock(&g_stUartDataTool[zigBeeIndex].logic_mutex);
}
/*
	ALLDEVICE   = 0,
	NCS         = 0x0001,//非接触式测流
	ROTATOR     = 0x0002,//转子测流
	ADCP        = 0x0004,//单波束ADCP
	VE_ADCP     = 0x0008,//走航ADCP
	MUDS        = 0x0010,//泥沙
	TEMPRATURE  = 0x0020//水温
*/
/**
 * @brief 传感器状态机主处理函数
 * 
 * 该函数根据接收到的信号处理各个传感器的状态转换
 * 
 * @param arg Start_stop_Sensor_Signal
 */
void fishInnerStatr_stopProc(CommandProcParam *pParam) {
    // 不再使用参数中的pData,而是直接使用全局上下文中的信号信息
    //Start_stop_signal_inner *signal = &g_stSensorSMContext.signal_info;
    Start_stop_Sensor_Signal pSignal;
    memcpy(&pSignal, (Start_stop_Sensor_Signal *)pParam->pData, sizeof(Start_stop_Sensor_Signal));
   // 根据传感器类型调用状态机
    uint32_t elements = pSignal.u32Element;
    // 只在开始测量时清空对应传感器的数据,停止时不自动清空
    if (pSignal.u8Start_stop_signal == START_SIGNAL) {
        // 根据elements只清空当前要测量的传感器数据
        if (elements & NCS) {
            //DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_NCS);
        }
        if (elements & MUDS) {
            DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_MUDS);
        }
        if (elements & ROTATOR) {
            //DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_ROTATOR);
        }
        if (elements & ADCP) {
           // DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_DOPPLOR);
        }
        if (elements & VE_ADCP) {
           // DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_VE_ADCP);
        }
        if (elements & TEMPRATURE) {
            DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_TEMPRATURE);
        }
    }
    
    
    LOG(LOG_DEBUG, "fishInnerStatr_stopProc: elements = %d,signal is %s", elements,pSignal.u8Start_stop_signal == START_SIGNAL ? "START" : "STOP");
    
    if (elements & ROTATOR) {
        g_stSimpleSensorContext.bRotatorWorking = false;
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: ROTATOR");
        handle_simple_rotator_state(&pSignal);
    }
    #ifdef CAR_DEVICE
    if (elements & NCS) {
        g_stSimpleSensorContext.bNCSWorking = false;
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: NCS");
        handle_simple_ncs_state(&pSignal);
    }
    #endif
    if (elements & MUDS) {
        g_stSimpleSensorContext.bMudsWorking = false;
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: MUDS");
        handle_simple_muds_state(&pSignal);
    }
    if (elements & TEMPRATURE) {
        g_stSimpleSensorContext.bTempWorking = false;
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: TEMPRATURE");
        //handle_simple_temp_state(pSignal);
    }
    if (elements & ADCP) {
        g_stSimpleSensorContext.bDopplerWorking = false;
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: ADCP");
        handle_simple_doppler_state(&pSignal);
    }
    if (elements & VE_ADCP) {
        LOG(LOG_DEBUG, "fishInnerStatr_stopProc: VE_ADCP");
        handle_ve_adcp_state(&pSignal);
    }
}





void Inner_start_stop_proc_task(void * arg)
{
    // 检查参数有效性
    if (arg == NULL) 
    {
        LOG(LOG_ERROR, "Inner_start_stop_proc_task: Invalid parameter");
        return;
    }
    
    CommandProcParam *stCommandPara = (CommandProcParam *)arg;
    
    // 调用状态机处理核心函数
    fishInnerStatr_stopProc(stCommandPara);
    
    // 安全释放参数内存
    free(stCommandPara);
    stCommandPara = NULL;
}



uint8_t * g_ptempConfigData = NULL;
uint16_t g_u16PrevFrameSeri = 0xFFFF; // 初始化为一个不可能的值
uint16_t g_u16RecDatalen = 0;
uint16_t g_u16ExpectedNextFrame = 0xFFFF; // 期望的下一帧序号,初始化为不可能的值

void ReportSubdeviceConfigProc(uint8_t* pData,uint16_t data_len)
{
    // 增强参数检查
    if (pData == NULL || data_len == 0) {
        LOG(LOG_ERROR, "ReportSubdeviceConfigProc: arg is NULL");
        return;
    }
    

    if (data_len < sizeof(SeriverCommandHead)) {
        LOG(LOG_ERROR, "ReportSubdeviceConfigProc: Invalid data length");
        return;
    }


    SeriverCommandHead  *stCommandHead  = (SeriverCommandHead *)pData;
    ReportSubDeviceConfigbody_inner *stReportConfig = (ReportSubDeviceConfigbody_inner *)(pData + sizeof(SeriverCommandHead));
    
    // 记录日志
    LOG(LOG_DEBUG,"TOTAL frame count is %d, current frame seri is %d, current frame datalen is %d, expected next frame is %d",
        stReportConfig->u16TotalFrameCount, stReportConfig->u16CurrentFrameSeri, 
        stReportConfig->u16CurrentFrameDataLen, g_u16ExpectedNextFrame);
    
    // 检查是否是首帧但期望的不是首帧（传输重新开始）
    if (stReportConfig->u16CurrentFrameSeri == 0 && g_u16ExpectedNextFrame != 0xFFFF && g_u16ExpectedNextFrame != 0) {
        LOG(LOG_DEBUG, "Received first frame again. Resetting and starting over.");
        // 丢弃原有数据,重新开始
        if (g_ptempConfigData != NULL) {
            free(g_ptempConfigData);
            g_ptempConfigData = NULL;
        }
        g_u16RecDatalen = 0;
        g_u16ExpectedNextFrame = 0xFFFF; // 重置为初始状态
    }
    
    // 检查帧序号是否重复或乱序
    if (stReportConfig->u16CurrentFrameSeri != g_u16ExpectedNextFrame) {
        // 如果是首帧且期望的是初始状态,则允许接收
        if (!(stReportConfig->u16CurrentFrameSeri == 0 && g_u16ExpectedNextFrame == 0xFFFF)) {
            LOG(LOG_DEBUG, "Frame out of order or duplicate. Expected %d, got %d. Discarding.",
                g_u16ExpectedNextFrame, stReportConfig->u16CurrentFrameSeri);
            return;
        }
    }
    
    uint8_t *pFileBuffer = (uint8_t *)malloc(stReportConfig->u16CurrentFrameDataLen);
    if(pFileBuffer == NULL) {
        LOG(LOG_DEBUG, "Failed to allocate memory for file buffer");
        return;
    }

    uint16_t headlen = sizeof(SeriverCommandHead) + sizeof(ReportSubDeviceConfigbody_inner);
    memcpy(pFileBuffer, pData + headlen, stReportConfig->u16CurrentFrameDataLen);
    
    if(stReportConfig->u16CurrentFrameSeri == 0) {   // 首帧,创建空间
        LOG(LOG_DEBUG, "the first frame, malloc space");
        if(g_ptempConfigData != NULL) {
            free(g_ptempConfigData);  // 防止重复分配导致内存泄漏
            g_ptempConfigData = NULL;
        }
        g_ptempConfigData = malloc(stReportConfig->u16FileLen);
        if(g_ptempConfigData == NULL) {
            LOG(LOG_DEBUG, "Failed to allocate memory for config data");
            free(pFileBuffer);
            return;
        }
        g_u16RecDatalen = 0;
        g_u16ExpectedNextFrame = 1; // 下一帧期望序号为1
    } else {
        // 更新期望的下一帧序号
        g_u16ExpectedNextFrame = stReportConfig->u16CurrentFrameSeri + 1;
    }

    // 检查是否超出文件长度
    if (g_u16RecDatalen + stReportConfig->u16CurrentFrameDataLen > stReportConfig->u16FileLen) {
        LOG(LOG_DEBUG, "Data overflow detected! Discarding frame.");
        free(pFileBuffer);
        // 如果是错误情况,重置状态
        if (g_ptempConfigData != NULL) {
            free(g_ptempConfigData);
            g_ptempConfigData = NULL;
        }
        g_u16RecDatalen = 0;
        g_u16ExpectedNextFrame = 0xFFFF;
        return;
    }

    // 复制数据
    if(g_ptempConfigData != NULL) {
        memcpy((uint8_t *)g_ptempConfigData + g_u16RecDatalen, pFileBuffer, stReportConfig->u16CurrentFrameDataLen);
        g_u16RecDatalen += stReportConfig->u16CurrentFrameDataLen;
    }

    if(stReportConfig->u16CurrentFrameSeri == stReportConfig->u16TotalFrameCount) {   // 最后一帧
        if(g_ptempConfigData != NULL) {
            LOG(LOG_DEBUG, "the last frame, SendWeb_ICD_Data");

            // 构建上报包
            uint32_t packet_size = sizeof(SeriverCommandHead) + 3 + stReportConfig->u16FileLen + 4;
            ReportSubDeviceConfig *pReport = (ReportSubDeviceConfig *)malloc(packet_size);
            if (!pReport) {
                LOG(LOG_DEBUG, "malloc pReport error");
                free(pFileBuffer);
                SendExecutionResult(GET_SUB_DEVICE_CONFIG, stCommandHead->u32CommandSeri, FILE_CREATE_ERROR, FILE_CREATE_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                return;
            }
            
            // 填充上报包
            pReport->stCommandHead.u32Command = REPORT_SUB_DEVICE_CONFIG;
            pReport->stCommandHead.u32CommandSeri = g_u32CurrentCommandSerial++;
            pReport->stCommandHead.u32CommandLen = packet_size;
            memcpy(pReport->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
            
            pReport->u8SubDevice = stReportConfig->u8SubDevice;
            pReport->u16FileLen = stReportConfig->u16FileLen;
            memcpy(pReport->u8pFileData, g_ptempConfigData, stReportConfig->u16FileLen);

            SendWeb_ICD_Data(UP_EXPAND_CODE, (uint8_t *)pReport, packet_size, SD_RTU_ID, SD_WEB_ID);
            free(pReport);
            free(g_ptempConfigData);
            g_ptempConfigData = NULL;
            g_u16RecDatalen = 0;
            g_u16ExpectedNextFrame = 0xFFFF; // 重置期望的帧序号
        }
    }

    free(pFileBuffer);
}



/**
 * @brief 发送接收响应数据的内部函数
 * 
 * 该函数用于构建并发送接收响应命令,根据源地址和目标地址的关系确定传输方向,
 * 构造命令头和数据包,然后发送到指定的目的地。
 * 
 * @param stReceive_Response 接收响应数据结构体,包含要发送的响应数据
 * @param u8Dest 目标设备地址
 * @param u8Source 源设备地址
 * 
 * @return 无返回值
 */
void SendReceiveResponse_Inner(Receive_Response_inner stReceive_Response,uint8_t u8Source,uint8_t u8Dest)
{ 
    SeriverCommandHead stCommandHead;
    // 根据目标地址和源地址的大小关系确定命令方向
    stCommandHead.u32Command = (u8Dest > u8Source) ?  INNER_RECEIVE_RESPONSE_DOWN: INNER_RECEIVE_RESPONSE_UP;
    stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stCommandHead.u32CommandLen = sizeof(SeriverCommandHead)  +  sizeof(Receive_Response_inner) + 4;
    memcpy(stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    // 分配内存用于存储完整的命令数据包
    uint8_t * pData = (uint8_t *)malloc(stCommandHead.u32CommandLen);
    if(pData == NULL)
    {
        // 内存分配失败,直接返回避免后续操作
        return;
    }
    
    // 构造完整的数据包：命令头 + 响应数据
    memcpy(pData, &stCommandHead, sizeof(SeriverCommandHead));
    memcpy(pData + sizeof(SeriverCommandHead), &stReceive_Response, sizeof(Receive_Response_inner));
    LOG(LOG_DEBUG,"SendReceiveResponse_Inner,Result is %d,source is %d,dest is %d,DATA is ",stReceive_Response.u8Result,u8Source,u8Dest);
    LOG_ARRAY(LOG_DEBUG,pData,stCommandHead.u32CommandLen - 4,"%02x");
    // 发送数据包到指定目的地
    SendDataToDes(pData, stCommandHead.u32CommandLen - 4, u8Source, u8Dest);
    
    free(pData);  // 释放已分配的内存
}

/**
 * @brief 发送数据接收确认消息
 * 
 * @param u8type 数据类型
 * @param u8Source 源地址
 * @param u8Dest 目标地址
 * @return int 返回执行结果,SUCCESS表示成功,ERROR表示失败
 */
int send_recDataAck(uint8_t u8type,uint8_t u8Source,uint8_t u8Dest)
{
    ReceiveDataACK_Inner stReceiveDataACK_Inner;
    
    // 填充数据接收确认消息结构体
    stReceiveDataACK_Inner.u8DataType = u8type;
    stReceiveDataACK_Inner.stCommandHead.u32Command = SEND_REC_DATA_ACK_INNER;
    stReceiveDataACK_Inner.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stReceiveDataACK_Inner.stCommandHead.u32CommandLen = sizeof(ReceiveDataACK_Inner) + sizeof(SeriverCommandTail);
    memcpy(stReceiveDataACK_Inner.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    // 发送数据到指定目标
    int ret = SendDataToDes((uint8_t *)&stReceiveDataACK_Inner, stReceiveDataACK_Inner.stCommandHead.u32CommandLen - 4, u8Source, u8Dest);
    return ret == ERROR ? ERROR : SUCCESS;
}

/**
 * @brief 发送请求最终数据消息到指定目标
 * 
 * @param u8type 数据类型
 * @param u8Source 源地址
 * @param u8Dest 目标地址
 * @return SUCCESS 发送成功
 * @return ERROR 发送失败
 */
int SendAskFinalData(uint32_t elementType,uint8_t u8Source,uint8_t u8Dest)
{
    AskFinalData_Inner stAskFinalData_Inner;
    
    // 填充请求最终数据消息结构体
    stAskFinalData_Inner.u32ElementType = elementType;
    stAskFinalData_Inner.stCommandHead.u32Command = SEND_ASK_FINAL_DATA_INNER;
    stAskFinalData_Inner.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stAskFinalData_Inner.stCommandHead.u32CommandLen = sizeof(AskFinalData_Inner) + sizeof(SeriverCommandTail);
    memcpy(stAskFinalData_Inner.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    // 发送数据到指定目标
    int ret = SendDataToDes((uint8_t *)&stAskFinalData_Inner, stAskFinalData_Inner.stCommandHead.u32CommandLen - 4, u8Source, u8Dest);

     // 等待响应
     pthread_mutex_lock(&g_stFrameResponse.mutex);
     g_stFrameResponse.response_received = false;
     g_stFrameResponse.expected_frame_seri = stAskFinalData_Inner.stCommandHead.u32CommandSeri;
     g_stFrameResponse.expected_emelent = elementType;
     g_stFrameResponse.response_result = -1;
     pthread_mutex_unlock(&g_stFrameResponse.mutex);
     LOG(LOG_DEBUG,"SendAskFinalData,elementType:%08x",elementType);

    return ret == ERROR ? ERROR : SUCCESS;
}

void SendWaterLevel_Inner(void *arg)
{
    if(g_upgradeState.is_upgrading == true)
    {
        return ;
    }
    SendWaterLevel_INNER stWaterLevel_Inner; 
    stWaterLevel_Inner.stCommandHead.u32Command = SEND_WATER_LEVEL_INNER;
    stWaterLevel_Inner.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stWaterLevel_Inner.stCommandHead.u32CommandLen = sizeof(SendWaterLevel_INNER) + 4;
    memcpy(stWaterLevel_Inner.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    stWaterLevel_Inner.u32waterLevel = g_u32waterLevel;
    SendDataToDes((uint8_t *)&stWaterLevel_Inner, sizeof(SendWaterLevel_INNER), SD_RTU_ID, SD_DRIVE_ID);

}




// 添加调试代码来检查时间戳
void RequestMeasurementData_Inner(uint32_t u32Element, uint64_t u64StartTime, uint64_t u64EndTime)
{ 

    // 先打印原始时间戳值
    //LOG(LOG_DEBUG, "Raw timestamps - start: %llu, end: %llu", (unsigned long long)u64StartTime, (unsigned long long)u64EndTime);
    
    // 打印当前时间戳作为参考
    uint64_t currentTime = getCurrentTimeMs();
    //LOG(LOG_DEBUG, "Current timestamp: %llu", (unsigned long long)currentTime);
    
    // 转换并显示当前时间
    char currentTimeStr[32];
    FormatTimeMsToString(currentTime, currentTimeStr, sizeof(currentTimeStr));
    //LOG(LOG_DEBUG, "Current system time: %s", currentTimeStr);
    
    REQUESTMEASUREMENTDATA_INNER stRequest;
    stRequest.stCommandHead.u32Command = REQUEST_MEASUREMENT_DATA_INNER;
    stRequest.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stRequest.stCommandHead.u32CommandLen = sizeof(REQUESTMEASUREMENTDATA_INNER) + 4;
    memcpy(stRequest.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    stRequest.u32Element = u32Element;
    stRequest.u64StartTime = u64StartTime;
    stRequest.u64EndTime = u64EndTime;
    
    // 将时间戳转换为可读格式
    char startTimeStr[32];
    char endTimeStr[32];
    
    FormatTimeMsToString(u64StartTime, startTimeStr, sizeof(startTimeStr));
    FormatTimeMsToString(u64EndTime, endTimeStr, sizeof(endTimeStr));
    
    LOG(LOG_DEBUG, "RequestMeasurementData_Inner, element is %d, startTime is %s, endTime is %s", 
        u32Element, startTimeStr, endTimeStr);
    
    uint16_t command_seri = stRequest.stCommandHead.u32CommandSeri;
    SendDataToDes((uint8_t *)&stRequest, sizeof(REQUESTMEASUREMENTDATA_INNER), SD_DRIVE_ID, SD_CAR_ID);
     // 等待响应
     pthread_mutex_lock(&g_stFrameResponse.mutex);
     g_stFrameResponse.response_received = false;
     g_stFrameResponse.expected_frame_seri = command_seri;
     g_stFrameResponse.expected_emelent = u32Element;
     g_stFrameResponse.response_result = -1;
     pthread_mutex_unlock(&g_stFrameResponse.mutex);


}


void sendSensorStartStopSignal(uint32_t u32Element,uint8_t u8Signal)
{
    SENSORSTARTSTOPCMD_INNER stSensorStartStopCmd;
    stSensorStartStopCmd.stCommandHead.u32Command = SENSOR_START_STOP_INNER;
    stSensorStartStopCmd.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stSensorStartStopCmd.stCommandHead.u32CommandLen = sizeof(SENSORSTARTSTOPCMD_INNER) + 4;
    memcpy(stSensorStartStopCmd.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    stSensorStartStopCmd.u32Element = u32Element;
    stSensorStartStopCmd.u8Signal = u8Signal;
    SendDataToDes((uint8_t *)&stSensorStartStopCmd, sizeof(SENSORSTARTSTOPCMD_INNER), SD_RTU_ID, SD_DRIVE_ID);

}





// 时间戳（毫秒）转换为字符串格式：YYYY-MM-DD HH:MM:SS.sss
void FormatTimeMsToString(uint64_t timestampMs, char* buffer, size_t bufferSize)
{
    if (!buffer || bufferSize < 24) {
        if (buffer && bufferSize > 0) {
            buffer[0] = '\0';
        }
        return;
    }
    
    // 转换为秒和毫秒
    time_t seconds = timestampMs / 1000;
    int milliseconds = timestampMs % 1000;
    
    // 转换为本地时间（线程安全版本）
    struct tm timeinfo;
    localtime_r(&seconds, &timeinfo);
    
    // 格式化为字符串：YYYY-MM-DD HH:MM:SS.sss
    snprintf(buffer, bufferSize, "%04d-%02d-%02d %02d:%02d:%02d.%03d",
             timeinfo.tm_year + 1900,  // 年份从1900开始
             timeinfo.tm_mon + 1,      // 月份0-11
             timeinfo.tm_mday,
             timeinfo.tm_hour,
             timeinfo.tm_min,
             timeinfo.tm_sec,
             milliseconds);
}

// 如果您的时间戳单位不同,可以根据实际情况调整
// 如果时间戳是秒而不是毫秒,使用这个版本：
void FormatTimeSecondsToString(uint64_t timestampSeconds, char* buffer, size_t bufferSize)
{
    if (!buffer || bufferSize < 20) {
        return;
    }
    
    // 转换为本地时间
    struct tm* timeinfo = localtime((time_t*)&timestampSeconds);
    if (!timeinfo) {
        snprintf(buffer, bufferSize, "Invalid time");
        return;
    }
    
    // 格式化为字符串：YYYY-MM-DD HH:MM:SS
    snprintf(buffer, bufferSize, "%04d-%02d-%02d %02d:%02d:%02d",
             timeinfo->tm_year + 1900,
             timeinfo->tm_mon + 1,
             timeinfo->tm_mday,
             timeinfo->tm_hour,
             timeinfo->tm_min,
             timeinfo->tm_sec);
}

// 如果您的时间戳是自定义格式（如从2000年开始）,可以使用这个版本：
void FormatCustomTimeToString(uint64_t customTimestamp, char* buffer, size_t bufferSize)
{
    if (!buffer || bufferSize < 24) {
        return;
    }
    
    // 假设customTimestamp是从2000-01-01开始的毫秒数
    // 先转换为从1970-01-01开始的秒数
    // 2000-01-01 00:00:00 UTC 对应 946684800 秒
    const uint64_t EPOCH_2000_TO_1970 = 946684800ULL;
    
    uint64_t secondsSince1970 = (customTimestamp / 1000) + EPOCH_2000_TO_1970;
    int milliseconds = customTimestamp % 1000;
    
    // 转换为本地时间
    struct tm* timeinfo = localtime((time_t*)&secondsSince1970);
    if (!timeinfo) {
        snprintf(buffer, bufferSize, "Invalid time");
        return;
    }
    
    // 格式化为字符串
    snprintf(buffer, bufferSize, "%04d-%02d-%02d %02d:%02d:%02d.%03d",
             timeinfo->tm_year + 1900,
             timeinfo->tm_mon + 1,
             timeinfo->tm_mday,
             timeinfo->tm_hour,
             timeinfo->tm_min,
             timeinfo->tm_sec,
             milliseconds);
}


static void *adcp_raw_data_processor(void *arg) 
{
    (void)arg;
    while (g_adcpProcessorRunning) 
    {
        pthread_mutex_lock(&g_adcpTaskMutex);
        while (g_adcpTaskQueueCount == 0 && g_adcpProcessorRunning) 
        {
            pthread_cond_wait(&g_adcpTaskCond, &g_adcpTaskMutex);
        }
        if (!g_adcpProcessorRunning) 
        {
            pthread_mutex_unlock(&g_adcpTaskMutex);
            break;
        }
        AdcpRawDataTask task = g_adcpTaskQueue[g_adcpTaskQueueOut];
        g_adcpTaskQueueOut = (g_adcpTaskQueueOut + 1) % ADCP_TASK_QUEUE_SIZE;
        g_adcpTaskQueueCount--;
        pthread_mutex_unlock(&g_adcpTaskMutex);

        if (g_adcpProcessingEnabled) 
        {
            process_adcp_raw_data_task(&task);
        }
        free(task.data);
    }
    return NULL;
}


void init_adcp_raw_data_processor(void) {
    g_adcpProcessorRunning = 1;
    g_adcpProcessingEnabled = 0;
    pthread_create(&g_adcpProcessorThread, NULL, adcp_raw_data_processor, NULL);
}

void deinit_adcp_raw_data_processor(void) {
    g_adcpProcessorRunning = 0;
    pthread_cond_signal(&g_adcpTaskCond);
    pthread_join(g_adcpProcessorThread, NULL);
    // 清理队列中残留的任务
    pthread_mutex_lock(&g_adcpTaskMutex);
    while (g_adcpTaskQueueCount > 0) {
        free(g_adcpTaskQueue[g_adcpTaskQueueOut].data);
        g_adcpTaskQueueOut = (g_adcpTaskQueueOut + 1) % ADCP_TASK_QUEUE_SIZE;
        g_adcpTaskQueueCount--;
    }
    pthread_mutex_unlock(&g_adcpTaskMutex);
}

// 开始测量时调用
void enable_adcp_processing(void) {
    g_adcpProcessingEnabled = 1;
    // 可选：清空旧任务队列,避免处理上一次测量的残留数据
    pthread_mutex_lock(&g_adcpTaskMutex);
    while (g_adcpTaskQueueCount > 0) {
        free(g_adcpTaskQueue[g_adcpTaskQueueOut].data);
        g_adcpTaskQueueOut = (g_adcpTaskQueueOut + 1) % ADCP_TASK_QUEUE_SIZE;
        g_adcpTaskQueueCount--;
    }
    g_adcpTaskQueueIn = g_adcpTaskQueueOut = 0;
    pthread_mutex_unlock(&g_adcpTaskMutex);
    LOG(LOG_DEBUG, "ADCP processing enabled");
}

// 停止测量时调用
void disable_adcp_processing(void) {
    g_adcpProcessingEnabled = 0;
    LOG(LOG_DEBUG, "ADCP processing disabled");
}