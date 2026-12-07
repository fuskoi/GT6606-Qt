#include "tcp_interface.h"
#include "zigbee_Data_proc.h"
#include "log.h"
#include "SL651_2014.h"
#include "CRC.h"
#include <ctype.h>


/**
 * @brief 安全的TCP数据处理,支持多客户端
 */
void TcpDataProc(KFIFO_ID pData)
{
    if (pData == NULL) {
        LOG(LOG_ERROR, "TcpDataProc: null pData parameter");
        return;
    }
    
    if (pData->buffer == NULL) {
        LOG(LOG_ERROR, "TcpDataProc: FIFO buffer is NULL, skipping");
        return;
    }
    
    // 只检查 TCP 是否运行
    if (!g_stTcpConfig.running) {
        LOG(LOG_DEBUG, "TcpDataProc: TCP not running");
        return;
    }
    
    // 检查 FIFO 数据长度
    if (kfifo_len(pData) < sizeof(INNER_COMMUNICATION_HEAD) + 4) {
        LOG(LOG_ERROR, "TcpDataProc: insufficient data in FIFO");
        return;
    }
    
    int up_downflag = 0;
    bool bheadFlag = false;
    uint16_t u16Datalen = 0;
    
    uint8_t *ptempbuffer = NULL;
    uint8_t tempbuffer[MAX_INNER_FRAME_SIZE] = {0};
    INNER_CONMUNICATION stInnerCommunication;
    uint8_t *pContextData = NULL;
    bool dynamic_allocated = false;
    
    // 从FIFO中读取客户端ID和数据
    
    // 读取客户端ID
    uint32_t client_id = 0;
    kfifo_preview(pData, (uint8_t*)&client_id, sizeof(client_id));
    
    // 预览数据包进行验证
    uint8_t preview_buffer[256];
    uint32_t preview_len = (u16Datalen > sizeof(preview_buffer)) ? sizeof(preview_buffer) : u16Datalen;
    
    if (kfifo_preview(pData, preview_buffer, preview_len) != preview_len) {
        LOG(LOG_ERROR, "TcpDataProc: failed to preview data");
        return;
    }
    //LOG(LOG_DEBUG, "Get %d bytes from client %u:",preview_len, client_id);
    //LOG_ARRAY(LOG_DEBUG, preview_buffer, preview_len, "%02x");
    // 跳过客户端ID进行验证
    //int validation_result = ValidateAndSanitizeTcpPacket(preview_buffer + 4, preview_len - 4, false, &clean_len);
    
    // if (validation_result != SUCCESS) {
    //     // 无效数据包,丢弃
    //     uint8_t dummy_buffer[256];
    //     uint32_t discard_len = (u16Datalen > sizeof(dummy_buffer)) ? sizeof(dummy_buffer) : u16Datalen;
    //     kfifo_get(pData, dummy_buffer, discard_len);
    //     LOG(LOG_WARNING, "Discarded %u bytes of invalid data", discard_len);
    //     return;
    //}
    
    // 尝试在KFIFO队列中找到帧头
    // 注意：这里需要跳过客户端ID
   
    bheadFlag = false;
    bheadFlag = uartFindFrameHead(pData, INNER_HEAD2, INNER_HEAD1);
    
    
    if (!bheadFlag) {
        //LOG(LOG_DEBUG, "No frame head found in FIFO");
        return;
    }
    
    
    // 读取帧头
    size_t preview_size = sizeof(INNER_COMMUNICATION_HEAD);
    if (preview_size > sizeof(tempbuffer)) {
        LOG(LOG_ERROR, "TcpDataProc: frame head size too large");
        return;
    }
    
    if (kfifo_preview(pData, tempbuffer, preview_size) != preview_size) {
        LOG(LOG_ERROR, "TcpDataProc: failed to preview frame head");
        return;
    }
    
    // 安全拷贝帧头
    memset(&stInnerCommunication.stInnerHead, 0, sizeof(INNER_COMMUNICATION_HEAD));
    if (preview_size<= sizeof(INNER_COMMUNICATION_HEAD)) 
    {
        memcpy(&stInnerCommunication.stInnerHead, tempbuffer, preview_size );
    } 
    else 
    {
        LOG(LOG_ERROR, "TcpDataProc: frame head size mismatch");
        return;
    }
    
    uint16_t u16ContextLen = stInnerCommunication.stInnerHead.u16DataLen;
    uint16_t frame_len = sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen + sizeof(INNER_COMMUNICATION_TAIL);
    uint16_t total_packet_len = frame_len;
    uint16_t u16fifolen = kfifo_len(pData);
    
    // 更严格的帧长度检查
    if (frame_len > sizeof(tempbuffer) || u16ContextLen > (sizeof(tempbuffer) - sizeof(INNER_COMMUNICATION_HEAD) - sizeof(INNER_COMMUNICATION_TAIL))) 
    {
        LOG(LOG_ERROR, "TcpDataProc: invalid frame length %u or context length %u", frame_len, u16ContextLen);
        // 跳过这个错误帧
        kfifo_get(pData, tempbuffer, sizeof(INNER_COMMUNICATION_HEAD));
        return;
    }
    
    if (u16fifolen < total_packet_len) {
        LOG(LOG_DEBUG, "Incomplete frame in FIFO: have %u, need %u", u16fifolen, total_packet_len);
        return;
    }
    
    // 分配缓冲区
    if (total_packet_len <= sizeof(tempbuffer)) {
        ptempbuffer = tempbuffer;
        dynamic_allocated = false;
    } else {
        ptempbuffer = malloc(total_packet_len);
        if (ptempbuffer == NULL) {
            LOG(LOG_ERROR, "TcpDataProc: malloc error for frame buffer size %u", total_packet_len);
            return;
        }
        dynamic_allocated = true;
    }
    
    // 读取完整的数据包
    if (kfifo_get(pData, ptempbuffer, total_packet_len) != total_packet_len) {
        LOG(LOG_ERROR, "TcpDataProc: failed to read complete frame");
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    //LOG(LOG_DEBUG, "Get %d bytes from TCP:",total_packet_len);
    //LOG_ARRAY(LOG_DEBUG, ptempbuffer, total_packet_len, "%02x");
    // 提取客户端ID（从数据包开始）
    memcpy(&client_id, ptempbuffer, sizeof(client_id));
    
    // 跳过客户端ID和可能的垃圾数据,找到帧开始位置
    uint8_t *frame_start = ptempbuffer;
    
    // CRC校验
    if (u16ContextLen > frame_len - sizeof(INNER_COMMUNICATION_HEAD) - sizeof(INNER_COMMUNICATION_TAIL)) {
        LOG(LOG_ERROR, "TcpDataProc: context length %u exceeds frame boundaries", u16ContextLen);
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    uint16_t u16GenerateCRC = CRC16_Modbus(frame_start + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen);
    uint16_t u16RecCRC = 0;
    
    // 安全拷贝CRC值
    size_t crc_offset = sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen;
    if (crc_offset + sizeof(u16RecCRC) <= frame_len) {
        memcpy(&u16RecCRC, frame_start + crc_offset, sizeof(u16RecCRC));
    } else {
        LOG(LOG_ERROR, "TcpDataProc: CRC offset out of bounds");
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    if (u16GenerateCRC != u16RecCRC) {
        LOG(LOG_ERROR, "TcpDataProc CRC error, Generate CRC is %04x, CRC is %04x", u16GenerateCRC, u16RecCRC);
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    // 时间设置逻辑（仅下行修改）
    if(stInnerCommunication.stInnerHead.u8Source < stInnerCommunication.stInnerHead.u8Dest)
    
    //if(g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        time_t local_time;
        time_t recv_time;
        struct tm recv_tm = {0};
        const int TIME_THRESHOLD = 1;
        BCD_TIME stbcd_time;
        
        memcpy(&stbcd_time, &stInnerCommunication.stInnerHead.stBcdTime, sizeof(BCD_TIME));
        
        // 时间转换
        recv_tm.tm_year = (stbcd_time.u8Year >> 4) * 10 + (stbcd_time.u8Year & 0x0F) + 100;
        recv_tm.tm_mon = (stbcd_time.u8Month >> 4) * 10 + (stbcd_time.u8Month & 0x0F) - 1;
        recv_tm.tm_mday = (stbcd_time.u8Day >> 4) * 10 + (stbcd_time.u8Day & 0x0F);
        recv_tm.tm_hour = (stbcd_time.u8Hour >> 4) * 10 + (stbcd_time.u8Hour & 0x0F);
        recv_tm.tm_min = (stbcd_time.u8Minutes >> 4) * 10 + (stbcd_time.u8Minutes & 0x0F);
        recv_tm.tm_sec = (stbcd_time.u8Second >> 4) * 10 + (stbcd_time.u8Second & 0x0F);
        
        recv_time = mktime(&recv_tm);
        if (recv_time == (time_t)-1) {
            LOG(LOG_ERROR,"Invalid received time, conversion failed");
        } else {
            local_time = time(NULL);
            int time_diff = abs((int)(local_time - recv_time));
            
            LOG(LOG_DEBUG,"Local time: %lld, Received time: %lld, Diff: %d seconds", 
                (long long)local_time, (long long)recv_time, time_diff);
            
            if (time_diff > TIME_THRESHOLD) {
                if(SUCCESS != set_system_time(&stbcd_time)) {
                    LOG(LOG_ERROR,"Set system time failed");
                } else {
                    LOG(LOG_DEBUG,"System time updated (diff: %d seconds)", time_diff);
                }
            } else {
                LOG(LOG_DEBUG,"Time difference (%d seconds) within %d seconds, no update",TIME_THRESHOLD, time_diff);
            }
        }
    }
    
    // 分配上下文数据内存
    if (u16ContextLen == 0 || u16ContextLen > MAX_INNER_FRAME_SIZE) {
        LOG(LOG_ERROR, "TcpDataProc: invalid context length %u", u16ContextLen);
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    pContextData = malloc(u16ContextLen);
    if (pContextData == NULL) {
        LOG(LOG_ERROR, "TcpDataProc: malloc for context data failed, size %u", u16ContextLen);
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    // 安全拷贝上下文数据
    if (sizeof(INNER_COMMUNICATION_HEAD) + u16ContextLen <= frame_len) {
        memcpy(pContextData, frame_start + sizeof(INNER_COMMUNICATION_HEAD), u16ContextLen);
    } else {
        LOG(LOG_ERROR, "TcpDataProc: context data copy out of bounds");
        free(pContextData);
        if (dynamic_allocated) {
            free(ptempbuffer);
        }
        return;
    }
    
    // 处理具体的命令
    SeriverCommandHead stCommandHead;
    memset(&stCommandHead, 0, sizeof(SeriverCommandHead));
    
    if (u16ContextLen >= sizeof(SeriverCommandHead)) 
    {
        memcpy(&stCommandHead, pContextData, sizeof(SeriverCommandHead));
    } 
    else 
    {
        /* 对端每 5s 发的链路心跳只有 4 字节业务数据，构不成命令头，
           属于正常现象：静默忽略，不打 ERROR 以免刷屏 */
        LOG(LOG_DEBUG, "TcpDataProc: short frame (%u bytes) ignored as link heartbeat",
            (unsigned)u16ContextLen);
        free(pContextData);
        if (dynamic_allocated) 
        {
            free(ptempbuffer);
        }
        return;
    }
    
    // 原有的业务逻辑处理
    if(stCommandHead.u32Command == INNER_SET_SUB_DEVICE_CONFIG) {
        if (u16ContextLen >= sizeof(SeriverCommandHead) + sizeof(SetSubDeviceConfig_Inner)) {
            SetSubDeviceConfig_Inner stSetSubDeviceConfig;
            memset(&stSetSubDeviceConfig, 0, sizeof(SetSubDeviceConfig_Inner));
            memcpy(&stSetSubDeviceConfig, pContextData + sizeof(SeriverCommandHead), sizeof(SetSubDeviceConfig_Inner));
            
            Receive_Response_inner stReceive_Response;
            memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
            stReceive_Response.u32RecCommand = stCommandHead.u32Command;
            stReceive_Response.u8Result = (u16GenerateCRC == u16RecCRC) ? SUCCESS : ERROR;
            stReceive_Response.u16RecSeri = stSetSubDeviceConfig.stConfigBody.u16CurrentFrameSeri;
            stReceive_Response.u8Source = stSetSubDeviceConfig.stConfigBody.u8SubDevice;
            stReceive_Response.u8Dest = SD_RTU_ID;
            
            #ifdef DRIVE_DEVICE
            if(stReceive_Response.u8Source == SD_DRIVE_ID) {
                // 发送响应回客户端
                if (client_id > 0 && g_stTcpConfig.mode == TCP_MODE_SERVER) {
                    // 服务端模式：发送回原客户端
                    TcpSendToClient(client_id, (uint8_t*)&stReceive_Response, sizeof(stReceive_Response));
                } else {
                    // 客户端模式或未知客户端
                    SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
                }
            }
            #elif defined(CAR_DEVICE)
            if(stReceive_Response.u8Source == SD_CAR_ID) {
                if (client_id > 0 && g_stTcpConfig.mode == TCP_MODE_SERVER) {
                    TcpSendToClient(client_id, (uint8_t*)&stReceive_Response, sizeof(stReceive_Response));
                } else {
                    SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
                }
            }
            #elif defined(FISH_DEVICE)
            if(stReceive_Response.u8Source == SD_FISH_ID) {
                if (client_id > 0 && g_stTcpConfig.mode == TCP_MODE_SERVER) {
                    TcpSendToClient(client_id, (uint8_t*)&stReceive_Response, sizeof(stReceive_Response));
                } else {
                    SendReceiveResponse_Inner(stReceive_Response, stSetSubDeviceConfig.stConfigBody.u8SubDevice, SD_RTU_ID);
                }
            }
            #endif
        } else {
            LOG(LOG_ERROR, "TcpDataProc: context data too small for SetSubDeviceConfig");
        }
    }
    
    // 判断数据是上行还是下行
    up_downflag = stInnerCommunication.stInnerHead.u8Source > stInnerCommunication.stInnerHead.u8Dest ? UP_FRAME : DOWN_FRAME;
    
    if(up_downflag == DOWN_FRAME) {
        if (u16ContextLen > sizeof(SeriverCommandTail)) {
            RecCommandProc(pContextData, u16ContextLen - sizeof(SeriverCommandTail));
        } else {
            LOG(LOG_ERROR, "TcpDataProc: context data too small for RecCommandProc");
        }
    } else if(up_downflag == UP_FRAME) {
        RecReportProc(pContextData, u16ContextLen);
    }
    
    // 安全释放内存
    if (dynamic_allocated && ptempbuffer != NULL) {
        free(ptempbuffer);
        ptempbuffer = NULL;
    }
    
    if (pContextData != NULL) {
        free(pContextData);
        pContextData = NULL;
    }
}

/**
 * @brief TCP数据接收处理任务函数
 * 
 * 该函数作为独立的任务线程运行,负责从FIFO缓冲区中读取TCP数据并进行处理
 * 
 * @param arg 指向KFIFO_ID类型的数据缓冲区标识符的指针,用于接收TCP数据
 * @return void 无返回值
 */
void tcp_recData_task(void * arg)
{
    KFIFO_ID pData = (KFIFO_ID)arg;
    
    LOG(LOG_INFO, "TCP data processing task started");
    
    // 循环处理TCP数据直到服务停止
    while(g_stTcpConfig.running) 
    {
        // 检查是否有数据需要处理
        uint32_t fifolen = kfifo_len(pData);
        if(fifolen > 0) 
        {
            // 处理TCP数据
            if(g_stTcpConfig.mode == TCP_MODE_SERVER || g_stTcpConfig.mode == TCP_MODE_CLIENT) 
            {
                #ifdef RTU_DEVICE
                DTU_RecDataProc(pData);
                #elif (defined(DRIVE_DEVICE)  || defined(CAR_DEVICE) || defined(FISH_DEVICE))
                TcpDataProc(pData);
                #endif
                
            }
        }
        usleep(10000); // 10ms
    }
    
    LOG(LOG_INFO, "TCP data processing task stopped");
}

bool TcpHasAnyConnection(void)
{
    bool has_conn = false;
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT && g_stTcpConfig.conn_mutex_initialized) {
        pthread_mutex_lock(&g_stTcpConfig.conn_mutex);
        for (int i = 0; i < g_stTcpConfig.target_count; i++) {
            if (g_stTcpConfig.conn_state[i].connected) {
                has_conn = true;
                break;
            }
        }
        pthread_mutex_unlock(&g_stTcpConfig.conn_mutex);
    }
    return has_conn;
}