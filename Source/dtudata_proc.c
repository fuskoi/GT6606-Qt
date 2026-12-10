#include "SL651_2014.h"
#include "simple_measure.h"
#include "CRC.h"
#include "timer_manager.h"
#include "log.h"
#include "sensor_proc.h"
#include "math.h"
#include "Relay.h"
#include "ringfifo.h"
#include "record_data.h"
//#include "PID.h"
#include <sys/reboot.h>
#include "UartProcess.h"
#include "zigbee_Data_proc.h"
#include "task_queue.h"
#include "MeasureStateMachine.h"
#include "WebSeriver.h"
#include "dma_5213.h"
#include "send_queue.h"
#include "Delta_Motor.h"
#include "tcp_interface.h"
#include "traditional_rotator.h"
DI_STATUS_FLAG g_stDIStatusFlag;
bool g_FinalDataisSending = false;

/* 测流是否进行中：按当前测流引擎判断（0=原状态机 1=简化状态机）。
 * 用于拦截测量过程中来自平台的"动铅鱼/动行车"类动作命令，避免与状态机抢电机。 */
#if defined(DRIVE_DEVICE)
static bool MeasureEngineIsBusy(void)
{
    if (g_stTyls_config.u8MeasureEngine == 1)
    {
        return SimpleMeasure_IsRunning();
    }
    return g_measureCtx.is_StartedFlag;
}
#endif




/* 任务参数（CommandProcParam + 其 pData）的统一释放：
   task_queue_add_ex 在入队失败（队列满/已取消）时调用，避免"丢弃即泄漏"（复审 N5） */
static void free_command_param(void *arg)
{
    CommandProcParam *p = (CommandProcParam *)arg;
    if (p == NULL) return;
    free(p->pData);
    free(p);
}

/*
*函数名称:SendWeb_ICD_Data
*函数功能:通过ZIGBEE向服务器发送数据,数据遵守651协议
*输   入:uint8_t u8FunctionCode   功能码 ,uint8_t * pData  需要发送的数据,uint16_t  datalen          需要发送的数据长度
*输   出:无
*返   回:无
*/
void SendWeb_ICD_Data(uint8_t u8FunctionCode, uint8_t * pData, uint16_t datalen, uint8_t u8Source, uint8_t u8Destination)
{
    int u8device = -1;
    int bufferDataLen = 0;
    uint16_t u16CRC = 0;
    uint8_t u8EOF = 0X03;
    uint8_t *buffer = NULL;
    UPFrameHead stUpframehead;
    uint32_t u32FrameTail = 0xffffffff;

    // 参数合法性检查
    if (pData == NULL) {
        return;
    }

    // 内存分配并检查
    buffer = (uint8_t *)malloc(datalen + sizeof(UPFrameHead) + sizeof(DOWNFrametail) + 4);
    if (buffer == NULL) {
        return;  // 内存分配失败
    }

    // 按结构体字段顺序赋值
    stUpframehead.u16SOH = 0x7e7e;
    stUpframehead.u8CentreStaID = g_CenterStationID;
    memcpy(stUpframehead.aRTUID, g_RTUID, sizeof(g_RTUID));
    stUpframehead.u16Password = 0x1234;
    stUpframehead.u8FunctionCode = u8FunctionCode;
    stUpframehead.u8Signature = UP_SIGNATURE;
    get_bcd_time((uint8_t *)&stUpframehead.BCD_time);
    stUpframehead.u8DataStart = 0x02;
    stUpframehead.u16FrameSeri = g_u32CommansSeri++;
    stUpframehead.u16Password = swap_u16(stUpframehead.u16Password);
    stUpframehead.u16FrameSeri = swap_u16(stUpframehead.u16FrameSeri);

    // 计算长度字段
    uint16_t lenField = (datalen + 4 + sizeof(BCD_TIME) + sizeof(uint16_t) + sizeof(uint8_t)) & 0x0fff;
    stUpframehead.u16FlagAndLen = swap_u16(lenField + (0 << 12));

    // 拷贝帧头
    memcpy(buffer, &stUpframehead, sizeof(UPFrameHead));
    memcpy(buffer + sizeof(UPFrameHead), pData, datalen);
    memcpy(buffer + sizeof(UPFrameHead) + datalen, &u32FrameTail, 4);
    memcpy(buffer + sizeof(UPFrameHead) + datalen + 4, &u8EOF, sizeof(u8EOF));

    bufferDataLen = sizeof(UPFrameHead) + datalen + 4 + sizeof(u8EOF);
    u16CRC = CRC16_Modbus(buffer, bufferDataLen);
    memcpy(buffer + bufferDataLen, &u16CRC, sizeof(u16CRC));
    bufferDataLen += sizeof(u16CRC);

    // 判断发送路径
    if ((u8Source == SD_RTU_ID && u8Destination == SD_DRIVE_ID) ||
        (u8Source == SD_DRIVE_ID && u8Destination == SD_CAR_ID) ||
        (u8Source == SD_CAR_ID && u8Destination == SD_FISH_ID)) {
        u8device = g_stDevicelist.ZigBee_down;
    }
    else if ((u8Source == SD_FISH_ID && u8Destination == SD_CAR_ID) ||
             (u8Source == SD_CAR_ID && u8Destination == SD_DRIVE_ID) ||
             (u8Source == SD_DRIVE_ID && u8Destination == SD_RTU_ID)) {
        u8device = g_stDevicelist.ZigBee_up;
    }
    else if (u8Source == SD_RTU_ID && u8Destination == SD_WEB_ID) {
        u8device = g_stDevicelist.DTU;
        LOG(LOG_DEBUG, "Send Data to platform (TCP/4G or DTU)");
        LOG_ARRAY(LOG_DEBUG, buffer, bufferDataLen,"%02x");
    }

    // 发送数据：平台优先 TCP（板载 4G 拨号后）；仅配置了串口 DTU 时才回退 UART
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT && TcpHasAnyConnection()) {
        int ret = SafeTcpSendData(buffer, bufferDataLen);
        if (ret <= 0) {
            LOG(LOG_WARNING, "TCP send failed");
            if (u8Source == SD_RTU_ID && u8Destination == SD_WEB_ID && !IsDtuSerialEnabled()) {
                LOG(LOG_ERROR, "Platform send failed (no serial DTU fallback)");
            } else if (u8device >= 0 && u8device < MAX_UART_NUM
                       && g_stDevicelist.UartList[u8device].i32fd >= 0) {
                ssize_t ret_uart = write(g_stDevicelist.UartList[u8device].i32fd, buffer, bufferDataLen);
                if (ret_uart < 0) {
                    LOG(LOG_ERROR, "Failed to send data via UART");
                }
            }
        }
    } else if (u8Source == SD_RTU_ID && u8Destination == SD_WEB_ID && !IsDtuSerialEnabled()) {
        /* 无串口 DTU：缓存到 TCP 发送路径，待拨号/连上后发出 */
        int ret = SafeTcpSendData(buffer, bufferDataLen);
        if (ret <= 0) {
            LOG(LOG_WARNING, "Platform TCP not ready, frame cached/dropped by SafeTcpSendData");
        }
    } else if (u8device >= 0 && u8device < MAX_UART_NUM
               && g_stDevicelist.UartList[u8device].i32fd >= 0) {
        ssize_t ret = write(g_stDevicelist.UartList[u8device].i32fd, buffer, bufferDataLen);
        if (ret < 0) {
            LOG(LOG_ERROR, "Failed to send data via UART");
        }
    } else {
        LOG(LOG_ERROR, "No valid send path (device=%d)", u8device);
    }

    // 释放内存
    free(buffer);
    // 发送数据并检查返回值
    
}




/*
*函数名称:DTU_RecDataProc
*函数功能:处理DTU接收数据
*输   入:KFIFO_ID pData  存入到缓冲区中的数据
*输   出:
*返   回:SUCCESS - 成功     ERROR  - 错误
*/
int DTU_RecDataProc(KFIFO_ID pData )
{
    
    int nRet = 0;
    DOWNFrameHead stDownFrameHead;
    uint8_t tempbuff[4096] ={0};
    uint32_t u32fifolen = 0;
    uint16_t dataLen = 0;
    bool  bHeadFlag  = false;
    // 新增时间相关变量
    time_t local_time;
    time_t recv_time;
    struct tm recv_tm = {0};
    const int TIME_THRESHOLD = 3; // 1分钟 = 60秒
 
    u32fifolen = kfifo_len(pData);
    if (MAX_FILE_LEN <= u32fifolen )
    {
        LOG(LOG_ERROR,"fifo len %d is out of range (max is %d)",u32fifolen,2000);
        kfifo_clear(pData);
        return ERROR;
    }
    if(u32fifolen <5)
    {
        //LOG(LOG_ERROR,"fifo len %d is not enough 5 bytes",u32fifolen);
        return ERROR;
    }
    kfifo_preview(pData, tempbuff, u32fifolen);
    LOG(LOG_DEBUG,"DTU_RecDataProc first");
    LOG_ARRAY(LOG_DEBUG, tempbuff, u32fifolen,"%02x");
    
    // ===== 增强帧头校验（同步移植自借用断面工程）=====
    // 帧头固定格式：7E7E + 站码(5) + 中心码(1) + 密码(2=0x12 0x34) + 功能码(1)
    // 目的：多帧粘连时"上一帧尾部7E + 本帧头部7E"会被误当成帧头,导致 dataLen 虚大而卡死。
    // 功能码说明：DOWN_EXPAND_CODE(0xF1) = WEB 下发的指令；UP_EXPAND_CODE(0xF2) = WEB 回执,
    //            两者都是合法帧头,都必须放行,否则 WEB 回执永远无法进入后续解析。
    bHeadFlag = false;
    {
        int head_scan_count = 0;
        const int HEAD_SCAN_MAX = 64;   // 最多滑动64字节,防异常数据死循环
        while (kfifo_len(pData) > (int)sizeof(DOWNFrameHead))
        {
            if (!uartFindFrameHead(pData, HEAD1, HEAD2))
                break;                  // 无 7E 7E 帧头

            // 预览候选帧头,校验关键字段
            if (kfifo_preview(pData, tempbuff, sizeof(DOWNFrameHead)) != (unsigned int)sizeof(DOWNFrameHead))
                break;

            bool head_ok = (0 == memcmp(tempbuff + 2, g_RTUID, sizeof(g_RTUID))) &&
                           (tempbuff[7] == g_CenterStationID) &&
                           (tempbuff[8] == 0x12) && (tempbuff[9] == 0x34) &&
                           ((tempbuff[10] == DOWN_EXPAND_CODE) || (tempbuff[10] == UP_EXPAND_CODE));
            if (head_ok)
            {
                bHeadFlag = true;
                break;
            }

            // 校验失败：认为是错位帧头(尾部7E+头部7E),弹出1字节继续找
            uint8_t skip_byte = 0x7e;
            kfifo_get(pData, &skip_byte, 1);
            head_scan_count++;
            if (head_scan_count >= HEAD_SCAN_MAX)
            {
                LOG(LOG_WARNING, "DTU_RecDataProc: frame head validation failed too many times, clearing fifo");
                kfifo_clear(pData);
                return ERROR;
            }
        }
    }

    if(bHeadFlag) 
    {
        kfifo_preview(pData, tempbuff, sizeof(DOWNFrameHead));
        memcpy(&stDownFrameHead,tempbuff,sizeof(DOWNFrameHead));
        
        stDownFrameHead.u16FlagAndLen = swap_u16(stDownFrameHead.u16FlagAndLen);
        dataLen = stDownFrameHead.u16FlagAndLen & 0xfff ;
        LOG(LOG_DEBUG,"dataLen:%d",dataLen);

        /* 一帧的完整长度 = 帧头(23) + [dataLen - BCD时间 - 帧序号 - 特征码 + 帧尾],
           与下面 ContextDataLen 的算法保持一致；不足说明TCP分包还没收全,等待后续数据。 */
        uint32_t u32NeedLen = (uint32_t)sizeof(DOWNFrameHead)
                            + (uint32_t)dataLen
                            - (uint32_t)( sizeof(BCD_TIME) + sizeof(uint16_t) + sizeof(uint8_t) )
                            + (uint32_t)sizeof(DOWNFrametail);
        u32fifolen = kfifo_len(pData);
        LOG(LOG_INFO, "frame assembly: dataLen=%u needLen=%u fifo=%u",
            dataLen, u32NeedLen, u32fifolen);      // 帧头校验时可能已滑动跳过若干字节,重新取实际长度

        if(dataLen == 0 || dataLen > 4095)
        {
            LOG(LOG_ERROR,"WebSeriver Received data len %d out of range, cleared",dataLen);
            kfifo_clear(pData);
            return ERROR;
        }
        if(u32fifolen < u32NeedLen - 4)
        {
            //LOG(LOG_DEBUG,"frame not complete yet(need %u, fifo %u), wait for more data",u32NeedLen,u32fifolen);
            return ERROR;                   // 不消费任何数据,等后续TCP包到达
        }

        kfifo_get(pData, tempbuff, sizeof(DOWNFrameHead) );//取出651头部信息
        if(g_CenterStationID != stDownFrameHead.u8CentreStaID)
        {
            LOG(LOG_ERROR,"Received Center Stationid %02x is not Equal to g_CenterStationID % 02x",stDownFrameHead.u8CentreStaID,g_CenterStationID);
            
            return ERROR;
        }
        if( 0 != memcmp(stDownFrameHead.aRTUID,g_RTUID,sizeof(g_RTUID)))
        {
            LOG(LOG_ERROR,"Received RTUID is not equal to tyls.conf stationID");
            return ERROR;
        }
        if(dataLen == sizeof(BCD_TIME) + sizeof(uint16_t))
        {
            /* 短ACK：帧序号在线上按网络序回传,先换字节序再与本地发送序号比较 */
            uint16_t recv_seri = swap_u16(stDownFrameHead.u16FrameSeri);
            /* 注意：g_u32CommansSeri 在组帧时已经自增，ACK 回来时它通常已是"下一条"序号，
               所以不能做严格相等比较；按"最近 4 条已发送序号"窗口匹配（uint16 自然回绕）。 */
            uint16_t seri_diff = (uint16_t)((uint16_t)g_u32CommansSeri-1 - recv_seri);
            LOG(LOG_DEBUG,"Received WEB ACK seri=%04x, local seri=%04x, diff=%u",
                recv_seri,(uint16_t)g_u32CommansSeri - 1,seri_diff);
            if(seri_diff <= 4)
            {
                if (IsDtuChannelReady())
                    pthread_mutex_lock(&g_lock[g_stDevicelist.DTU]);
                g_RespondFlag = 1;
                if (IsDtuChannelReady())
                    pthread_mutex_unlock(&g_lock[g_stDevicelist.DTU]);
            }
            else
            {
                LOG(LOG_WARNING,"WEB ACK seri mismatch: recv=%04x local=%04x",
                    recv_seri,(uint16_t)g_u32CommansSeri);
            }
            kfifo_get(pData, tempbuff, 2);  //取出CRC
            return  SUCCESS;

        }

        //memcpy(g_RTUID,stDownFrameHead.aRTUID,sizeof(g_RTUID));

        // ==== 时间设置逻辑修改开始 ====
        // 1. 将接收到的BCD时间转换为tm结构体（需根据BCD_TIME定义实现转换）
        // 假设BCD_TIME包含年、月、日、时、分、秒的BCD码,例如：
        recv_tm.tm_year = (stDownFrameHead.BCD_time.u8Year >> 4) * 10 + (stDownFrameHead.BCD_time.u8Year & 0x0F) + 100; // 假设是20xx年
        recv_tm.tm_mon = (stDownFrameHead.BCD_time.u8Month >> 4) * 10 + (stDownFrameHead.BCD_time.u8Month & 0x0F) - 1; // tm_mon从0开始
        recv_tm.tm_mday = (stDownFrameHead.BCD_time.u8Day >> 4) * 10 + (stDownFrameHead.BCD_time.u8Day & 0x0F);
        recv_tm.tm_hour = (stDownFrameHead.BCD_time.u8Hour >> 4) * 10 + (stDownFrameHead.BCD_time.u8Hour & 0x0F);
        recv_tm.tm_min = (stDownFrameHead.BCD_time.u8Minutes >> 4) * 10 + (stDownFrameHead.BCD_time.u8Minutes & 0x0F);
        recv_tm.tm_sec = (stDownFrameHead.BCD_time.u8Second >> 4) * 10 + (stDownFrameHead.BCD_time.u8Second & 0x0F);
        
        // 2. 转换为时间戳
        recv_time = mktime(&recv_tm);
        if (recv_time == (time_t)-1)
        {
            LOG(LOG_ERROR,"Invalid received time, conversion failed");
        }
        else
        {
            // 3. 获取本地当前时间戳
            local_time = time(NULL);
            // 4. 计算时间差（绝对值）
            int time_diff = abs((int)(local_time - recv_time));
            
            //LOG(LOG_DEBUG,"Local time: %lld, Received time: %lld, Diff: %d seconds", 
             //   (long long)local_time, (long long)recv_time, time_diff);
            
            // 5. 超过5分钟才设置系统时间
            if (time_diff > TIME_THRESHOLD)
            {
                if(SUCCESS != set_system_time(&stDownFrameHead.BCD_time))
                {
                    LOG(LOG_ERROR,"Set system time failed");
                }
                else
                {
                    LOG(LOG_DEBUG,"System time updated (diff: %d seconds)", time_diff);
                }
            }
            else
            {
                LOG(LOG_INFO,"Time difference (%d seconds) within %d, no update", TIME_THRESHOLD,time_diff);
            }
        }
        // ==== 时间设置逻辑修改结束 ====

        if(stDownFrameHead.u8DataStart != STX)
        {
            kfifo_clear(pData);
            return ERROR;
        }           
        /* 一帧剩余字节 = 整帧长 - 已取的帧头；必须一次取完，否则残留的 4 字节
           (SeriverCommandTail/EOF/CRC) 会留在 kfifo 里，下次被当成帧头噪声跳过，
           导致后续帧载荷整体偏移 4 字节（远程升级文件被改坏的根因）。 */
        uint16_t restLen = (uint16_t)(u32NeedLen - (uint32_t)sizeof(DOWNFrameHead));
        const uint16_t u16DownTailLen = (uint16_t)(sizeof(DOWNFrametail) + sizeof(SeriverCommandTail));
        if(restLen == 0 || restLen > sizeof(tempbuff) || restLen < u16DownTailLen)
        {
            /* restLen 小于尾部固定开销时做减法会把长度回绕成 ~65530，
               必须在此拦掉（否则 RecCommandProc 会按超大长度解析） */
            LOG(LOG_ERROR,"frame rest len %u out of range (needLen=%u, tail=%u)",
                restLen, u32NeedLen, u16DownTailLen);
            kfifo_clear(pData);
            return ERROR;
        }
        kfifo_get(pData, tempbuff, restLen);
        
        LOG(LOG_INFO,"DTU Received data get  from fifo is  (rest=%u):", restLen);
        LOG_ARRAY(LOG_INFO, tempbuff , restLen, "%02x");    /* 含 SeriverCommandTail + EOF + CRC */

        nRet = RecCommandProc(tempbuff, (uint16_t)(restLen - u16DownTailLen));
        //kfifo_get(pData,tempbuff,sizeof (DOWNFrametail));           // 去掉尾部信息EOF + CRC
    }

    return nRet;
}

#ifdef RTU_DEVICE
/* RTU 侧：拉取目标机(DRIVE/CAR)日志任务
 * 目标机收到 GTE_LOG 后已用 busybox httpd 在 LOG_SERVE_PORT 上提供 log.lg；
 * 本任务延迟等待后 wget 拉取,再交给 ReportLogFileEx 按"分包+回执"流程上送 WEB。
 * 参数 GetLogTaskParam 由 ReportLogFileEx 负责释放（失败时本函数释放）。
 */
void FetchRemoteLogTask(void *arg)
{
    GetLogTaskParam *pLogParam = (GetLogTaskParam *)arg;
    if (pLogParam == NULL) return;

    const char *pTargetIp = GetIPByDeviceID(pLogParam->u8SubdeviceType);
    if (pTargetIp == NULL || pTargetIp[0] == '\0')
    {
        LOG(LOG_ERROR, "FetchRemoteLogTask: unknown subdevice %u", pLogParam->u8SubdeviceType);
        free(pLogParam);
        return;
    }

    /* 等目标机完成日志拷贝 + httpd 启动 */
    sleep(3);

    snprintf(pLogParam->filePath, sizeof(pLogParam->filePath), "%s", LOG_FETCH_FILE);
    remove(pLogParam->filePath);   /* 清掉上次残留,避免把旧日志当成新日志上送 */

    char cmd[256];
    snprintf(cmd, sizeof(cmd), "wget -q http://%s:%d/log.lg -O %s",
             pTargetIp, LOG_SERVE_PORT, pLogParam->filePath);
    LOG(LOG_DEBUG, "FetchRemoteLogTask: cmd=%s", cmd);
    IGNORE_RESULT(system(cmd));

    if (access(pLogParam->filePath, F_OK) != 0)
    {
        LOG(LOG_ERROR, "FetchRemoteLogTask: download log from %s failed", pTargetIp);
        free(pLogParam);
        return;
    }

    LOG(LOG_INFO, "FetchRemoteLogTask: downloaded log from %s, uploading...", pTargetIp);
    task_queue_add(&g_stUartDataTool[g_stDevicelist.DTU].taskQueue,
                   ReportLogFileEx, pLogParam, 0, 30*60*1000);
}
#endif /* RTU_DEVICE */

//下行数据处理
int RecCommandProc(uint8_t *pData,uint16_t dwLength)
{
	int ret = 0;
	uint8_t aStation[12];
	uint32_t u32CommandCode;
    uint32_t paraStartdiff ;
    
    SeriverCommandHead stCommandHead;
    CommandProcParam stCommandPara;
    memset(&stCommandPara,0,sizeof(CommandProcParam));
    memcpy(&stCommandHead,pData,sizeof(SeriverCommandHead));
 
    LOG(LOG_DEBUG,"CommandCodeProc  %d bytes DATA is ",dwLength);
    LOG_ARRAY(LOG_DEBUG,pData,dwLength,"%02x"); 
	if( 0 != memcmp(stCommandHead.au8StationID,g_aStationID,sizeof(aStation)))//站码不匹配,返回错误
	{
        LOG(LOG_ERROR,"Seriver send StationID is not equal to tyls.conf StationID,Seriver send StationID is");
        LOG_ARRAY(LOG_ERROR,stCommandHead.au8StationID,12,"%02x");
		return ERROR;
	}
    
    u32CommandCode = stCommandHead.u32Command;
    paraStartdiff = sizeof(SeriverCommandHead);
    switch (u32CommandCode)
    {
	    case SET_SECTION ://设置断面
            #ifdef RTU_DEVICE
                /* RTU：先本地落盘供界面/开机加载，再转发 DRIVE 执行（DRIVE 未连也不丢本地） */
                ret = SetSectionPara(pData + paraStartdiff, &g_stSection, dwLength - paraStartdiff);
                if (ret == SUCCESS) {
                    ReadSectionPara(&g_stSection);
                    LOG(LOG_INFO, "[断面参数] RTU 本地已保存(旧格式), 测线数=%u",
                        (unsigned)g_stSection.u16SectionNum);
                } else {
                    LOG(LOG_ERROR, "[断面参数] RTU 本地保存失败(旧格式)");
                }
                {
                    int fwd = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);
                    if (fwd != SUCCESS)
                        LOG(LOG_WARNING, "[断面参数] 转发 DRIVE 失败(旧格式, 本地%s)",
                            ret == SUCCESS ? "已保存" : "未保存");
                }
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                ret = SetSectionPara(pData +  paraStartdiff,&g_stSection,dwLength - paraStartdiff );
                if(ret == SUCCESS)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                else
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,DEAL_TIMEOUT,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                
                pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                ReadSectionPara(&g_stSection);
                pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
               
            #endif
            LOG(LOG_DEBUG,"Recevie CommandCode is SET_SECTION,SetSectionPara ret is %s",ret == 0 ? "success" : "fail");
            
            
	    break;

        case SET_SECTION_NEW ://设置断面(新)
            #ifdef RTU_DEVICE
                /* RTU：与四川 SEC 一致，本地 duanmian_new.data + 内存，再转发 DRIVE */
                ret = SetSectionPara_new(pData + paraStartdiff, &g_stSection_new,
                                         dwLength - paraStartdiff);
                if (ret == SUCCESS) {
                    ReadSectionPara_new(&g_stSection_new);
                    LOG(LOG_INFO, "[断面参数] RTU 本地已保存, 测线数=%u",
                        (unsigned)g_stSection_new.u16SectionNum);
                } else {
                    LOG(LOG_ERROR, "[断面参数] RTU 本地保存失败");
                }
                {
                    int fwd = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);
                    if (fwd != SUCCESS)
                        LOG(LOG_WARNING, "[断面参数] 转发 DRIVE 失败(本地%s)",
                            ret == SUCCESS ? "已保存" : "未保存");
                }
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                ret = SetSectionPara_new(pData +  paraStartdiff,&g_stSection_new,dwLength - paraStartdiff );
                if(ret == SUCCESS)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                else
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,DEAL_TIMEOUT,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                
                pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                ReadSectionPara_new(&g_stSection_new);
                pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
               
            #endif
            LOG(LOG_DEBUG,"Recevie CommandCode is SET_SECTION,SetSectionPara_new ret is %s",ret == 0 ? "success" : "fail");
            
            
	    break;
        case GOTO_MOUNT_POS:        //跳转到拉偏位置
        LOG(LOG_DEBUG,"Recevie CommandCode is GOTO_MOUNT_POS");  
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
                
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                {
                    /* 简化状态机启用时，直接用非阻塞状态机去拉偏位置 */
                    if (g_stTyls_config.u8MeasureEngine == 1 && !SimpleMeasure_IsRunning())
                    {
                        Goto_Mount_pos *pMount = (Goto_Mount_pos *)pData;

                        if (pMount != NULL)
                        {
                            LOG(LOG_DEBUG, "GOTO_MOUNT_POS: 简化状态机执行, 车 %d cm / 鱼 %d cm",
                                pMount->i32CarAimPos, pMount->u16FishAimPos);
                            SimpleMeasure_GotoMount(pMount->i32CarAimPos, (int32_t)pMount->u16FishAimPos);
                            SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                            break;
                        }
                    }

                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) 
                        break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData , pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL; 

                
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, (void *)Goto_Mount_posHandler, pstCommandParatemp, 0,15*60*1000,
                                    free_command_param); 
                }
                

            #endif

        break;
        case SET_DRIVER_STATE:
        {
            #ifdef RTU_DEVICE
                ret = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);  // RTU设备收到数据后,直接转发给控制主机
            #elif defined(DRIVE_DEVICE)
                LOG(LOG_DEBUG, "SET_DRIVER_STATE");
                CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) 
                        break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData , pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL; 

                
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, (void *)SetDriverStateTask, pstCommandParatemp, 0,15*60*1000,
                                    free_command_param); 
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
            #endif
        }
        break;

        break;

		case SET_CALBEWAY://设置缆道参数

            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
                //SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,ret,SD_RTU_ID,SD_WEB_ID);
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_CALBEWAY,SetCablewayPara ret is %s",ret == 0 ? "success" : "fail");
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                ret = SetCablewayPara(pData +  paraStartdiff,&g_stSetCableway,dwLength - paraStartdiff );
                
                if(ret == SUCCESS)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                else
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,DEAL_TIMEOUT,DEAL_TIMEOUT,SD_DRIVE_ID,SD_RTU_ID);
                }
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_CALBEWAY,SetCablewayPara ret is %s",ret == 0 ? "success" : "fail");
                pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                ReadCablewayPara(&g_stSetCableway);
                pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                
                sync();
                reboot(RB_AUTOBOOT);
            #endif

		break;
		case SET_AUTO_MEASURE://设置自动测量参数
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_AUTO_MEASURE,SetAutoMeasurePara ret is %s",ret != 0 ? "success" : "fail");
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                ret = SetAutoMeasurePara(pData +  paraStartdiff,&g_stAutoMeasure,dwLength - paraStartdiff );
                if(ret == SUCCESS)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                }
                else
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,DEAL_TIMEOUT,DEAL_TIMEOUT,SD_DRIVE_ID,SD_RTU_ID);
                }
                pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                ReadAutoMeasurePara(&g_stAutoMeasure);
                pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DTU].logic_mutex);
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_AUTO_MEASURE,SetAutoMeasurePara ret is %s",ret == 0 ? "success" : "fail");
            #endif
            
            
			
		break;
		case SWICH_CTRL_MODE://切换控制模式
            LOG(LOG_DEBUG,"Recevie CommandCode is SWICH_CTRL_MODE");  
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
                
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) 
                        break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData , pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL; 

                
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, (void *)SwitchoperaMode, pstCommandParatemp, 0,15*60*1000,
                                    free_command_param); 
                }
                

            #endif   
              
                
        
            
		break;

		case RESTART ://重启
            
            
            LOG(LOG_DEBUG,"Recevie CommandCode is RESTART,device is %02x",pData[paraStartdiff] );
            #ifdef RTU_DEVICE
                if(pData[paraStartdiff] == RTU)     
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_RTU_ID,SD_WEB_ID);
                    sleep(1);
                    ReStart(pData +  paraStartdiff);//重启RTU
                }
                else
                {
                    ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
                }
                
            #elif defined(DRIVE_DEVICE)
                if(pData[paraStartdiff] == CAR)//服务器端的逻辑定义,重启小车即重启驱动器主机和重启小车
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                    ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
                    sleep(1);
                    ReStart(pData +  paraStartdiff);//重启驱动器
                }
                else
                {
                    ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
                }
            #elif defined(CAR_DEVICE)   //服务器端无此设备,重启驱动器的同时重启小车
                if(pData[paraStartdiff] == CAR)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                    sleep(1);
                    ReStart(pData +  paraStartdiff);//重启车
                    
                }
                else if(pData[paraStartdiff] == FISH)
                {
                    ret = SendDataToDes(pData,dwLength,SD_CAR_ID,SD_FISH_ID);
                }

            #elif defined(FISH_DEVICE)  //这个重启铅鱼里面的主机
                if(pData[paraStartdiff] == FISH)
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_FISH_ID,SD_CAR_ID);
                    sleep(1);
                    ReStart(pData +  paraStartdiff);//重启铅鱼
                }
            #endif
            
            
        
		break;

		case UP_FISH://收起铅鱼
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果.
                //控制驱动主机处理数据是在zigbee端口
                g_workmode = MEASURE_MODE;
                if (MeasureEngineIsBusy())
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,IS_RUNNING,IS_RUNNING,SD_CAR_ID,SD_RTU_ID);
                }
                else
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) 
                        break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL; 

                
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, Fish_up, pstCommandParatemp, 0,15*60*1000,
                                    free_command_param); 
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                    //thread_pool_submit(g_threadpool,Fish_up_proc,false,fish_up_cancel,true);      
                }
            #endif
            
            LOG(LOG_DEBUG,"Recevie CommandCode is UP_FISH,Fish_up ret is %d",ret);
            

		break;
		case VERI_CTRI_BACK_NOW://水平立即回仓

            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果
            {
                CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                if (!pstCommandParatemp) 
                    break;
                
                memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                
                // 深拷贝所有数据（关键修改）
                pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                if (pstCommandParatemp->u16datalen > 0) 
                {
                    pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                    if (!pstCommandParatemp->pData) 
                    {
                        free(pstCommandParatemp);
                        break;
                    }
                    memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                } 
                else 
                {
                    pstCommandParatemp->pData = NULL;
                }
                
                pstCommandParatemp->u8ActionType = START_SIGNAL; 
                g_workmode = MEASURE_MODE;
                task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, Car_Goback_Home,pstCommandParatemp,0, 30*60*1000,
                                    free_command_param); 
                SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
            }   
             #endif
            LOG(LOG_DEBUG,"Recevie CommandCode is VERI_CTRI_BACK_NOW,Car_Goback_Home ret is %d",ret);
            

		break;

		case CURR_POS_NCS_SPEED://当前位置非接触式测流
            #ifdef DRIVE_DEVICE
            {
                SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                   SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                CommandProcParam *pstParam = malloc(sizeof(CommandProcParam));
                if (!pstParam) break;
                memset(pstParam, 0, sizeof(CommandProcParam));
                pstParam->u16datalen = dwLength - paraStartdiff;
                if (pstParam->u16datalen > 0) {
                    pstParam->pData = malloc(pstParam->u16datalen);
                    if (!pstParam->pData) { free(pstParam); break; }
                    memcpy(pstParam->pData, pData + paraStartdiff, pstParam->u16datalen);
                }
                pstParam->u8ActionType = START_SIGNAL;
                task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                               CurrPosNcsSpeedTask, pstParam, 0, 30 * 60 * 1000);
            }
            #endif
		break;

		case CURR_POS_MUDS_START://当前位置开始测沙
		break;

		case CURR_POS_MUDS_END ://当前位置结束测沙
		break;
        
		case CURR_POS_RATATOR_START://当前位置转子流速仪开始测流
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果   
                LOG(LOG_DEBUG,"Recevie CommandCode is CURR_POS_RATATOR_START,Rotator_manuMeasureStart");
                
                
                stCommandPara.pData = pData +  paraStartdiff;
                stCommandPara.u16datalen = dwLength - paraStartdiff;
                stCommandPara.u8ActionType = START_SIGNAL;
                //task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue, (void *)Rotator_manuMeasureStart,&stCommandPara,0, 30*60*1000); 
                SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                #elif defined(CAR_DEVICE)
            

                
            #endif
                   
		break;
		case CURR_POS_RATATOR_END://当前位置转子流速仪结束测流
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果  
                
                stCommandPara.pData = pData +  paraStartdiff;
                stCommandPara.u16datalen = dwLength - paraStartdiff; 
                stCommandPara.u8ActionType = STOP_SIGNAL;
                //task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue, (void *)Rotator_manuMeasureStop,&stCommandPara,0, 30*60*1000); 
                SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                ResetRotatorValue(NULL);
                LOG(LOG_DEBUG,"Recevie CommandCode is CURR_POS_RATATOR_END,Rotator_manuMeasureStop ret is %s",ret  ? "fail" : "success");
            
            #elif defined(CAR_DEVICE)

            #endif
    
		break;
		case CURR_POS_ADCP_SPEED://当前位置单波束测流
		break;
		case CAR_VERI_MOVE://运行车水平运动
        #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
        ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果  
                {
                    /* 测流中拒绝平台/RNFB 直接动车，避免与测流状态机抢电机 */
                    if (MeasureEngineIsBusy())
                    {
                        LOG(LOG_WARNING, "CAR_VERI_MOVE rejected: measurement in progress");
                        SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, ERROR, NO_ERROR, SD_CAR_ID, SD_RTU_ID);
                        break;
                    }
                    // 创建自包含的参数结构（不依赖外部内存）
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                    if (pstCommandParatemp->u16datalen > 0) {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                    } else {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;

                    LOG(LOG_DEBUG, "CAR_VERI_MOVE: len=%u ptr=%p", 
                    pstCommandParatemp->u16datalen, pstCommandParatemp->pData);

                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    (void *)CarMovetoAim,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                }

            #endif
        break;
		case FISH_HERO_MOVE://铅鱼垂直运动
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果  

                {
                    /* 测流中拒绝平台/RNUD 直接动铅鱼，避免与测流状态机抢电机 */
                    if (MeasureEngineIsBusy())
                    {
                        LOG(LOG_WARNING, "FISH_HERO_MOVE rejected: measurement in progress");
                        SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, ERROR, NO_ERROR, SD_CAR_ID, SD_RTU_ID);
                        break;
                    }
                    // 创建自包含的参数结构（不依赖外部内存）
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                    if (pstCommandParatemp->u16datalen > 0) {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                    } else {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;

                    LOG(LOG_DEBUG, "FISH_HERO_MOVE: len=%u ptr=%p", 
                    pstCommandParatemp->u16datalen, pstCommandParatemp->pData);
        
                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    (void *) (void *)FishMovetoAim,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,ERROR,SD_CAR_ID,SD_RTU_ID);
                }

            #endif
            
            

		break;
		case SET_CAR_CONFIG://设置运行车本地配置文件
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果 
            LOG(LOG_DEBUG,"Recevie CommandCode is SET_CAR_CONFIG");
                        /* 深拷贝：异步任务不能引用 RecCommandProc 的栈变量（复审 C8 / Required-4） */
            {
                CommandProcParam *pstParam = malloc(sizeof(CommandProcParam));
                if (!pstParam) break;
                memset(pstParam, 0, sizeof(*pstParam));
                pstParam->u16datalen = (dwLength > 7) ? (uint16_t)(dwLength - 7) : 0;
                pstParam->u8ActionType = START_SIGNAL;
                if (pstParam->u16datalen > 0)
                {
                    pstParam->pData = malloc(pstParam->u16datalen);
                    if (!pstParam->pData) { free(pstParam); break; }
                    memcpy(pstParam->pData, pData, pstParam->u16datalen);
                }
                if (task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                      SetCarConfig, pstParam, 0, 30*60*1000,
                                      free_command_param) != 0)
                {
                    /* 入队失败：参数已释放，必须回错误结果，否则平台一直等 */
                    SendExecutionResult(SET_CAR_CONFIG, stCommandHead.u32CommandSeri,
                                        ERROR, DEAL_TIMEOUT, SD_DRIVE_ID, SD_RTU_ID);
                }
            } 
            #endif
		break;
		case SET_FISH_CONFIG://设置铅鱼本地配置文件
           #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,直接转发
                ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
            #elif defined(CAR_DEVICE)  //直接转发
                ret = SendDataToDes(pData,dwLength,SD_CAR_ID,SD_FISH_ID);
            #elif defined(FISH_DEVICE) //
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_FISH_CONFIG");
                                /* 深拷贝：异步任务不能引用 RecCommandProc 的栈变量（复审 C8 / Required-4） */
                {
                    CommandProcParam *pstParam = malloc(sizeof(CommandProcParam));
                    if (!pstParam) break;
                    memset(pstParam, 0, sizeof(*pstParam));
                    pstParam->u16datalen = (dwLength > 7) ? (uint16_t)(dwLength - 7) : 0;
                    pstParam->u8ActionType = START_SIGNAL;
                    if (pstParam->u16datalen > 0)
                    {
                        pstParam->pData = malloc(pstParam->u16datalen);
                        if (!pstParam->pData) { free(pstParam); break; }
                        memcpy(pstParam->pData, pData, pstParam->u16datalen);
                    }
                    if (task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                          SetFishConfig, pstParam, 0, 30*60*1000,
                                          free_command_param) != 0)
                    {
                        SendExecutionResult(SET_FISH_CONFIG, stCommandHead.u32CommandSeri,
                                            ERROR, DEAL_TIMEOUT, SD_DRIVE_ID, SD_RTU_ID);
                    }
                } 
            #endif

		break;
		case GET_CAR_CONFIG://获取运行车本地配置文件(已经废弃了)
            
            
		break;
		case GET_FISH_CONFIG://获取铅鱼本地配置文件（已经废弃了）
            

		break;
		case GET_STAMPLE_CTRL://取样控制（未使用）
		break;
        case SICHUAN_MEA_SM_INNER:     //四川规约：RTU 下发的测流要素(1转子/2雷达/3一起)
        {
            #if defined(DRIVE_DEVICE)
            {
                if (dwLength < sizeof(SeriverCommandHead) + 1)
                {
                    LOG(LOG_ERROR, "SICHUAN_MEA_SM 帧过短(%u)", (unsigned)dwLength);
                    break;
                }
                const uint8_t mode = pData[sizeof(SeriverCommandHead)];
                SimpleMeasure_SetSensorMode(mode);
                SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, SUCCESS, NO_ERROR,
                                    SD_DRIVE_ID, SD_RTU_ID);
            }
            #endif
            break;
        }

        case SICHUAN_MEA_PLAN_INNER:   //四川规约：RTU 下发的测流方案(简化状态机)
        {
            #if defined(DRIVE_DEVICE)
            {
                if (dwLength < sizeof(SICHUAN_MEA_PLAN_PKT))
                {
                    LOG(LOG_ERROR, "SICHUAN_MEA_PLAN 帧过短(%u < %u)，丢弃",
                        (unsigned)dwLength, (unsigned)sizeof(SICHUAN_MEA_PLAN_PKT));
                    break;
                }
                SICHUAN_MEA_PLAN_PKT *pPlanIn = (SICHUAN_MEA_PLAN_PKT *)pData;
                LOG(LOG_DEBUG, "收到四川测流方案: %u 条测线, 水位 %u cm",
                    pPlanIn->plan.line_num, pPlanIn->plan.water_level_cm);
                if (SimpleMeasure_SetPlan(&pPlanIn->plan) == SUCCESS)
                {
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                }
                else
                {
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, (uint8_t)ERROR, PARAM_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                }
            }
            #endif
            break;
        }

        case ADD_MEASURE: // 加测控制
            {
                #ifdef RTU_DEVICE  // RTU设备收到数据后,判断水位,转发给控制主机,将发送成功的结果返回给服务器
                {
                    /* 协议体：water(4 字节,cm) + SpeedCtrl(1 字节)
                       平台未指定水位时下发 1000000（=10000.00m）作为哨兵值，
                       这里替换成 RTU 本地水位计实测值后再转发给 DRIVE，
                       否则 DRIVE 会拿 1000000 当水位，最终上报成 10000.00m。 */
                    if (dwLength >= paraStartdiff + 4)
                    {
                        uint32_t wl = 0;
                        memcpy(&wl, pData + paraStartdiff, 4);

                        if (wl == 1000000)
                        {
                            uint32_t local_wl = g_u32waterLevel;
                            memcpy(pData + paraStartdiff, &local_wl, 4);
                            g_WebSendWaterLevel = local_wl;
                            LOG(LOG_INFO, "ADD_MEASURE: 平台水位=1000000(未指定),替换为本地水位 %u cm",
                                local_wl);
                        }
                        else
                        {
                            g_WebSendWaterLevel = wl;
                            LOG(LOG_DEBUG, "ADD_MEASURE: 水位=%u cm", wl);
                        }

                        if (dwLength >= paraStartdiff + 5)
                        {
                            LOG(LOG_DEBUG, "ADD_MEASURE: SpeedCtrl=%u(0=按配置 1=NCS 2=转子 3=走航ADCP)",
                                pData[paraStartdiff + 4]);
                        }
                    }

                    ret = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);
                    if (ret!= 0) 
                    {
                        LOG(LOG_ERROR, "SendDataToDes failed, ret = %d", ret);
                    }
                }
                #elif defined(DRIVE_DEVICE) // 控制主机收到数据后,解析数据,并回复执行结果 
                {
                    // 创建自包含的参数结构（不依赖外部内存）
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;

                    //LOG(LOG_DEBUG, "ADD_MEASURE: len=%u ptr=%p", 
                    //pstCommandParatemp->u16datalen, pstCommandParatemp->pData);
        
                    // 提交任务（按 MEASURE_ENGINE 选择测流引擎：0=原状态机 1=简化状态机）
                    LOG(LOG_DEBUG, "[自动加测指令] 测流方式： %s", g_stTyls_config.u8MeasureEngine == 0?"流沙一体综合测流":"简单测流");

                    /* 已经在测量中：不再叠加一次测流，回 IS_RUNNING 让上层知道。
                       注意：不能用 g_measureCtx.state 判断——枚举里 STATE_CAR_GOHOME=0，
                       全局零初始化后 state 不等于 STATE_IDLE，会误判成"正在测量" */
                    if (SimpleMeasure_IsRunning() || g_measureCtx.is_StartedFlag)
                    {
                        LOG(LOG_WARNING, "[自动加测指令] 已有测流在进行，忽略本次加测");
                        if (pstCommandParatemp->pData) free(pstCommandParatemp->pData);
                        free(pstCommandParatemp);
                        SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                            IS_RUNNING, IS_RUNNING, SD_DRIVE_ID, SD_RTU_ID);
                        break;
                    }

                    int add_ret = task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    (g_stTyls_config.u8MeasureEngine == 1) ? SimpleMeasureTask : Add_measure_task,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);

                    /* 回执：入队失败（参数已释放）必须回错误，否则平台以为加测已受理 */
                    if (add_ret == 0)
                    {
                        SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                            SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                    }
                    else
                    {
                        LOG(LOG_ERROR, "[自动加测指令] 任务入队失败,已回错误结果");
                        SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                            ERROR, DEAL_TIMEOUT, SD_DRIVE_ID, SD_RTU_ID);
                    }
                }
        
                #else
                {
                    LOG(LOG_WARNING, "ADD_MEASURE command not handled: unknown device type");
                }
                #endif

                break;
            }
		case TOUCH_GROUND://触底
		break;
		case SET_MANU_MODE_SPEED://设置手动模式速度
		break;
		case GET_MANU_MODE_SPEED://获取手动模式速度	
	    break;
        case EMERGENCE_STOP://紧急停止
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果    
                LOG(LOG_DEBUG,"[下行命令处理] 收到紧急停止指令！！！");

                /* 简化状态机启用时直接中止：急停不能走 FINISH 收尾（会去收鱼/回车，
                   产生新的运动），必须停住并复位状态机 */
                if (g_stTyls_config.u8MeasureEngine == 1)
                {
                    LOG(LOG_INFO, "EMERGENCE_STOP: 简化状态机直接中止(不做收尾)");
                    SimpleMeasure_Abort();
                }

                SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                pthread_t cmdprocid;
                if(SUCCESS == pthread_create(&cmdprocid,NULL,emergency_stop_handler,NULL))
                {
                    LOG(LOG_INFO,"pthread id %d start success!",getpid());
                    
                }
            #endif
            break;
        case UPDATE_SOFTWARE://更新软件
        {
            /*
             * 下行：UPDATE_SOFTWARE = 命令头(24) + u8SubdeviceType(1) + UpdateSoftwareHead + 固件数据
             * 采用借用断面的方案A（RTU 缓存整包固件 + httpd 让目标机 wget 拉取）：
             *   1) RTU  : 接收所有目标的固件包,统一缓存；目标为 RTU 时本机替换程序,
             *             目标为下级设备时缓存到 /firmware_cache,起 busybox httpd 后下发"拉取通知",
             *             目标机 wget 拉取并升级,最终由目标机回 REPORT_RESULT；
             *   2) DRIVE: 目标为 DRIVE -> 本地处理（含识别拉取通知）；目标为 CAR -> 继续转发；
             *   3) CAR  : 目标为 CAR -> 本地处理（含识别拉取通知）；
             *   4) 目标非法 -> 立即回 DEVICE_NOT_EXIST,避免服务器一直等不到回复。
             */
            
            if (dwLength <= paraStartdiff)
            {
                LOG(LOG_ERROR, "UPDATE_SOFTWARE: data too short, len=%u", dwLength);
                #ifdef RTU_DEVICE
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_RTU_ID, SD_WEB_ID);
                #elif defined(DRIVE_DEVICE)
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_DRIVE_ID, SD_RTU_ID);
                #elif defined(CAR_DEVICE)
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri, DATA_LENGTH_ERROR, DATA_LENGTH_ERROR, SD_CAR_ID, SD_DRIVE_ID);
                #endif
                break;
            }

            uint8_t u8TargetDevice = pData[paraStartdiff];
            LOG(LOG_DEBUG, "Recevie CommandCode is UPDATE_SOFTWARE,UPDATE_SOFTWARE target device is %u", u8TargetDevice);

            /* 整帧深拷贝交给目标处理任务（升级包必须保留命令头） */
            CommandProcParam *taskParam = malloc(sizeof(CommandProcParam));
            if (!taskParam)
            {
                LOG(LOG_ERROR, "UPDATE_SOFTWARE: malloc task param failed");
                break;
            }
            memset(taskParam, 0, sizeof(CommandProcParam));
            taskParam->u16datalen = dwLength;
            taskParam->u8ActionType = START_SIGNAL;
            taskParam->pData = malloc(dwLength);
            if (!taskParam->pData)
            {
                LOG(LOG_ERROR, "UPDATE_SOFTWARE: malloc task data failed");
                free(taskParam);
                break;
            }
            memcpy(taskParam->pData, pData, dwLength);

            #ifdef RTU_DEVICE
                /* 方案A：RTU 接收所有目标的固件包并统一缓存。
                   目标为 RTU -> 本机替换程序；目标为下级设备 -> 缓存到 /firmware_cache,
                   起 httpd 后向目标机下发"拉取通知",由目标机 wget 拉取升级。 */
                LOG(LOG_INFO, "UPDATE_SOFTWARE: RTU caching firmware, target=%u", u8TargetDevice);
                task_queue_add(&g_stUartDataTool[g_stDevicelist.DTU].taskQueue,
                               ProcessUpgradePacket, taskParam, 0, 30*60*1000);
            #elif defined(DRIVE_DEVICE)
                if (u8TargetDevice == SD_DRIVE_ID)
                {
                    /* 目标是驱动主机：本地处理（逐包数据 或 RTU下发的固件拉取通知） */
                    LOG(LOG_INFO, "UPDATE_SOFTWARE: handle on local DRIVE");
                    task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                                   ProcessUpgradePacket, taskParam, 0, 30*60*1000);
                }
                else if (u8TargetDevice == SD_CAR_ID)
                {
                    /* 目标是车内主机：转发（方案A下这里只会转发RTU的固件拉取通知） */
                    ret = SendDataToDes(pData, dwLength, SD_DRIVE_ID, SD_CAR_ID);
                    if (ret == ERROR)
                    {
                        LOG(LOG_ERROR, "UPDATE_SOFTWARE: forward to CAR failed");
                    }
                    if (taskParam->pData) free(taskParam->pData);
                    free(taskParam);
                }
                else
                {
                    LOG(LOG_ERROR, "UPDATE_SOFTWARE: invalid target device %u", u8TargetDevice);
                    if (taskParam->pData) free(taskParam->pData);
                    free(taskParam);
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                        DEVICE_NOT_EXIST, DEVICE_NOT_EXIST, SD_DRIVE_ID, SD_RTU_ID);
                }
            #elif defined(CAR_DEVICE)
                if (u8TargetDevice == SD_CAR_ID)
                {
                    /* 目标是车内主机：本地处理（逐包数据 或 RTU下发的固件拉取通知） */
                    LOG(LOG_INFO, "UPDATE_SOFTWARE: handle on local CAR");
                    task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                   ProcessUpgradePacket, taskParam, 0, 30*60*1000);
                }
                else
                {
                    /* 本工程无铅鱼主机,其余目标一律回设备不存在 */
                    LOG(LOG_ERROR, "UPDATE_SOFTWARE: invalid target device %u", u8TargetDevice);
                    if (taskParam->pData) free(taskParam->pData);
                    free(taskParam);
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                        DEVICE_NOT_EXIST, DEVICE_NOT_EXIST, SD_CAR_ID, SD_DRIVE_ID);
                }
            #endif
            break;
        }

        case SEND_FINAL_DATA:
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
            ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果  SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
            
            ProcFinalResult(pData +  paraStartdiff,dwLength - paraStartdiff);
            LOG(LOG_DEBUG,"Recevie CommandCode is SEND_FINAL_DATA,SendExecutionResult");
            #endif
            break;
        case GTE_LOG:
        {
            /*
             * 下行：GTE_LOG = 命令头(24) + u8SubdeviceType + u8LogLevel
             * 逻辑与借用断面工程一致：
             *   RTU  : 目标为RTU   -> 本机读 log.lg 分包上报,逐包等 WEB 的 WEB_REPORT_GETLOG 回执；
             *          目标为下级机 -> 下发 GTE_LOG 让目标机起 httpd 提供 log.lg,
             *                         RTU 稍后 wget 拉取,再统一分包上报给 WEB。
             *   DRIVE: 目标为DRIVE -> 起 httpd 提供本机 log.lg 供 RTU 拉取；目标为CAR -> 继续转发。
             *   CAR  : 目标为CAR   -> 起 httpd 提供本机 log.lg 供 RTU 拉取。
             */
            if (dwLength < (uint16_t)sizeof(GETDEVICELOG))
            {
                /* 兼容只带命令头的老格式GTE_LOG：按"取RTU日志、等级0"处理 */
                LOG(LOG_WARNING, "GTE_LOG: data too short(%u < %u), treat as RTU/level0",
                    dwLength, (unsigned)sizeof(GETDEVICELOG));
            }

            GETDEVICELOG stGetLog;
            memset(&stGetLog, 0, sizeof(stGetLog));
            if (dwLength >= (uint16_t)sizeof(GETDEVICELOG))
            {
                memcpy(&stGetLog, pData, sizeof(GETDEVICELOG));
            }
            else
            {
                stGetLog.u8SubdeviceType = SD_RTU_ID;
                stGetLog.u8LogLevel = 0;
            }

            uint8_t u8LogTarget = stGetLog.u8SubdeviceType;
            uint8_t u8LogLevel  = stGetLog.u8LogLevel;
            LOG(LOG_DEBUG, "Recevie CommandCode is GTE_LOG, target=%u level=%u", u8LogTarget, u8LogLevel);

            #ifdef RTU_DEVICE
                if (u8LogTarget == SD_RTU_ID)
                {
                    /* 本机日志：分包上报WEB + 逐包等回执 */
                    GetLogTaskParam *pLogParam = malloc(sizeof(GetLogTaskParam));
                    if (pLogParam == NULL)
                    {
                        LOG(LOG_ERROR, "GTE_LOG: malloc param failed");
                        break;
                    }
                    memset(pLogParam, 0, sizeof(GetLogTaskParam));
                    pLogParam->u8SubdeviceType = SD_RTU_ID;
                    pLogParam->u8LogLevel = u8LogLevel;
                    snprintf(pLogParam->filePath, sizeof(pLogParam->filePath), "%s", LOG_FILE);
                    task_queue_add(&g_stUartDataTool[g_stDevicelist.DTU].taskQueue,
                                   ReportLogFileEx, pLogParam, 0, 30*60*1000);
                }
                else if (u8LogTarget == SD_DRIVE_ID || u8LogTarget == SD_CAR_ID)
                {
                    /* 下级设备日志：先下发GTE_LOG让目标机起httpd,再入队wget拉取任务 */
                    ret = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);
                    if (ret == ERROR)
                    {
                        LOG(LOG_ERROR, "GTE_LOG: forward to DRIVE failed");
                    }

                    GetLogTaskParam *pLogParam = malloc(sizeof(GetLogTaskParam));
                    if (pLogParam == NULL)
                    {
                        LOG(LOG_ERROR, "GTE_LOG: malloc param failed");
                        break;
                    }
                    memset(pLogParam, 0, sizeof(GetLogTaskParam));
                    pLogParam->u8SubdeviceType = u8LogTarget;
                    pLogParam->u8LogLevel = u8LogLevel;
                    snprintf(pLogParam->filePath, sizeof(pLogParam->filePath), "%s", LOG_FETCH_FILE);
                    task_queue_add(&g_stUartDataTool[g_stDevicelist.DTU].taskQueue,
                                   FetchRemoteLogTask, pLogParam, 0, 30*60*1000);
                }
                else
                {
                    LOG(LOG_ERROR, "GTE_LOG: invalid target device %u", u8LogTarget);
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                        DEVICE_NOT_EXIST, DEVICE_NOT_EXIST, SD_RTU_ID, SD_WEB_ID);
                }
            #elif defined(DRIVE_DEVICE)
                if (u8LogTarget == SD_DRIVE_ID)
                {
                    /* 本机命中：起 httpd 提供 log.lg,供 RTU wget 拉取。
                       task_queue 要求 arg 非 NULL 才执行回调,故传占位参数,ServeLogFile 内部释放 */
                    CommandProcParam *pServeParam = malloc(sizeof(CommandProcParam));
                    if (pServeParam != NULL)
                    {
                        memset(pServeParam, 0, sizeof(CommandProcParam));
                        pServeParam->u8ActionType = START_SIGNAL;
                        task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                                       ServeLogFile, pServeParam, 0, 5*60*1000);
                    }
                }
                else if (u8LogTarget == SD_CAR_ID)
                {
                    ret = SendDataToDes(pData, dwLength, SD_DRIVE_ID, SD_CAR_ID);
                }
                else
                {
                    LOG(LOG_ERROR, "GTE_LOG: invalid target device %u", u8LogTarget);
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                        DEVICE_NOT_EXIST, DEVICE_NOT_EXIST, SD_DRIVE_ID, SD_RTU_ID);
                }
            #elif defined(CAR_DEVICE)
                if (u8LogTarget == SD_CAR_ID)
                {
                    /* 本机命中：起 httpd 提供 log.lg,供 RTU wget 拉取（占位参数同上） */
                    CommandProcParam *pServeParam = malloc(sizeof(CommandProcParam));
                    if (pServeParam != NULL)
                    {
                        memset(pServeParam, 0, sizeof(CommandProcParam));
                        pServeParam->u8ActionType = START_SIGNAL;
                        task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                       ServeLogFile, pServeParam, 0, 5*60*1000);
                    }
                }
                else
                {
                    LOG(LOG_ERROR, "GTE_LOG: invalid target device %u", u8LogTarget);
                    SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                        DEVICE_NOT_EXIST, DEVICE_NOT_EXIST, SD_CAR_ID, SD_DRIVE_ID);
                }
            #endif
            break;
        }

        case WEB_REPORT_GETLOG:   //服务器对日志上报每包的 GETLOGREPORT 回执
        {
            /* GETLOGREPORT: 命令头(24) + u8SubdeviceType(1) + u8LogLevel(1) + u16PacketSeri(2) = 28字节 */
            if (dwLength >= (uint16_t)(sizeof(SeriverCommandHead) + sizeof(uint8_t) + sizeof(uint8_t) + sizeof(uint16_t)))
            {
                GETLOGREPORT *pLogRpt = (GETLOGREPORT *)(pData);
                LOG(LOG_DEBUG, "Recevie CommandCode is WEB_REPORT_GETLOG,DATA IS len is %d ",sizeof(GETLOGREPORT));
                LOG_ARRAY(LOG_DEBUG,(uint8_t *)pLogRpt,sizeof(GETLOGREPORT),"%02x");
                uint16_t pktSeri = pLogRpt->PacketSeri;
                LOG(LOG_DEBUG, "WEB_REPORT_GETLOG: subDev=%u level=%u pktSeri=%u",
                    pLogRpt->u8SubdeviceType, pLogRpt->u8LogLevel, pktSeri);
                /* 唤醒日志上报线程(RTU 侧 ReportLogFileEx 正在等该包号的回执) */
                LogReportHandleAck(pktSeri);
            }
            break;
        }

        case SET_ROTATOR_PARA://设置转子参数
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果 

                ret = SetRotatorpara(pData +  paraStartdiff,&g_stRotatorConfig,dwLength - paraStartdiff);
                LOG(LOG_DEBUG,"Recevie CommandCode is SET_ROTATOR_PARA,SetRotatorpara ret is %s",ret == 0 ? "success" : "fail");
                sync();
                ReadRotatorConfig(&g_stRotatorConfig);
                LOG(LOG_DEBUG,"g_stRotatorConfig avlue  is %.04f,bvlue  is %.04f,nvlue  is %d",g_stRotatorConfig.fa_value,g_stRotatorConfig.fb_value,g_stRotatorConfig.u16n_value);
                SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
            #endif
            break;
            
        case GOTO_ORIGINAL_POS:         //上升并且回到原点
            LOG(LOG_DEBUG,"Recevie CommandCode is GOTO_ORIGINAL_POS");
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果.
                //控制驱动主机处理数据是在zigbee端口
                if (MeasureEngineIsBusy())
                {
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,IS_RUNNING,IS_RUNNING,SD_CAR_ID,SD_RTU_ID);
                }
                else
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) 
                        break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength - paraStartdiff;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData + paraStartdiff, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL; 

                
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue, up_go_home, pstCommandParatemp, 0,15*60*1000,
                                    free_command_param); 
                    SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_CAR_ID,SD_RTU_ID);
                    //thread_pool_submit(g_threadpool,Fish_up_proc,false,fish_up_cancel,true);      
                }
            #endif
            

        break;
        case PAUSE_CONTINUE_MEASURE: //暂停继续
        LOG(LOG_DEBUG,"Recevie CommandCode is PAUSE_CONTINUE_MEASURE");
        #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
            ret = SendDataToDes(pData,dwLength,SD_RTU_ID,SD_DRIVE_ID);
        #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果.
            {
                uint8_t action = (dwLength > paraStartdiff) ? pData[paraStartdiff] : 0;

                /* 先回执：停止/暂停动作里可能涉及电机、UART，放在收数线程里做一旦被阻塞
                   就再也发不出执行结果（之前"点停止没有反应"就是这个原因）。
                   实际动作统一交给任务队列的 Pause_continue_task 异步执行。 */
                SendExecutionResult(u32CommandCode, stCommandHead.u32CommandSeri,
                                    SUCCESS, NO_ERROR, SD_DRIVE_ID, SD_RTU_ID);

                LOG(LOG_DEBUG, "PAUSE_CONTINUE_MEASURE: action=%u simple_running=%d legacy_running=%d 已回执，转任务执行",
                    action, SimpleMeasure_IsRunning(),
                    g_measureCtx.is_StartedFlag);

                CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                if (!pstCommandParatemp)
                    break;

                memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                pstCommandParatemp->u16datalen = 1;
                pstCommandParatemp->pData = malloc(1);
                if (pstCommandParatemp->pData == NULL)
                {
                    free(pstCommandParatemp);
                    break;
                }
                pstCommandParatemp->pData[0] = action;
                pstCommandParatemp->u8ActionType = NO_SIGNAL;

                task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                               Pause_continue_task, pstCommandParatemp, 0, 15 * 60 * 1000,
                                    free_command_param);
            }
            
        #endif
        break;
        case REMESURE_SINGLE_LINE://重新测量单垂线
        break;

        case  GET_SUB_DEVICE_CONFIG:        //获取子设备配置文件
            stCommandPara.pData = pData;
            stCommandPara.u16datalen = dwLength;
            stCommandPara.u8ActionType = START_SIGNAL;
            LOG(LOG_DEBUG,"GET_SUB_DEVICE_CONFIG DEVICE is %d",pData[paraStartdiff]);
            #ifdef RTU_DEVICE  //RTU设备收到数据后,直接转发给控制主机,将发送成功的结果返回给服务器
                if(stCommandPara.pData[paraStartdiff] == SD_RTU_ID)
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;


                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    GetSubDeviceConfigHandler,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                }
                else
                {
                    ret = SendDataToDes(pData,dwLength ,SD_RTU_ID,SD_DRIVE_ID);
                }

                
            #elif defined(DRIVE_DEVICE)//控制主机收到数据后,解析数据,并回复执行结果 
                if(stCommandPara.pData[paraStartdiff] == SD_DRIVE_ID)
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;


                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    GetSubDeviceConfigHandler,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                }
                else
                {
                    ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
                }
                
            #elif defined(CAR_DEVICE)
                if(stCommandPara.pData[paraStartdiff] == SD_CAR_ID)
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;


                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                    GetSubDeviceConfigHandler,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                }
                else
                {
                    ret = SendDataToDes(pData,dwLength,SD_CAR_ID,SD_FISH_ID);
                }
                
            #elif defined(FISH_DEVICE) 
                if(stCommandPara.pData[paraStartdiff] == SD_FISH_ID)
                {
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;


                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                                    GetSubDeviceConfigHandler,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                }
                
            #endif



            LOG(LOG_DEBUG,"Recevie CommandCode is GET_SUB_DEVICE_CONFIG"); 

        break;

        case SET_SUB_DEVICE_CONFIG:
        {
            stCommandPara.pData = pData;
            stCommandPara.u16datalen = dwLength;
            stCommandPara.u8ActionType = START_SIGNAL;
            LOG(LOG_DEBUG,"Recevie CommandCode is SET_SUB_DEVICE_CONFIG,SET_SUB_DEVICE_CONFIG DEVICE is %d",pData[paraStartdiff]);
            
            CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
            if (!pstCommandParatemp) 
            {
                LOG(LOG_ERROR,"malloc CommandProcParam error");
                break;
            }
            
            
            memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
            
            // 深拷贝所有数据（关键修改）
            pstCommandParatemp->u16datalen = dwLength;
            if (pstCommandParatemp->u16datalen > 0) 
            {
                pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                if (!pstCommandParatemp->pData) 
                {
                    LOG(LOG_ERROR, "malloc error");
                    free(pstCommandParatemp);
                    break;
                }
                memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
            } 
            else 
            {
                pstCommandParatemp->pData = NULL;
            }
            
            pstCommandParatemp->u8ActionType = START_SIGNAL;


            // 提交任务
            task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                            SetSubDeviceConfigHandler,
                            pstCommandParatemp,  // 传递 CommandProcParam 指针
                            0,
                            300 * 60 * 1000,
                                    free_command_param);
        }
        break;

        case CTRL_SEARCH_LIGHT:
        {
            uint8_t lightstate = pData[paraStartdiff];
            LOG(LOG_DEBUG, "RECEIVE Command CTRL_SEARCH_LIGHT %s",lightstate == 0x01 ? "ON" : "OFF"); 
            ret = Searchlight_Ctrl(lightstate);
            SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_RTU_ID,SD_WEB_ID);
        }
        break;

        case CTRL_WARNING_SPEEKER:
        {
            uint8_t portstate = pData[paraStartdiff];
            uint8_t portseri = pData[paraStartdiff+1];
            LOG(LOG_DEBUG, "RECEIVE Command CTRL_WARNING_SPEEKER,Speeker port %d %s",portseri,portstate == 0x01 ? "ON" : "OFF");
            ret = Warning_Speaker_Ctrl(pData[paraStartdiff],pData[paraStartdiff+1]);
            SendExecutionResult(u32CommandCode,stCommandHead.u32CommandSeri,SUCCESS,NO_ERROR,SD_RTU_ID,SD_WEB_ID);
        }
        break;


    
        case INNER_START_STOP:  // 内部启动停止
            LOG(LOG_DEBUG, "RECEIVE Command INNER_START_STOP");
            #ifdef RTU_DEVICE
                ret = SendDataToDes(pData, dwLength, SD_RTU_ID, SD_DRIVE_ID);  // RTU设备收到数据后,直接转发给控制主机
            #elif defined(DRIVE_DEVICE)
                ret = SendDataToDes(pData, dwLength, SD_DRIVE_ID, SD_CAR_ID);  // 控制主机收到数据后,转发给运行车
            #elif defined(CAR_DEVICE)
            {
                // 解析数据
                if (dwLength <= paraStartdiff)
                {
                    LOG(LOG_ERROR, "INNER_START_STOP: frame too short (%u <= %u)", dwLength, paraStartdiff);
                    break;
                }
                uint32_t u32BodyLen = (uint32_t)(dwLength - paraStartdiff);
                uint8_t *pDataBase  = (uint8_t *)malloc(u32BodyLen);
                if (pDataBase == NULL)
                {
                    LOG(LOG_ERROR, "INNER_START_STOP: malloc %u bytes failed", u32BodyLen);
                    break;
                }
                memcpy(pDataBase, pData + paraStartdiff, u32BodyLen);
                uint8_t *pDataPtr = pDataBase;

                /* 固定前缀: 起点距4 + 深度1 + 要素4 + 要素数2 + 启停1 = 12 */
                if (u32BodyLen < 12)
                {
                    LOG(LOG_ERROR, "INNER_START_STOP: body too short (%u < 12)", u32BodyLen);
                    free(pDataBase);
                    break;
                }
  
                // 先提取基础信息（不包括params指针指向的数据）
                uint32_t u32StartDistence;
                uint8_t u8Deepth;
                uint32_t u32Element;
                uint16_t u16ElementCount;
                uint8_t u8Start_stop_signal;
                
                memcpy(&u32StartDistence, pDataPtr, 4);
                pDataPtr += 4;
                
                u8Deepth = *pDataPtr;   //深度
                pDataPtr += 1;
                
                memcpy(&u32Element, pDataPtr, 4);       //元素
                pDataPtr += 4;
                
                memcpy(&u16ElementCount, pDataPtr, 2);  //获取元素个数
                pDataPtr += 2;
                
                memcpy(&u8Start_stop_signal, pDataPtr, 1);  //  启动/停止
                LOG(LOG_DEBUG, "u32StartDistence: %d, u8Deepth: %d, u32Element: %d, u16ElementCount: %d, u8Start_stop_signal: %d",
                    u32StartDistence, u8Deepth, u32Element, u16ElementCount, u8Start_stop_signal);
                pDataPtr += 1;
                if(u8Start_stop_signal == START_SIGNAL)
                {
                    g_stSensorSMContext.ncs_state = NCS_STATE_IDLE;
                }
                else if(u8Start_stop_signal == STOP_SIGNAL)
                {
                    g_stSensorSMContext.ncs_state = NCS_STATE_STOPPED;
                }
                
                if(u32Element & NCS)    //有非接触式测流
                {
                    // 回复接收
                    Receive_Response_inner stReceive_Response;
                    memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                    stReceive_Response.u32RecCommand = u32CommandCode;
                    stReceive_Response.u32Element = u32Element;   /* 回显请求的要素掩码，驱动侧按掩码校验应答 */
                    stReceive_Response.u8Result = SUCCESS;
                    stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                    stReceive_Response.u8Source = SD_CAR_ID;
                    stReceive_Response.u8Dest = SD_DRIVE_ID;
                    SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);

                    // 检查要素数量是否超过限制
                    if (u16ElementCount > 10) {
                        LOG(LOG_ERROR, "Too many elements (%d), maximum is 10", u16ElementCount);
                        u16ElementCount = 10; // 限制为最大值
                    }
                    
                    // 分配主结构体内存
                    Start_stop_signal_inner *pSignal = malloc(sizeof(Start_stop_signal_inner));
                    if (!pSignal) 
                    {
                        LOG(LOG_ERROR, "Memory allocation failed for Start_stop_signal_inner");
                        free(pDataBase);
                        break;
                    }
                    
                    // 填充基础字段
                    pSignal->u32StartDistence = u32StartDistence;
                    pSignal->u8Deepth = u8Deepth;
                    pSignal->u32Element = NCS;
                    pSignal->u16ElementCount = 1;
                    pSignal->u8Start_stop_signal = u8Start_stop_signal;
                    LOG(LOG_DEBUG, " CAR DEVICE PROC Send_Start_stop_signal_cmd: %d", u8Start_stop_signal);
                    // 为params分配内存
                    pSignal->params = malloc(u16ElementCount * sizeof(Element_Param));
                    if (!pSignal->params) 
                    {
                        LOG(LOG_ERROR, "Memory allocation failed for params");
                        free(pSignal);
                        free(pDataBase);
                        break;
                    }
                    
                    uint32_t element = 0;   //  要处理的元素

                    // 解析每个要素的信息,要素是NCS的,复制要素信息到psignal中,不是NCS的,则忽略
                    for (int i = 0; i < u16ElementCount; i++) 
                    {
                        /* 剩余字节不足一个 Element_Param 时停止解析，避免短帧越界读 */
                        if ((uint32_t)(pDataPtr - pDataBase) + sizeof(Element_Param) > u32BodyLen)
                        {
                            LOG(LOG_ERROR, "INNER_START_STOP: element %d truncated (remain %u < %u), stop parsing",
                                i,
                                u32BodyLen - (uint32_t)(pDataPtr - pDataBase),
                                (unsigned)sizeof(Element_Param));
                            break;
                        }
                        memcpy(&element, pDataPtr, 4);
                        // 要素类型                       
                        if(element == NCS)
                        {
                            
                            memcpy(&pSignal->params[i].u32ElementType, pDataPtr, 4);
                            pDataPtr += 4;
                        
                            // 启动停止信号
                            pSignal->params[i].u8StartStopSignal = *pDataPtr;
                            pDataPtr += 1;
                            
                            // 开始时间 (6字节BCD时间)
                            memcpy(pSignal->params[i].startTime, pDataPtr, 6);
                            pDataPtr += 6;
                            
                            // 结束时间 (6字节BCD时间)
                            memcpy(pSignal->params[i].endTime, pDataPtr, 6);
                            pDataPtr += 6;
                            
                            // 测量时长
                            memcpy(&pSignal->params[i].u16MeasureTime, pDataPtr, 2);
                            pDataPtr += 2;

                        }
                        else
                        {
                            LOG(LOG_DEBUG,"NO NCS,SKIP");
                            pDataPtr += sizeof(Element_Param);
                        }
                        
                    }
                   
                    // 更新传感器状态机上下文
                    pthread_mutex_lock(&g_stSensorSMContext.mutex);

                    // 检查要素数量是否超过限制
                    if (u16ElementCount > 10) {
                        LOG(LOG_WARNING, "Element count exceeds structure limit, truncating to 10");
                        u16ElementCount = 10;
                    }
                    
                    
                    LOG(LOG_DEBUG, "DEAL  NCS DATA SUCCESS 1");
                    

                    pthread_mutex_unlock(&g_stSensorSMContext.mutex);
                    

                    // 添加执行任务（注意：pSignal若为动态分配,需确认生命周期,避免野指针）
                    CommandProcParam *stParam = malloc(sizeof(CommandProcParam));
                    if (stParam) 
                    {
                        memset(stParam, 0, sizeof(CommandProcParam));
                        /* 只拷贝结构体头：本模块没有任何代码读取 params 数组
                           （handle_simple_ncs_state 等只读 u32Element/u8Start_stop_signal）。
                           若把 params 数组一起 memcpy 进只有 20 字节的 signal_info，
                           会越界写紧跟其后的 u8SedimentLoopCount / u8SDepthTempLoopCount
                           和 pthread_mutex_t，使下一次 lock 永久阻塞、TCP 收数线程卡死。 */
                        stParam->u16datalen = sizeof(Start_stop_Sensor_Signal);
                        stParam->pData = malloc(stParam->u16datalen);
                        if (stParam->pData == NULL)
                        {
                            LOG(LOG_ERROR, "Memory allocation failed for start/stop param data");
                            free(stParam);
                        }
                        else
                        {
                            /* 任务侧按 Start_stop_Sensor_Signal 解析（u32Element + 启停位），
                               这里必须按同一布局写，否则会把"起点距"当成要素掩码 */
                            Start_stop_Sensor_Signal *pTaskSignal = (Start_stop_Sensor_Signal *)stParam->pData;
                            memset(pTaskSignal, 0, stParam->u16datalen);
                            pTaskSignal->u32Element = pSignal->u32Element;
                            pTaskSignal->u8Start_stop_signal = pSignal->u8Start_stop_signal;
                            stParam->u8ActionType = START_SIGNAL;

                            memcpy(&g_stSensorSMContext.signal_info, pSignal, sizeof(Start_stop_signal_inner));
                            g_stSensorSMContext.signal_info.params = NULL;   /* 不留悬垂指针 */

                            task_queue_add(
                                &g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                                Inner_start_stop_proc_task,
                                stParam,
                                0,
                                30 * 60 * 1000
                            );
                        }
                    }
                    else 
                    {
                        LOG(LOG_ERROR, "Memory allocation failed for CommandProcParam");
                    }

                    /* 任务里已持有自己的副本，这里统一释放，避免每次启停泄漏一块 */
                    free(pSignal->params);
                    free(pSignal);
                    


                }
                free(pDataBase);    /* 解析缓冲：无论成功/失败都释放（原代码 free 的是被前移的 pDataPtr） */
                //ret = SendDataToDes(pData, dwLength, SD_CAR_ID, SD_FISH_ID);   // 运行车收到数据后,转发给铅鱼
                
            }
                
            #elif defined(FISH_DEVICE)
            {
                if (dwLength <= paraStartdiff || (uint32_t)(dwLength - paraStartdiff) < 12)
                {
                    LOG(LOG_ERROR, "INNER_START_STOP(FISH): frame too short (%u)", dwLength);
                    break;
                }
                
                // 解析数据
                uint8_t *pDataPtr  = (uint8_t * )malloc(dwLength - paraStartdiff);
                memcpy(pDataPtr, pData + paraStartdiff, dwLength - paraStartdiff);
                
                // 先提取基础信息（不包括params指针指向的数据）
                uint32_t u32StartDistence;
                uint8_t u8Deepth;
                uint32_t u32Element;
                uint16_t u16ElementCount;
                uint8_t u8Start_stop_signal;
                
                memcpy(&u32StartDistence, pDataPtr, 4);
                pDataPtr += 4;
                
                u8Deepth = *pDataPtr;
                pDataPtr += 1;
                
                memcpy(&u32Element, pDataPtr, 4);
                pDataPtr += 4;
                
                memcpy(&u16ElementCount, pDataPtr, 2);
                pDataPtr += 2;
                memcpy(&u8Start_stop_signal, pDataPtr, 1);
                pDataPtr += 1;
                LOG(LOG_DEBUG, "u32StartDistence: %d, u8Deepth: %d, u32Element: %d, u16ElementCount: %d, u8Start_stop_signal: %d",
                    u32StartDistence, u8Deepth, u32Element, u16ElementCount, u8Start_stop_signal);
                
                // 检查要素数量是否超过限制
                if (u16ElementCount > 10) {
                    LOG(LOG_ERROR, "Too many elements (%d), maximum is 10", u16ElementCount);
                    u16ElementCount = 10; // 限制为最大值
                }
                
                // 分配主结构体内存
                Start_stop_signal_inner *pSignal = malloc(sizeof(Start_stop_signal_inner));
                if (!pSignal) 
                {
                    LOG(LOG_ERROR, "Memory allocation failed for Start_stop_signal_inner");
                    break;
                }
                
                // 填充基础字段
                pSignal->u32StartDistence = u32StartDistence;
                pSignal->u8Deepth = u8Deepth;
                pSignal->u32Element = u32Element;
                pSignal->u16ElementCount = u16ElementCount;
                pSignal->u8Start_stop_signal = u8Start_stop_signal;
                
                // 为params分配内存
                pSignal->params = malloc(u16ElementCount * sizeof(Element_Param));
                if (!pSignal->params) 
                {
                    LOG(LOG_ERROR, "Memory allocation failed for params");
                    free(pSignal);
                    break;
                }
                
                // 解析每个要素的信息
                for (int i = 0; i < u16ElementCount; i++) 
                {
                    // 要素类型
                    memcpy(&pSignal->params[i].u32ElementType, pDataPtr, 4);
                    pDataPtr += 4;
                    
                    // 启动停止信号
                    pSignal->params[i].u8StartStopSignal = *pDataPtr;
                    pDataPtr += 1;
                    
                    // 开始时间 (6字节BCD时间)
                    memcpy(pSignal->params[i].startTime, pDataPtr, 6);
                    pDataPtr += 6;
                    
                    // 结束时间 (6字节BCD时间)
                    memcpy(pSignal->params[i].endTime, pDataPtr, 6);
                    pDataPtr += 6;
                    
                    // 测量时长
                    memcpy(&pSignal->params[i].u16MeasureTime, pDataPtr, 2);
                    pDataPtr += 2;
                }
                
                // 更新传感器状态机上下文
                pthread_mutex_lock(&g_stSensorSMContext.mutex);

                // 检查要素数量是否超过限制
                if (u16ElementCount > 10) {
                    LOG(LOG_WARNING, "Element count exceeds structure limit, truncating to 10");
                    u16ElementCount = 10;
                }

                // 复制基础字段
                 g_stSensorSMContext.signal_info.u32StartDistence = pSignal->u32StartDistence;
                g_stSensorSMContext.signal_info.u8Deepth = pSignal->u8Deepth;
                g_stSensorSMContext.signal_info.u32Element = pSignal->u32Element;
                g_stSensorSMContext.signal_info.u16ElementCount = u16ElementCount;
                g_stSensorSMContext.signal_info.u8Start_stop_signal = pSignal->u8Start_stop_signal;

                // // 关键修复：为params分配内存（先释放旧内存,避免泄漏）
                // if (g_stSensorSMContext.signal_info.params != NULL) {
                //     free(g_stSensorSMContext.signal_info.params);
                //     g_stSensorSMContext.signal_info.params = NULL;
                // }
                if (u16ElementCount > 0) {
                    g_stSensorSMContext.signal_info.params = malloc(u16ElementCount * sizeof(Element_Param));
                    if (g_stSensorSMContext.signal_info.params == NULL) {
                        LOG(LOG_ERROR, "Failed to allocate memory for signal params");
                        pthread_mutex_unlock(&g_stSensorSMContext.mutex);
                        return ERROR; // 分配失败需退出,避免后续访问NULL
                    }
                }

                // 复制要素参数（最多10个）
                for (int i = 0; i < u16ElementCount && i < 10; i++) {
                    // 此时params已分配内存,可安全访问
                    g_stSensorSMContext.signal_info.params[i].u32ElementType = pSignal->params[i].u32ElementType;
                    g_stSensorSMContext.signal_info.params[i].u8StartStopSignal = pSignal->params[i].u8StartStopSignal;
                    memcpy(g_stSensorSMContext.signal_info.params[i].startTime, pSignal->params[i].startTime, 6);
                    memcpy(g_stSensorSMContext.signal_info.params[i].endTime, pSignal->params[i].endTime, 6);
                    g_stSensorSMContext.signal_info.params[i].u16MeasureTime = pSignal->params[i].u16MeasureTime;
                }

                pthread_mutex_unlock(&g_stSensorSMContext.mutex);
                LOG(LOG_DEBUG,"Copy Signal Info Success");

                // 回复接收
                Receive_Response_inner stReceive_Response;
                memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                stReceive_Response.u32RecCommand = u32CommandCode;
                stReceive_Response.u32Element = u32Element;
                stReceive_Response.u8Result = SUCCESS;
                stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                stReceive_Response.u8Source = SD_FISH_ID;
                stReceive_Response.u8Dest = SD_DRIVE_ID;
                SendReceiveResponse_Inner(stReceive_Response, SD_FISH_ID, SD_CAR_ID);




                CommandProcParam *stParam = malloc(sizeof(CommandProcParam));
                if (stParam) 
                {
                    memset(stParam, 0, sizeof(CommandProcParam));
                    // 若pSignal是临时变量,需复制数据而非直接赋值指针（避免野指针）
                    // 此处假设pSignal生命周期足够长,或已在别处确保有效性
                    
                    
                    /* 同 CAR 分支：任务侧按 Start_stop_Sensor_Signal 解析，
                       必须按同一布局写；同时只更新 signal_info 头，避免越界写到 mutex */
                    stParam->u16datalen = sizeof(Start_stop_Sensor_Signal);
                    stParam->pData = malloc(stParam->u16datalen);
                    if (stParam->pData == NULL)
                    {
                        LOG(LOG_ERROR, "Memory allocation failed for start/stop param data");
                        free(stParam);
                    }
                    else
                    {
                        Start_stop_Sensor_Signal *pTaskSignal = (Start_stop_Sensor_Signal *)stParam->pData;
                        memset(pTaskSignal, 0, stParam->u16datalen);
                        pTaskSignal->u32Element = pSignal->u32Element;
                        pTaskSignal->u8Start_stop_signal = pSignal->u8Start_stop_signal;
                        stParam->u8ActionType = START_SIGNAL;

                        memcpy(&g_stSensorSMContext.signal_info, pSignal, sizeof(Start_stop_signal_inner));
                        g_stSensorSMContext.signal_info.params = NULL;

                        task_queue_add(
                            &g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                            Inner_start_stop_proc_task,
                            stParam,
                            0,
                            30 * 60 * 1000
                        );
                    }
                }
                else 
                {
                    // 释放分配的内存
                    free(pSignal->params);
                    free(pSignal);
                    free(pDataPtr);
                    LOG(LOG_ERROR, "Memory allocation failed for CommandProcParam");
                    }
            }
            #endif
            break;

    
        case INNER_RECEIVE_RESPONSE_DOWN:       //接收响应（内部通信）
        {
            
            Receive_Response_inner stReceive_Response;
            memcpy(&stReceive_Response,pData + paraStartdiff,sizeof(Receive_Response_inner));
            LOG(LOG_DEBUG,"INNER_RECEIVE_RESPONSE_DOWN,seri:%d,result:%s,source:%d,dest:%d",stReceive_Response.u16RecSeri,stReceive_Response.u8Result==0?"success":"fail",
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
                    g_stFrameResponse.response_emelent = stReceive_Response.u32Element;  /* 必须回填，否则发送侧要素校验永远不通过 */
                    pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                }
                pthread_mutex_unlock(&g_stFrameResponse.mutex);
            }
            else
            {
                SendDataToDes(pData,dwLength,stReceive_Response.u8Source,stReceive_Response.u8Dest); 
            }
            
            #elif defined(DRIVE_DEVICE)
                if(stReceive_Response.u8Dest == SD_DRIVE_ID)
                {
                    pthread_mutex_lock(&g_stFrameResponse.mutex);
                    // 检查是否是当前等待的帧序号
                    if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                    {
                        g_stFrameResponse.response_received = true;
                        g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                        g_stFrameResponse.response_emelent = stReceive_Response.u32Element;  /* 必须回填，否则发送侧要素校验永远不通过 */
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
                        g_stFrameResponse.response_emelent = stReceive_Response.u32Element;  /* 必须回填，否则发送侧要素校验永远不通过 */
                        pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                    }
                    pthread_mutex_unlock(&g_stFrameResponse.mutex);
                }
                else
                {
                    SendDataToDes(pData,dwLength,stReceive_Response.u8Source,stReceive_Response.u8Dest); 
                }

            #elif defined(FISH_DEVICE)
                if(stReceive_Response.u8Dest == SD_FISH_ID)
                {
                    pthread_mutex_lock(&g_stFrameResponse.mutex);
                    // 检查是否是当前等待的帧序号
                    if (stReceive_Response.u16RecSeri == g_stFrameResponse.expected_frame_seri) 
                    {
                        g_stFrameResponse.response_received = true;
                        g_stFrameResponse.response_result = stReceive_Response.u8Result;  // 0=成功
                        g_stFrameResponse.response_emelent = stReceive_Response.u32Element;  /* 必须回填，否则发送侧要素校验永远不通过 */
                        pthread_cond_signal(&g_stFrameResponse.cond);  // 唤醒发送线程
                    }
                    pthread_mutex_unlock(&g_stFrameResponse.mutex);
                }
                else
                {
                    LOG(LOG_DEBUG,"Received Response dest error");
                }


            #endif
            
            
            

        }
        break;
        case INNER_SET_SUB_DEVICE_CONFIG:       //设置子设备配置文件（内部）    
            stCommandPara.pData = pData;
            stCommandPara.u16datalen = dwLength;
            stCommandPara.u8ActionType = START_SIGNAL;
            LOG(LOG_DEBUG,"Recevie CommandCode is INNER_SET_SUB_DEVICE_CONFIG,INNER_SET_SUB_DEVICE_CONFIG DEVICE is %d",pData[paraStartdiff]);
            
            Receive_Response_inner stReceive_Response;
            memset(&stReceive_Response,0,sizeof(Receive_Response_inner));
            SetSubDeviceConfig_Inner stSetSubDeviceConfig;
            memcpy(&stSetSubDeviceConfig,pData,sizeof(ReportSubDeviceConfig_Inner));
            stReceive_Response.u16RecSeri = stSetSubDeviceConfig.stConfigBody.u16CurrentFrameSeri;
            LOG(LOG_DEBUG,"INNER_SET_SUB_DEVICE_CONFIG,seri:%d,result:%s",stReceive_Response.u16RecSeri,stReceive_Response.u8Result==0?"success":"fail");
                
            #ifdef DRIVE_DEVICE
            if( pData[paraStartdiff] == SD_DRIVE_ID)
            {
                stReceive_Response.u8Source = SD_DRIVE_ID;
                stReceive_Response.u8Dest = SD_RTU_ID;
                stReceive_Response.u8Result = SUCCESS;
            
                SendReceiveResponse_Inner(stReceive_Response, SD_DRIVE_ID, SD_RTU_ID);
                CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                if (!pstCommandParatemp) break;
                
                memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                
                // 深拷贝所有数据（关键修改）
                pstCommandParatemp->u16datalen = dwLength;
                if (pstCommandParatemp->u16datalen > 0) 
                {
                    pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                    if (!pstCommandParatemp->pData) 
                    {
                        free(pstCommandParatemp);
                        break;
                    }
                    memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                } 
                else 
                {
                    pstCommandParatemp->pData = NULL;
                }
                
                pstCommandParatemp->u8ActionType = START_SIGNAL;


                // 提交任务
                task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                SetSubDeviceConfigInnerProc,
                                pstCommandParatemp,  // 传递 CommandProcParam 指针
                                0,
                                300 * 60 * 1000,
                                    free_command_param);
            }
            else
            {
                ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
            }
            
            #elif defined(CAR_DEVICE)  
            
            if( pData[paraStartdiff] == SD_CAR_ID)
            {
                stReceive_Response.u8Source = SD_CAR_ID;
                stReceive_Response.u8Dest = SD_RTU_ID;
                stReceive_Response.u8Result = SUCCESS;
            
                SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_RTU_ID);
                CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                if (!pstCommandParatemp) break;
                
                memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                
                // 深拷贝所有数据（关键修改）
                pstCommandParatemp->u16datalen = dwLength;
                if (pstCommandParatemp->u16datalen > 0) 
                {
                    pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                    if (!pstCommandParatemp->pData) 
                    {
                        free(pstCommandParatemp);
                        break;
                    }
                    memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                } 
                else 
                {
                    pstCommandParatemp->pData = NULL;
                }
                
                pstCommandParatemp->u8ActionType = START_SIGNAL;


                // 提交任务
                task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_down].taskQueue,
                                SetSubDeviceConfigInnerProc,
                                pstCommandParatemp,  // 传递 CommandProcParam 指针
                                0,
                                300 * 60 * 1000,
                                    free_command_param);
            }
            else
            {
                ret = SendDataToDes(pData,dwLength,SD_CAR_ID,SD_FISH_ID);
            }
            #elif defined(FISH_DEVICE)
                if( pData[paraStartdiff] == SD_FISH_ID)
                {
                    stReceive_Response.u8Source = SD_FISH_ID;
                    stReceive_Response.u8Dest = SD_RTU_ID;
                    stReceive_Response.u8Result = SUCCESS;
                
                    SendReceiveResponse_Inner(stReceive_Response, SD_FISH_ID, SD_CAR_ID);
                    CommandProcParam *pstCommandParatemp = malloc(sizeof(CommandProcParam));
                    if (!pstCommandParatemp) break;
                    
                    memset(pstCommandParatemp, 0, sizeof(CommandProcParam));
                    
                    // 深拷贝所有数据（关键修改）
                    pstCommandParatemp->u16datalen = dwLength;
                    if (pstCommandParatemp->u16datalen > 0) 
                    {
                        pstCommandParatemp->pData = malloc(pstCommandParatemp->u16datalen);
                        if (!pstCommandParatemp->pData) 
                        {
                            free(pstCommandParatemp);
                            break;
                        }
                        memcpy(pstCommandParatemp->pData, pData, pstCommandParatemp->u16datalen);
                    } 
                    else 
                    {
                        pstCommandParatemp->pData = NULL;
                    }
                    
                    pstCommandParatemp->u8ActionType = START_SIGNAL;


                    // 提交任务
                    task_queue_add_ex(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                                    SetSubDeviceConfigInnerProc,
                                    pstCommandParatemp,  // 传递 CommandProcParam 指针
                                    0,
                                    300 * 60 * 1000,
                                    free_command_param);
                }
                else
                {
                    SendExecutionResult(SET_SUB_DEVICE_CONFIG, stCommandHead.u32CommandSeri, 
                               PARAM_ERROR, PARAM_ERROR, SD_FISH_ID, SD_CAR_ID);
                }
            #endif 
            
        
        break;
        case SEND_WATER_LEVEL_INNER:
        {
            #ifdef DRIVE_DEVICE
            
                SendWaterLevel_INNER stSendWaterLevel_INNER;
                memcpy(&stSendWaterLevel_INNER, pData, sizeof(SendWaterLevel_INNER));
                g_u32waterLevel = stSendWaterLevel_INNER.u32waterLevel;
                LOG(LOG_DEBUG,"Driver Receive  WaterLevel:%d", g_u32waterLevel);

            #endif
            break;
        }
        case SEND_REC_DATA_ACK_INNER:
        {
            ReceiveDataACK_Inner stReceiveDataACK_Inner;
            memcpy(&stReceiveDataACK_Inner, pData, sizeof(ReceiveDataACK_Inner));

            #ifdef DRIVE_DEVICE
            if(stReceiveDataACK_Inner.u8DataType == AUTO_MEASUREMENT_NCS)
            {
                g_measureCtx.stDataReceivedFlag.ncsDataReceived = true;
            }
            if(stReceiveDataACK_Inner.u8DataType == AUTO_MEASUREMENT_MUDS)
            {
                g_measureCtx.stDataReceivedFlag.mudsDataReceived = true;
            }
            if(stReceiveDataACK_Inner.u8DataType == AUTO_MEASUREMENT_ROTATOR)
            {
                g_measureCtx.stDataReceivedFlag.rotatorDataReceived = true;
            }
            if(stReceiveDataACK_Inner.u8DataType == AUTO_MEASUREMENT_DOPPLOR)
            {
                g_measureCtx.stDataReceivedFlag.adcpDataReceived = true;
            }
            
            ret = SendDataToDes(pData,dwLength,SD_DRIVE_ID,SD_CAR_ID);
                
            #elif defined(CAR_DEVICE)
            if(stReceiveDataACK_Inner.u8DataType == AUTO_MEASUREMENT_NCS)
            {
                LOG(LOG_DEBUG,"Receive Auto Measurement NCS ACK");
              
            }
            else
            {
                ret = SendDataToDes(pData,dwLength,SD_CAR_ID,SD_FISH_ID);
            }

            #elif defined(FISH_DEVICE)
                
                //g_stSendStates[stReceiveDataACK_Inner.u8DataType].bWaitingAck = false ;
            #endif
            break;
        }
        case SEND_ASK_FINAL_DATA_INNER:
        {
            AskFinalData_Inner stAskFinalData_Inner;
            memcpy(&stAskFinalData_Inner, pData, sizeof(AskFinalData_Inner));

           #ifdef CAR_DEVICE
            
                if(stAskFinalData_Inner.u32ElementType & NCS)
                {
                    LOG(LOG_DEBUG,"RECEIVE Ask Final Data NCS");
                    // 回复接收
                    Receive_Response_inner stReceive_Response;
                    memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                    stReceive_Response.u32RecCommand = u32CommandCode;
                    stReceive_Response.u32Element = stAskFinalData_Inner.u32ElementType;   /* 回显请求掩码 */
                    stReceive_Response.u8Result = SUCCESS;
                    stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                    stReceive_Response.u8Source = SD_CAR_ID;
                    stReceive_Response.u8Dest = SD_DRIVE_ID;
                    SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);
                    
                    if(g_FinalDataisSending)
                    {
                        break;
                    }
                    ReportAllSensorDataByType(NCS);
                }
                ret = SendDataToDes(pData, dwLength, SD_CAR_ID, SD_FISH_ID);   // 运行车收到数据后,转发给铅鱼

            #elif defined(FISH_DEVICE)
                {
                    // 回复接收
                    Receive_Response_inner stReceive_Response;
                    memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                    stReceive_Response.u32RecCommand = u32CommandCode;
                    stReceive_Response.u32Element = stAskFinalData_Inner.u32ElementType;
                    stReceive_Response.u8Result = SUCCESS;
                    stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                    stReceive_Response.u8Source = SD_FISH_ID;
                    stReceive_Response.u8Dest = SD_DRIVE_ID;
                    SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);
                    if(g_FinalDataisSending)
                    {
                        break;
                    }
                    uint32_t *  stParam = (uint32_t *)malloc(sizeof(uint32_t));
                    if(!stParam)
                    {
                        LOG(LOG_ERROR,"malloc error");
                        break;
                    }
                    memcpy(stParam, &stAskFinalData_Inner.u32ElementType, sizeof(uint32_t));

                    task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,ReportAllSensorDataTask
                                    ,stParam,
                                    0,
                                    30 * 60 * 1000
                    );
                    

                    // if(stAskFinalData_Inner.u32ElementType & ROTATOR)
                    // {
                    //     ReportAllSensorDataByType(ROTATOR);
                    // }
                    // if(stAskFinalData_Inner.u32ElementType & ADCP)
                    // {
                    //     ReportAllSensorDataByType(ADCP);
                    // }
                    // if(stAskFinalData_Inner.u32ElementType & VE_ADCP)
                    // {
                    //     LOG(LOG_DEBUG,"Receive FINAL Auto Measurement VE_ADCP ACK");
                    //     ReportAllSensorDataByType(VE_ADCP);
                    // }
                    // if(stAskFinalData_Inner.u32ElementType & MUDS)
                    // {
                    //     ReportAllSensorDataByType(MUDS);
                    // }
                    // if(stAskFinalData_Inner.u32ElementType & TEMPRATURE)
                    // {
                    //     ReportAllSensorDataByType(TEMPRATURE);
                    // } 
                }
                
            
            #endif

            break;
        }

        case REQUEST_MEASUREMENT_DATA_INNER:
        {
            REQUESTMEASUREMENTDATA_INNER stRequest;
            // 验证数据长度
            if (dwLength < sizeof(REQUESTMEASUREMENTDATA_INNER)) {
                LOG(LOG_ERROR, "REQUEST_MEASUREMENT_DATA_INNER: insufficient data %u < %zu",
                    dwLength, sizeof(REQUESTMEASUREMENTDATA_INNER));
                break;
            }
            
            memcpy(&stRequest, pData, sizeof(REQUESTMEASUREMENTDATA_INNER));
            LOG(LOG_DEBUG, "Receive Request Measurement Data, ELEMENT: 0x%08X", stRequest.u32Element);
            
            #ifdef CAR_DEVICE
            if(stRequest.u32Element & NCS) {
                // 回复接收
                Receive_Response_inner stReceive_Response;
                memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                stReceive_Response.u32RecCommand = u32CommandCode;
                stReceive_Response.u32Element = stRequest.u32Element;   /* 回显请求掩码 */
                stReceive_Response.u8Result = SUCCESS;
                stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                stReceive_Response.u8Source = SD_CAR_ID;
                stReceive_Response.u8Dest = SD_DRIVE_ID;
                SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);
                sleep(1);
                LOG(LOG_DEBUG, "Receive Request Measurement Data NCS,START TIME:%llu,END TIME:%llu",
                    stRequest.u64StartTime, stRequest.u64EndTime);
                ReportSensorDataByTimeRange(AUTO_MEASUREMENT_NCS, stRequest.u64StartTime, stRequest.u64EndTime);   
            }
            ret = SendDataToDes(pData, dwLength, SD_CAR_ID, SD_FISH_ID);
            
            #elif defined(FISH_DEVICE) 
            {
                // 回复接收确认
                Receive_Response_inner stReceive_Response;
                memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                stReceive_Response.u32RecCommand = u32CommandCode;
                stReceive_Response.u32Element = stRequest.u32Element;
                stReceive_Response.u8Result = SUCCESS;
                stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                stReceive_Response.u8Source = SD_FISH_ID;
                stReceive_Response.u8Dest = SD_DRIVE_ID;
                
                SendReceiveResponse_Inner(stReceive_Response, SD_FISH_ID, SD_CAR_ID);
                
                uint32_t element = stRequest.u32Element;
                uint64_t start_time = stRequest.u64StartTime;
                uint64_t end_time = stRequest.u64EndTime;
                
                // ========== 执行任务逻辑 ==========
                
                // 按位检查并处理每个要素
                if (element & MUDS) {
                    LOG(LOG_DEBUG, "Reporting MUDS data from %llu to %llu", start_time, end_time);
                    ReportSensorDataByTimeRange(AUTO_MEASUREMENT_MUDS, start_time, end_time);
                }
                
                if (element & ROTATOR) {
                    LOG(LOG_DEBUG, "Reporting ROTATOR data from %llu to %llu", start_time, end_time);
                    ReportSensorDataByTimeRange(AUTO_MEASUREMENT_ROTATOR, start_time, end_time);
                }
                
                if (element & ADCP) {
                    LOG(LOG_DEBUG, "Reporting ADCP data from %llu to %llu", start_time, end_time);
                    ReportSensorDataByTimeRange(AUTO_MEASUREMENT_DOPPLOR, start_time, end_time);
                }
                
                if (element & VE_ADCP) {
                    LOG(LOG_DEBUG, "Reporting VE_ADCP data from %llu to %llu", start_time, end_time);
                    ReportSensorDataByTimeRange(AUTO_MEASUREMENT_VE_ADCP, start_time, end_time);
                }
                
                if (element & TEMPRATURE) {
                    LOG(LOG_DEBUG, "Reporting TEMPERATURE data from %llu to %llu", start_time, end_time);
                    ReportSensorDataByTimeRange(AUTO_MEASUREMENT_TEMPRATURE, start_time, end_time);
                }
                
                LOG(LOG_DEBUG, "Task added to queue for element 0x%08X", stRequest.u32Element);
            }
            #endif
            break;
        }
        case SENSOR_START_STOP_INNER:
        {

            #ifdef CAR_DEVICE
            Start_stop_Sensor_Signal Signal ;
            memcpy(&Signal, pData + paraStartdiff, sizeof(Start_stop_Sensor_Signal));
            LOG(LOG_DEBUG, "Receive Sensor Start Stop Signal,Element is %d,signal is %d",Signal.u32Element,Signal.u8Start_stop_signal);
            if(Signal.u32Element & NCS)
            {
                // 回复接收
                Receive_Response_inner stReceive_Response;
                memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
                stReceive_Response.u32RecCommand = u32CommandCode;
                stReceive_Response.u32Element = Signal.u32Element;
                stReceive_Response.u8Result = SUCCESS;
                stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
                stReceive_Response.u8Source = SD_CAR_ID;
                stReceive_Response.u8Dest = SD_DRIVE_ID;
                SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);

                // 添加执行任务（注意：pSignal若为动态分配,需确认生命周期,避免野指针）
                // 添加执行任务（注意：pSignal若为动态分配,需确认生命周期,避免野指针）
                CommandProcParam *stParam = malloc(sizeof(CommandProcParam));
                if (stParam) 
                {
                    memset(stParam, 0, sizeof(CommandProcParam));
                    // 若pSignal是临时变量,需复制数据而非直接赋值指针（避免野指针）
                    // 此处假设pSignal生命周期足够长,或已在别处确保有效性
                    
                    
                    stParam->u16datalen = sizeof(Start_stop_Sensor_Signal);
                    stParam->pData = malloc(stParam->u16datalen);
                    memcpy(stParam->pData, pData + paraStartdiff,stParam->u16datalen);
                    //stParam->pData = pSignal; 
                    stParam->u8ActionType = START_SIGNAL;
                    memcpy(&g_stSimpleSensorContext.signal_info,&Signal,stParam->u16datalen);
                    task_queue_add(
                        &g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                        Inner_start_stop_proc_task,
                        stParam,
                        0,
                        30 * 60 * 1000
                    );
                }
                else 
                {

                    LOG(LOG_ERROR, "Memory allocation failed for CommandProcParam");
                }

            }
            else if(Signal.u32Element != NCS)   //  如果不是NCS 则转发给铅鱼
            {
                ret = SendDataToDes(pData, dwLength, SD_CAR_ID, SD_FISH_ID);   // 运行车收到数据后,转发给铅鱼
            }
             
            


            #elif defined(FISH_DEVICE)
            Start_stop_Sensor_Signal Signal ;
            memcpy(&Signal, pData + paraStartdiff, sizeof(Start_stop_Sensor_Signal));
            LOG(LOG_DEBUG, "Receive Sensor Start Stop Signal,Element is %d,signal is %d",Signal.u32Element,Signal.u8Start_stop_signal);
            // 回复接收
            Receive_Response_inner stReceive_Response;
            memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
            stReceive_Response.u32RecCommand = u32CommandCode;
            stReceive_Response.u32Element = Signal.u32Element;
            stReceive_Response.u8Result = SUCCESS;
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_FISH_ID;
            stReceive_Response.u8Dest = SD_DRIVE_ID;
            SendReceiveResponse_Inner(stReceive_Response, SD_FISH_ID, SD_CAR_ID);

            // 添加执行任务（注意：pSignal若为动态分配,需确认生命周期,避免野指针）
            CommandProcParam *stParam = malloc(sizeof(CommandProcParam));
            if (stParam) 
            {
                memset(stParam, 0, sizeof(CommandProcParam));
                // 若pSignal是临时变量,需复制数据而非直接赋值指针（避免野指针）
                // 此处假设pSignal生命周期足够长,或已在别处确保有效性
                
                
                stParam->u16datalen = sizeof(Start_stop_Sensor_Signal);
                stParam->pData = malloc(stParam->u16datalen);
                memcpy(stParam->pData, pData + paraStartdiff,stParam->u16datalen);
                //stParam->pData = pSignal; 
                stParam->u8ActionType = START_SIGNAL;
                memcpy(&g_stSimpleSensorContext.signal_info,&Signal,stParam->u16datalen);
                task_queue_add(
                    &g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                    Inner_start_stop_proc_task,
                    stParam,
                    0,
                    30 * 60 * 1000
                );
            }
            else 
            {

                LOG(LOG_ERROR, "Memory allocation failed for CommandProcParam");
            }
            

            #endif



        }
        
        break;


        case ASK_VEADCP_FILE_DATA:
        {
            #ifdef RTU_DEVICE
            ret = SendDataToDes(pData, dwLength, SD_CAR_ID, SD_RTU_ID);
            #elif defined(DRIVE_DEVICE)
            
            
            // 回复接收确认
            Receive_Response_inner stReceive_Response;
            memset(&stReceive_Response, 0, sizeof(Receive_Response_inner));
            stReceive_Response.u32RecCommand = u32CommandCode;
            stReceive_Response.u32Element = VE_ADCP;  // 使用VE_ADCP作为元素类型
            stReceive_Response.u8Result = SUCCESS;
            stReceive_Response.u16RecSeri = stCommandHead.u32CommandSeri;
            stReceive_Response.u8Source = SD_CAR_ID;
            stReceive_Response.u8Dest = SD_DRIVE_ID;
            SendReceiveResponse_Inner(stReceive_Response, SD_CAR_ID, SD_DRIVE_ID);
            
            // 检查是否已经在发送数据
            if (g_FinalDataisSending) {
                LOG(LOG_WARNING, "ADCP file data is already being sent, skip this request");
                break;
            }
            
            // 创建任务参数
            VEADCPFileTaskParam* task_param = (VEADCPFileTaskParam*)malloc(sizeof(VEADCPFileTaskParam));
            if (!task_param) {
                LOG(LOG_ERROR, "Failed to allocate memory for VEADCP file task parameter");
                break;
            }
            
            memset(task_param, 0, sizeof(VEADCPFileTaskParam));
            memcpy(task_param, pData , sizeof(VEADCPFileTaskParam));
            
            // 添加到任务队列
            task_queue_add(&g_stUartDataTool[g_stDevicelist.ZigBee_up].taskQueue,
                        ProcessVEADCPFileDataTask,
                        task_param,
                        0,  // 立即执行
                        30 * 60 * 1000  // 超时时间30分钟
            );
            
            #endif
            
            break;
        }

        case SEND_ORIGINAL_POINT_LIMIT_INNER:
        {
            #ifdef CAR_DEVICE
                uint8_t originalLimit = 0;
                memcpy(&originalLimit, pData + paraStartdiff, sizeof(originalLimit));
                uint8_t lightCtrl = originalLimit == 1 ? RELAY_OFF : RELAY_ON;
                LOG(LOG_DEBUG, "originalLimit:%dlightCtrl:%d", originalLimit,lightCtrl);
                if(lightCtrl == RELAY_ON)
                {
                    DMA_5213_POWER_ON(RS232_COM);//打开232电源
                }
                else
                {
                    DMA_5213_POWER_OFF(RS232_COM);//关闭232电源
                }
            
            #endif
        }
        break;

        case TRADITIONAL_ROTATOR_GET_VALUE_INNER:   // 传统转子获取限值
        {
            #ifdef CAR_DEVICE
            LOG(LOG_DEBUG, "GET TRADITIONAL_ROTATOR_GET_VALUE_INNER");
            ret = ReportTraditional_Rotator_data();
            
            #endif
        }
        break;





		default:
		
		break;
    
    }
    return ret;
}






/**
 * @brief 发送原始限值命令
 * 
 * 该函数用于构造并发送原始限值命令到指定目标,包含命令头和限值数据
 * 
 * @param u8Source 源地址,指定命令发送的源站ID
 * @param u8Dest 目标地址,指定命令发送的目标站ID
 * @param u8CarOriginalLimit 车辆原始限值状态,要发送的限值数值
 * @return 无返回值
 */
void  SendOriginalLimit(uint8_t u8Source, uint8_t u8Dest,uint8_t u8CarOriginalLimit)
{
    SeriverCommandHead stCommandHead;
    SEND_ORIGINAL_LIMIT_CMD stSendOriginalLimit;
    
    // 构造命令头信息,设置命令类型为原始点限值内部命令
    stCommandHead.u32Command = SEND_ORIGINAL_POINT_LIMIT_INNER;
    stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stCommandHead.u32CommandLen = sizeof(SeriverCommandHead) + sizeof(SEND_ORIGINAL_LIMIT_CMD) + 4;
    memcpy(stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    // 设置限值命令数据
    stSendOriginalLimit.u8OriginalLimitState = u8CarOriginalLimit;

    // 分配内存并构造完整命令数据包
    uint8_t *pData = malloc(stCommandHead.u32CommandLen);
    memcpy(pData, &stCommandHead, sizeof(SeriverCommandHead));
    memcpy(pData + sizeof(SeriverCommandHead), &stSendOriginalLimit, sizeof(SEND_ORIGINAL_LIMIT_CMD));
    
    // 记录调试日志
    LOG(LOG_DEBUG,"SendOriginalLimit,LIMIT:  %d",u8CarOriginalLimit);
    
    // 发送数据到目标地址
    SendDataToDes(pData, stCommandHead.u32CommandLen - 4, u8Source, u8Dest);
}




//uint64_t last_sent_time = 0;
//uint8_t state = 1;
/**
 * @brief 发送原始限位状态任务函数
 * 
 * 该函数实现了一个带防抖功能的状态检测和发送机制,用于检测原始限位标志状态的变化,
 * 并在状态稳定且发生变化时发送相应的状态信息。
 * 
 * 防抖机制：通过维护3次历史记录,只有当连续3次读取值都相同时才认为状态稳定,
 * 避免因信号抖动导致的误发送。
 * 
 * @param arg 任务参数指针（未使用）
 * @return 无返回值
 */
void SendOriginalLimitask(void *arg)
{
    static uint8_t history[3] = {0, 0, 0};  // 初始化为0
    static uint8_t hist_index = 0;
    static uint8_t last_sent_state = 0;
    
    // 更新历史记录缓冲区,循环覆盖
    history[hist_index] = g_stDIStatusFlag.u8Original_flag;
    hist_index = (hist_index + 1) % 3;
    //LOG(LOG_DEBUG, "history: %d %d %d", history[0], history[1], history[2]);
    
    // 防抖逻辑：需要3次读取值都相同才认为是稳定状态
    // 检查历史记录是否全部相同
    uint8_t all_same = 1;
    for (int i = 1; i < 3; i++) 
    {
        if (history[i] != history[0]) 
        {
            all_same = 0;
            break;
        }
    }
    
    // 只有全部相同时才认为是稳定状态
    if (all_same) 
    {
        uint8_t current_stable_state = history[0];
        
        // 只有在状态变化时才发送
        if (current_stable_state != last_sent_state) 
        {
            SendOriginalLimit(SD_DRIVE_ID, SD_CAR_ID, current_stable_state);
            mSleep(100);
            SendOriginalLimit(SD_DRIVE_ID, SD_CAR_ID, current_stable_state);
            last_sent_state = current_stable_state;
            
            LOG(LOG_DEBUG, "Send original flag: %d", current_stable_state);
        }
    }



    /* uint64_t currentTime = getCurrentTimeMs();
    if (currentTime - last_sent_time >= 10* 1000)
    {
        state = state == 0?1:0;
        SendOriginalLimit(SD_DRIVE_ID, SD_CAR_ID, state);
        last_sent_time = currentTime;
    }  */
    
}
void SetDriverStateTask(void * arg)
{
    CommandProcParam *pParam = (CommandProcParam *)arg;

	SetDriverPower *psetPowerParam = (SetDriverPower *)pParam->pData;

    uint8_t u8DriverState = psetPowerParam->driverState;
    LOG(LOG_DEBUG,"Set driver state %s",u8DriverState == 1 ? "ON":"OFF");
    if(u8DriverState == 1)
    {
        Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
        usleep(SLEEP_TIME_50_MS);
        Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
    }
    else if(u8DriverState == 0)
    {
        Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
        usleep(SLEEP_TIME_50_MS);
        Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
    }

}
