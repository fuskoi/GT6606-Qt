#include "traditional_rotator.h"
#include "log.h"
#include "UartProcess.h"
#include "WebSeriver.h"
#include "send_queue.h"
#include "dma_5213.h"
#include "zigbee_Data_proc.h"
#include <stdbool.h>
#include "MeasurementDataStore.h"
#include "Encoder.h"
#include "dacai.h"
TRADITIONAL_ROTATOR_Manager g_stRotatorManager_send;
TRADITIONAL_ROTATOR_Manager g_stRotatorManager_Receive;
pthread_mutex_t g_stRotatorMutex = PTHREAD_MUTEX_INITIALIZER;

// 手动测量异步状态
static RotatorMeasureState g_rotatorMeasureState = ROTATOR_MEASURE_IDLE;
static uint16_t g_rotatorStartCount = 0;
static struct timeval g_rotatorStartTime = {0};
static uint16_t g_rotatorEndCount = 0;
static struct timeval g_rotatorEndTime = {0};

// 转子上报主动监测状态（CAR_DEVICE 使用）
static bool g_bMonitorIncrease = false;      // 是否正在等待转子值增加
static uint16_t g_u16MonitorBaseCount = 0;   // 基准值

void Traditional_Rotator_Init(void)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    memset(&g_stRotatorManager_send, 0, sizeof(TRADITIONAL_ROTATOR_Manager));
    memset(&g_stRotatorManager_Receive, 0, sizeof(TRADITIONAL_ROTATOR_Manager));
    g_bMonitorIncrease = false;
    g_u16MonitorBaseCount = 0;
    pthread_mutex_unlock(&g_stRotatorMutex);
}

void Traditional_Rotator_Reset(void)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    memset(&g_stRotatorManager_send, 0, sizeof(TRADITIONAL_ROTATOR_Manager));
    // 注意：接收端的数据不应在此复位,应通过上报数据覆盖
    g_bMonitorIncrease = false;
    g_u16MonitorBaseCount = 0;
    pthread_mutex_unlock(&g_stRotatorMutex);
}

void GetTraditionalRotatorReceiveData(TRADITIONAL_ROTATOR_Manager *pOut)
{
    if (pOut == NULL)
        return;
    pthread_mutex_lock(&g_stRotatorMutex);
    memcpy(pOut, &g_stRotatorManager_Receive, sizeof(TRADITIONAL_ROTATOR_Manager));
    pthread_mutex_unlock(&g_stRotatorMutex);
}

int Traditional_Rotator_Proc(KFIFO_ID pData)
{
    uint8_t tempbuff[512] = {0};
    uint32_t fifolen = 0;
    ReportFishWaterStatus_Inner stReportFishWaterStatus_Inner;
    fifolen = kfifo_len(pData);
    if (fifolen < 2) {
        return ERROR;
    }
    kfifo_preview(pData, tempbuff, fifolen);
    LOG(LOG_DEBUG, "Traditional_Rotator_Proc");
    LOG_ARRAY(LOG_DEBUG, tempbuff, fifolen, "%02x");

    while (kfifo_len(pData) >= 2)
    {
        kfifo_preview(pData, tempbuff, 2);
        if (tempbuff[1] != T_ROTATOR_COMMON_BYTE)
        {
            uint8_t dummy;
            kfifo_get(pData, &dummy, 1);
            LOG(LOG_WARNING, "Traditional Rotator: unexpected second byte 0x%02x, skip one byte", tempbuff[1]);
            continue;
        }

        kfifo_get(pData, tempbuff, 2);

        pthread_mutex_lock(&g_stRotatorMutex);
        switch (tempbuff[0]) {
            case T_ROTATOR_SPEED:
                g_stRotatorManager_send.u16Rotator_Speed_Count++;
                LOG(LOG_DEBUG, "Traditional Rotator: speed signal, count=%u",
                    g_stRotatorManager_send.u16Rotator_Speed_Count);

                // ========== 新增：检查是否满足上报条件 ==========
                if (g_bMonitorIncrease) {
                    uint16_t currentCount = g_stRotatorManager_send.u16Rotator_Speed_Count;
                    if (currentCount > g_u16MonitorBaseCount) {
                        // 满足条件：值增加了,立即上报
                        LOG(LOG_DEBUG, "Rotator count increased from %u to %u, trigger report",
                            g_u16MonitorBaseCount, currentCount);

                        // 清除监测标志,避免重复上报
                        g_bMonitorIncrease = false;

                        // 构造上报数据包（在锁内复制数据,发送在锁外进行）
                        Traditional_Rotator_data stReportData;
                        memset(&stReportData, 0, sizeof(Traditional_Rotator_data));
                        stReportData.stCommandHead.u32Command = REPORT_TRADITIONAL_ROTATOR_DATA_INNER;
                        stReportData.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
                        stReportData.stCommandHead.u32CommandLen = sizeof(Traditional_Rotator_data) + 4;
                        memcpy(stReportData.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
                        stReportData.u8Bottom_status = g_stRotatorManager_send.u16Rotator_Bottom_state;
                        stReportData.u8Surface_status = g_stRotatorManager_send.u16Rotator_Surface_state;
                        stReportData.u32Rotator_value = currentCount;

                        // 解锁后再发送,避免长时间持锁
                        pthread_mutex_unlock(&g_stRotatorMutex);

                        // 发送上报数据给 DRIVE_DEVICE
                        SendDataToDes((uint8_t*)&stReportData, stReportData.stCommandHead.u32CommandLen - 4,
                                      SD_CAR_ID, SD_DRIVE_ID);
                        LOG(LOG_DEBUG, "Rotator report sent due to count increase");

                        // 跳过后续解锁（已经解锁）,直接进入下一次循环
                        continue;
                    }
                }
                // ===============================================
                break;

            case T_ROTATOR_BOTTOM:
                g_stRotatorManager_send.u16Rotator_Bottom_state = 1;
                stReportFishWaterStatus_Inner.u8Up_surface_status = g_stRotatorManager_send.u16Rotator_Surface_state ;
                stReportFishWaterStatus_Inner.u8Down_surface_status = g_stRotatorManager_send.u16Rotator_Bottom_state;
                memcpy(&g_stFishWaterStatus, &stReportFishWaterStatus_Inner, sizeof(ReportFishWaterStatus_Inner));
                LOG(LOG_DEBUG, " TRADITIONAL ROTATOR UP WATER STATUS %d,DOWN WATER STATUS %d",
                                            stReportFishWaterStatus_Inner.u8Up_surface_status,
                                            stReportFishWaterStatus_Inner.u8Down_surface_status);
                reportFishSurfacesStatus(stReportFishWaterStatus_Inner);
                g_stRotatorManager_send.u16Rotator_Bottom_state = 0;
                break;
            case T_ROTATOR_SURFACE:
                g_stRotatorManager_send.u16Rotator_Surface_state = 1;       
                stReportFishWaterStatus_Inner.u8Up_surface_status = g_stRotatorManager_send.u16Rotator_Surface_state ;
                stReportFishWaterStatus_Inner.u8Down_surface_status = g_stRotatorManager_send.u16Rotator_Bottom_state;
                memcpy(&g_stFishWaterStatus, &stReportFishWaterStatus_Inner, sizeof(ReportFishWaterStatus_Inner));
                LOG(LOG_DEBUG, " TRADITIONAL ROTATOR UP WATER STATUS %d,DOWN WATER STATUS %d",
                                            stReportFishWaterStatus_Inner.u8Up_surface_status,
                                            stReportFishWaterStatus_Inner.u8Down_surface_status);
                reportFishSurfacesStatus(stReportFishWaterStatus_Inner);
                g_stRotatorManager_send.u16Rotator_Surface_state = 0; 
                break;
            default:
                LOG(LOG_WARNING, "Traditional Rotator: unknown signal 0x%02x", tempbuff[0]);
                break;
        }
        
        pthread_mutex_unlock(&g_stRotatorMutex);
    }

    return SUCCESS;
}

static int DriveHasLocalDma5213(void)
{
#ifdef DRIVE_DEVICE
    return (g_stDevicelist.DMA_5213 >= 0
            && g_stDevicelist.DMA_5213 < MAX_UART_NUM
            && g_stDevicelist.UartList[g_stDevicelist.DMA_5213].staticUartType == DMA_5213_TYPE);
#else
    return 0;
#endif
}

int GetTraditional_Rotator_value(void)
{
    /* DRIVE 本地挂 DMA5213 时由轮询直接更新 g_stRotatorManager_Receive，无需再问 CAR */
    if (DriveHasLocalDma5213()) {
        LOG(LOG_DEBUG, "GetTraditional_Rotator_value: local DMA5213, skip CAR hop");
        return SUCCESS;
    }

    Traditional_Rotator_GetValue stRotator_GetValue;
    memset(&stRotator_GetValue, 0, sizeof(Traditional_Rotator_GetValue));

    stRotator_GetValue.stCommandHead.u32Command = TRADITIONAL_ROTATOR_GET_VALUE_INNER;
    stRotator_GetValue.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stRotator_GetValue.stCommandHead.u32CommandLen = sizeof(Traditional_Rotator_GetValue) + 4;
    memcpy(stRotator_GetValue.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    LOG(LOG_DEBUG, "GetTraditional_Rotator_value send");
    return SendDataToDes((uint8_t*)&stRotator_GetValue, stRotator_GetValue.stCommandHead.u32CommandLen - 4,
                         SD_DRIVE_ID, SD_CAR_ID);
}

int ResetTraditional_Rotator(void)
{
    if (DriveHasLocalDma5213()) {
        LOG(LOG_DEBUG, "ResetTraditional_Rotator: local DMA5213 reset");
        ResetRotatorValue(NULL);
        return SUCCESS;
    }

    Traditional_Rotator_reset stRotator_Reset;
    memset(&stRotator_Reset, 0, sizeof(Traditional_Rotator_reset));

    stRotator_Reset.stCommandHead.u32Command = TRADITIONAL_ROTATOR_RESET_INNER;
    stRotator_Reset.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stRotator_Reset.stCommandHead.u32CommandLen = sizeof(Traditional_Rotator_reset) + 4;
    memcpy(stRotator_Reset.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    LOG(LOG_DEBUG, "ResetTraditional_Rotator send");
    return SendDataToDes((uint8_t*)&stRotator_Reset, stRotator_Reset.stCommandHead.u32CommandLen - 4,
                         SD_DRIVE_ID, SD_CAR_ID);
}

/**
 * @brief 上报转子数据（CAR_DEVICE 收到 GET 命令后调用）
 *
 * 功能：记录当前转子计数值作为基准,并设置监测标志。
 *       后续在 Traditional_Rotator_Proc 中检测到计数值增加时自动发送。
 */
int ReportTraditional_Rotator_data(void)
{
    pthread_mutex_lock(&g_stRotatorMutex);

    // 记录当前计数值作为基准
    g_u16MonitorBaseCount = g_stRotatorManager_send.u16Rotator_Speed_Count;
    // 启动监测
    g_bMonitorIncrease = true;

    LOG(LOG_DEBUG, "ReportTraditional_Rotator_data: base count=%u, monitoring started",
        g_u16MonitorBaseCount);

    pthread_mutex_unlock(&g_stRotatorMutex);

    // 注意：此时不发送任何数据,等待转子值增加后自动上报
    return SUCCESS;
}

int Handle_Traditional_Rotator_data_Receive(Traditional_Rotator_data stRotator_Data,
                                              TRADITIONAL_ROTATOR_Manager *pstRotator_Manager)
{
    if (pstRotator_Manager == NULL) {
        return ERROR;
    }

    pthread_mutex_lock(&g_stRotatorMutex);

    // 更新原有的接收缓存
    pstRotator_Manager->u16Rotator_Bottom_state = stRotator_Data.u8Bottom_status;
    pstRotator_Manager->u16Rotator_Surface_state = stRotator_Data.u8Surface_status;
    pstRotator_Manager->u16Rotator_Speed_Count = stRotator_Data.u32Rotator_value;

    LOG(LOG_DEBUG, "handle Rotator Status Success, count=%d, surface=%d, bottom=%d",
        pstRotator_Manager->u16Rotator_Speed_Count,
        pstRotator_Manager->u16Rotator_Surface_state,
        pstRotator_Manager->u16Rotator_Bottom_state);

    // ----- 异步测量处理 -----
    struct timeval now;
    gettimeofday(&now, NULL);

    LOG(LOG_DEBUG, "Rotator Measure State: %d", g_rotatorMeasureState);
    if (g_rotatorMeasureState == ROTATOR_MEASURE_WAIT_START)
    {
        g_rotatorStartCount = pstRotator_Manager->u16Rotator_Speed_Count;
        g_rotatorStartTime = now;
        g_rotatorMeasureState = ROTATOR_MEASURE_IDLE;   // 转为空闲,等待停止
        LOG(LOG_DEBUG, "Rotator start value recorded: count=%u, time=%ld.%06ld",
            g_rotatorStartCount, now.tv_sec, now.tv_usec);
    }
    else if (g_rotatorMeasureState == ROTATOR_MEASURE_WAIT_STOP)
    {
        g_rotatorEndCount = pstRotator_Manager->u16Rotator_Speed_Count;
        g_rotatorEndTime = now;
        LOG(LOG_DEBUG, "Rotator end value recorded: count=%u, time=%ld.%06ld",
            g_rotatorEndCount, now.tv_sec, now.tv_usec);
    }

    pthread_mutex_unlock(&g_stRotatorMutex);
    if (g_rotatorMeasureState == ROTATOR_MEASURE_WAIT_STOP)
    {
        g_rotatorMeasureState = ROTATOR_MEASURE_IDLE;
        OnRotatorMeasureComplete();
        
        
    }

    return SUCCESS;
}

uint16_t GenarateRotatorSpeed(uint16_t u16Rotator_Speed_Count, float fa_value, float fb_value, int n_value, uint16_t u16Meaduration)
{
    if (u16Meaduration == 0)
    {
        return 0;
    }
    float temp = fa_value + fb_value * ((u16Rotator_Speed_Count) * (float)n_value / (float)(u16Meaduration));
    LOG(LOG_DEBUG, "temp is %f", temp);

    temp = temp * 10000;
    uint32_t value;
    value = (uint32_t)temp;
    LOG(LOG_DEBUG, "value is %d", value);
    if ((value % 10) % 2 == 0)
    {
        value = value / 10;
    }
    else
    {
        value = value / 10 + 1;
    }
    LOG(LOG_DEBUG, "value is %d", value);
    return (uint16_t)value;
}

void SetRotatorMeasureState(RotatorMeasureState state)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    g_rotatorMeasureState = state;
    pthread_mutex_unlock(&g_stRotatorMutex);
}

void GetRotatorMeasureStart(uint16_t *count, struct timeval *tv)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    if (count) *count = g_rotatorStartCount;
    if (tv) *tv = g_rotatorStartTime;
    pthread_mutex_unlock(&g_stRotatorMutex);
}

void GetRotatorMeasureEnd(uint16_t *count, struct timeval *tv)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    if (count) *count = g_rotatorEndCount;
    if (tv) *tv = g_rotatorEndTime;
    pthread_mutex_unlock(&g_stRotatorMutex);
}

void ClearRotatorMeasureData(void)
{
    pthread_mutex_lock(&g_stRotatorMutex);
    g_rotatorStartCount = 0;
    g_rotatorEndCount = 0;
    memset(&g_rotatorStartTime, 0, sizeof(g_rotatorStartTime));
    memset(&g_rotatorEndTime, 0, sizeof(g_rotatorEndTime));
    pthread_mutex_unlock(&g_stRotatorMutex);
}