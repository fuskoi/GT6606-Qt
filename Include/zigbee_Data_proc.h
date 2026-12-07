#ifndef _ZIGBEE_DATA_PROC_
#define _ZIGBEE_DATA_PROC_

#include "Common.h"
#include "WebSeriver.h"

#define MAX_RESEND_TIMEOUT_TIME  5  //重发超时时间(秒)
#define TCP_FALLBACK_TO_UART
#define MAX_RETRY_COUNT  5  //最大重试次数
typedef struct {
    uint8_t u8Source;
    uint8_t u8Dest;
    uint32_t u32TotalSize;
    uint32_t u32ReceivedSize;
    uint8_t *pBuffer;
    uint8_t u8FrameType;
} MultiFrameContext;

extern MultiFrameContext g_stMultiFrameContext;


// 新增：同步变量结构体（用于记录响应状态）
typedef struct {
    pthread_mutex_t mutex;               // 互斥锁
    pthread_cond_t cond;                 // 条件变量
    bool response_received;              // 响应是否收到
    uint16_t expected_frame_seri;        // 期望收到的帧序号
    int response_result;                 // 响应结果（0=成功,非0=失败）
    uint8_t u8SendCount;
    int expected_emelent;
    int response_emelent;
} FrameResponseContext;

// 声明全局同步变量
extern FrameResponseContext g_stFrameResponse;




//int SendDataToDes(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest);

int8_t get_vertical_motion_direction(void);

int SendReportDatawithResponse(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest, int max_retries, int timeout_ms);

int SendSubdeviceConfig_inner(uint8_t subDeviceType, const char *filename, uint32_t command_seri);

int SendSetSubdeviceConfig_inner(uint8_t command_seri, uint8_t subDeviceType, uint16_t file_size, uint8_t *pfiledata);

int Zigbee_Down_RecDataProc_InnerCmuc(KFIFO_ID pData);

int Zigbee_Up_RecDataProc_InnerCmuc(KFIFO_ID pData);

int RecReportProc(uint8_t *pData, uint16_t dwLength);

void reportFishLimitPos(ReportFishLimitStatus_Inner stFishLimit);

void reportFishLimitPostask(void *arg);

void fishLimitStatusRecProc(ReportFishLimitStatus_Inner stFishLimit);

void reportFishSurfacesStatus(ReportFishWaterStatus_Inner stFishSurface);

void fishSurfaceStatusRecProc(void *arg);

void fishInnerStatr_stopProc(CommandProcParam *pParam);

void Inner_start_stop_proc_task(void *arg);

void ReportSubdeviceConfigProc(uint8_t* pData,uint16_t data_len);

void SendReceiveResponse_Inner(Receive_Response_inner stReceive_Response, uint8_t u8Source, uint8_t u8Dest);

int send_recDataAck(uint8_t u8type, uint8_t u8Source, uint8_t u8Dest);

int SendAskFinalData(uint32_t elementType,uint8_t u8Source,uint8_t u8Dest);

void SendWaterLevel_Inner(void *arg);

void RequestMeasurementData_Inner(uint32_t u32Element, uint64_t u64StartTime, uint64_t u64EndTime);

void FormatTimeMsToString(uint64_t timestampMs, char *buffer, size_t bufferSize);

void FormatTimeSecondsToString(uint64_t timestampSeconds, char *buffer, size_t bufferSize);

void FormatCustomTimeToString(uint64_t customTimestamp, char *buffer, size_t bufferSize);

void init_adcp_raw_data_processor(void);

void deinit_adcp_raw_data_processor(void);

void enable_adcp_processing(void);

void disable_adcp_processing(void);

void sendSensorStartStopSignal(uint32_t u32Element, uint8_t u8Signal);

int sendRestartCmd(uint8_t u8Source, uint8_t u8Dest, uint8_t u8Device);
void SetDriverStateTask(void *arg);
#endif


