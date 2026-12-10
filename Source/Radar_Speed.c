#include "Radar_Speed.h"
#include "CRC.h"
#include "log.h"
#include "UartProcess.h"
#include "ringfifo.h"
#include "Sensor_data.h"
#include "log.h"
#include "sensor_proc.h"
#include "MeasurementDataStore.h"
#include "SL651_2014.h"
#include "send_queue.h"
#include "dacai.h"
#include "Encoder.h"
#include "MeasureStateMachine.h"
#include "simple_measure.h"
pthread_mutex_t g_stRadarMutex = PTHREAD_MUTEX_INITIALIZER;
RadarDatamanager g_stRadar_Manager = {0};


// 发送查询命令：地址为addr
int SendQueryCmd(uint8_t addr) {
    char cmd[32];
    // 指令格式：@+地址+124+0+\r\n 
    snprintf(cmd, sizeof(cmd), "@ %u 124 0\r\n", (unsigned)addr);
    LOG(LOG_DEBUG, "Send query command to %d", addr);
    LOG_ARRAY(LOG_DEBUG, cmd, strlen(cmd), "%c");
    return UartWrite(g_stDevicelist.UartList[g_stDevicelist.ncs].i32fd, (const unsigned char*)cmd, strlen(cmd));
}

int QueryAddrCmd(void)
{
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "@ ? 100 0\r\n");
    return UartWrite(g_stDevicelist.UartList[g_stDevicelist.ncs].i32fd, (const unsigned char*)cmd, strlen(cmd));
}



/**
 * @brief 解析非接触式水位数据
 * 
 * @param data 输入字符串 (如 "A7DS05.82PR00.00VS11NA090N")
 * @param result 解析结果存储结构体
 * @return true 解析成功
 * @return false 解析失败
 */
/**
 * @brief 从数据中解析非接触式水位/流速数据,不要求固定起始字符,只要包含四个要素即可
 * @param data 输入字符串
 * @param result 解析结果存储结构体
 * @param consumed_len 输出参数,表示解析消耗的字节数（从 data 开始到最后一个要素结束）
 * @return true 解析成功,false 失败
 */
bool parse_ncs_water_data(const char *data, NCSWaterData *result, int *consumed_len) {
    if (!data || !result) return false;
    memset(result, 0, sizeof(NCSWaterData));
    
    const char *ptr = data;
    const char *end = data + strlen(data);
    
    // 1. 查找 "DS" 并解析平均值
    const char *ds_pos = strstr(ptr, "DS");
    if (!ds_pos) return false;
    ptr = ds_pos + 2;
    char avg_buf[16] = {0};
    int avg_idx = 0;
    while (ptr < end && (isdigit(*ptr) || *ptr == '.') && avg_idx < 15) {
        avg_buf[avg_idx++] = *ptr++;
    }
    if (avg_idx == 0) return false;
    result->avg_value = atof(avg_buf);
    
    // 2. 查找 "PR" 并解析瞬时值
    const char *pr_pos = strstr(ptr, "PR");
    if (!pr_pos) return false;
    ptr = pr_pos + 2;
    char inst_buf[16] = {0};
    int inst_idx = 0;
    while (ptr < end && (isdigit(*ptr) || *ptr == '.') && inst_idx < 15) {
        inst_buf[inst_idx++] = *ptr++;
    }
    if (inst_idx == 0) return false;
    result->instant_value = atof(inst_buf);
    
    // 3. 查找 "VS" 并解析信号强度
    const char *vs_pos = strstr(ptr, "VS");
    if (!vs_pos) return false;
    ptr = vs_pos + 2;
    char sig_buf[8] = {0};
    int sig_idx = 0;
    while (ptr < end && isdigit(*ptr) && sig_idx < 7) {
        sig_buf[sig_idx++] = *ptr++;
    }
    if (sig_idx == 0) return false;
    result->signal_strength = atoi(sig_buf);
    
    // 4. 查找 "NA" 并解析角度
    const char *na_pos = strstr(ptr, "NA");
    if (!na_pos) return false;
    ptr = na_pos + 2;
    char ang_buf[8] = {0};
    int ang_idx = 0;
    while (ptr < end && isdigit(*ptr) && ang_idx < 7) {
        ang_buf[ang_idx++] = *ptr++;
    }
    if (ang_idx == 0) return false;
    result->angle = atoi(ang_buf);
    
    // 可选：尝试解析地址（如果有 'A' 开头）,但不强求
    const char *a_pos = strstr(data, "A");
    if (a_pos && a_pos < ds_pos) {
        // 地址在 DS 之前,尝试提取
        const char *addr_start = a_pos + 1;
        char addr_buf[4] = {0};
        int addr_idx = 0;
        while (addr_start < ds_pos && isdigit(*addr_start) && addr_idx < 3) {
            addr_buf[addr_idx++] = *addr_start++;
        }
        if (addr_idx > 0) result->address = atoi(addr_buf);
    } else {
        result->address = 0; // 未知地址
    }
    
    // 计算消耗的字节数：从 data 开始到 na_pos 之后的数值结束
    if (consumed_len) {
        *consumed_len = ptr - data;
    }
    return true;
}

#define NCS_FRAME_TIMEOUT_MS 500   // 半帧最大等待时间（毫秒）

int NCS_data_RecProc(KFIFO_ID fifo) {
    if (fifo == NULL) return ERROR;

    static bool in_frame = false;
    static uint8_t accum[64];
    static int accum_len = 0;
    static uint64_t last_byte_time = 0;

    uint8_t byte;
    uint8_t dispos= 0;
    int ret = ERROR;
    uint64_t now_ms = getCurrentTimeMs();

    // 超时保护
    if (in_frame && (now_ms - last_byte_time > NCS_FRAME_TIMEOUT_MS)) {
        LOG(LOG_WARNING, "NCS frame timeout, reset state");
        in_frame = false;
        accum_len = 0;
    }

    while (kfifo_len(fifo) > 0) {
        if (kfifo_preview(fifo, &byte, 1) != 1) break;
        last_byte_time = now_ms;

        if (!in_frame) {
            if (byte == 'A') {
                in_frame = true;
                accum_len = 0;
                accum[accum_len++] = byte;
                kfifo_get(fifo, &dispos, 1);
                LOG(LOG_DEBUG, "NCS: start of frame");
            } else {
                kfifo_get(fifo, &dispos, 1);
            }
            continue;
        }

        // 已经在帧内,累积当前字节
        if (accum_len >= sizeof(accum) - 1) {
            LOG(LOG_WARNING, "NCS frame too long, reset");
            in_frame = false;
            accum_len = 0;
            kfifo_get(fifo, &dispos, 1);
            continue;
        }

        accum[accum_len++] = byte;
        kfifo_get(fifo, &dispos, 1);   // 消费当前字节

        // 关键修改：当遇到 'N' 时,需要判断是否为真正的帧尾
        if (byte == 'N') {
            // 预览下一个字节（如果有）
            uint8_t next_byte;
            int has_next = (kfifo_len(fifo) > 0) && (kfifo_preview(fifo, &next_byte, 1) == 1);
            
            if (has_next && next_byte == 'A') {
                // 这是 "NA" 的一部分,不是帧尾,继续累积
                LOG(LOG_DEBUG, "NCS: 'N' followed by 'A', continue frame");
                continue;
            } else {
                // 没有下一个字节,或者下一个字节不是 'A',认为是真正的帧尾
                accum[accum_len] = '\0';
                NCSWaterData result;
                int consumed = 0;
                if (parse_ncs_water_data((char*)accum, &result, &consumed)) {
                    g_stSensorData.stRadorValue.avg_value = result.avg_value;
                    g_stSensorData.stRadorValue.instant_value = result.instant_value;
                    g_stSensorData.stRadorValue.angle = result.angle;
                    g_stSensorData.stRadorValue.signal_strength = result.signal_strength;
                    g_stSensorSMContext.ncs_data_flag = true;

                    LOG(LOG_DEBUG, "NCS parsed: avg=%.2f inst=%.2f angle=%d signal=%d",
                        result.avg_value, result.instant_value,
                        result.angle, result.signal_strength);

                    reportRadarData(result.avg_value, result.angle, result.signal_strength);
                    g_measureCtx.stDataReceivedFlag.ncsDataReceived = true;

                    //if (g_stSimpleSensorContext.bNCSWorking) 
                    {
                        NCSSpeedData speed_data;
                        speed_data.u16Angle = result.angle;
                        speed_data.fSpeed = result.avg_value;
                        speed_data.u8SingalForce = result.signal_strength;
                        speed_data.u64GetDataTime = getCurrentTimeMs();
                        HEX_DATETIME stTime;
                        get_hex_time(&stTime);
                        AddNCSMeasurement(&speed_data, &stTime);
                    }
                    ret = SUCCESS;
                } else {
                    LOG(LOG_WARNING, "NCS parse failed for frame: %s", accum);
                }
                // 无论成功与否,结束当前帧
                in_frame = false;
                accum_len = 0;
                break;  // 解析完一帧后退出,避免重复处理同一批数据
            }
        }
    }
    return ret;
}


void reportRadarData(float fSpeed,float fAngle,float fSignalIntensity)
{

    RadarData stRadarData;
    memset(&stRadarData, 0, sizeof(RadarData));
    
    stRadarData.stCommandHead.u32Command = REPORT_RADAR_DATA_INNER;
    stRadarData.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stRadarData.stCommandHead.u32CommandLen = sizeof(RadarData) + 4;
    memcpy(stRadarData.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    
    pthread_mutex_lock(&g_stRadarMutex);
    stRadarData.fSpeed = fSpeed;
    stRadarData.fangle = fAngle;
    stRadarData.fSignalIntensity = fSignalIntensity;
    
    pthread_mutex_unlock(&g_stRadarMutex);
    
    (void)SendDataToDes((uint8_t*)&stRadarData, stRadarData.stCommandHead.u32CommandLen - 4, SD_CAR_ID, SD_DRIVE_ID);
}


int Handle_Radar_data_Receive(RadarData stRadar_Data, RadarDatamanager *pstRadar_Manager)
{
    if (pstRadar_Manager == NULL) {
        return ERROR;
    }

    pthread_mutex_lock(&g_stRadarMutex);
    pstRadar_Manager->fangle = stRadar_Data.fangle;
    pstRadar_Manager->fSignalIntensity = stRadar_Data.fSignalIntensity;
    pstRadar_Manager->fSpeed = stRadar_Data.fSpeed;
    LOG(LOG_DEBUG, "handle radar Status Success, fspeed=%f, fangle=%f, fSignalIntensity=%f",
                                    pstRadar_Manager->fSpeed,
                                    pstRadar_Manager->fangle,
                                    pstRadar_Manager->fSignalIntensity); 
    pthread_mutex_unlock(&g_stRadarMutex);
    ReportRadarManualData();
    
    /* 起点距：自动测流中必须用"模式里配置的测点起点距"（例如 5150），
       不能用水平实际停车位置（可能停在 5149），否则平台会当成另一条垂线。 */
    int32_t line_dist = SimpleMeasure_CurrentLineDist();
    float car_pos = (line_dist >= 0)
                    ? (float)line_dist
                    : (float)(g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes);
    ReportManuNoTouchSpeedBody ncs_body;
    ncs_body.u32StartDistance = (uint32_t) car_pos;
    ncs_body.u16Speed = (uint16_t)(pstRadar_Manager->fSpeed * 1000);
    ncs_body.u8SignalForce = (uint8_t)pstRadar_Manager->fSignalIntensity;
    ncs_body.u16Angle = (uint16_t)pstRadar_Manager->fangle;
    report_manu_NCS_value(SD_DRIVE_ID, SD_RTU_ID, ncs_body);
    
    // 停止雷达计时并上报历时
    StopRadarTimerAndReport();
    
    return SUCCESS;
}