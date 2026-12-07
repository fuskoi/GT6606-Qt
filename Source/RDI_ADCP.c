#include "RDI_ADCP.h"
#include "MeasurementDataStore.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include "dma_5213.h"
#include "CRC.h"
#include <pthread.h>
#include "zigbee_Data_proc.h"
#include "send_queue.h"
#include "SL651_2014.h"
uint32_t g_u32TotalButtomTrackCount = 0;
uint32_t g_u32ValidButtomTrackCount = 0;
float g_fWaterDepth_m = 0.0;


// 命令定义（保持不变）
const uint8_t RDI_SET_DEFAULT_PARA[] = {"CR1\r\n"};
const uint8_t RDI_SET_DEFAULT_PARA_BACK[] = {0x43, 0x52 , 0x31 , 0x0D , 0x0A , 0x5B , 0x50 , 0x61 , 0x72 , 0x61 , 0x6D , 0x65 , 0x74 , 0x65 
    , 0x72 , 0x73 , 0x20 , 0x73 , 0x65 , 0x74 , 0x20 , 0x74 , 0x6F , 0x20 , 0x46 , 0x41 , 0x43 , 0x54 , 0x4F , 0x52 , 0x59 , 0x20 , 0x64 , 0x65 
    , 0x66 , 0x61 , 0x75 , 0x6C , 0x74 , 0x73 , 0x5D , 0x0D , 0x0A , 0x0D , 0x0A , 0x3E};
const uint8_t RDI_EXPORT_EARTH_COORDINATES[] = {"EX 11111\r\n"};
const uint8_t RDI_EXPORT_EARTH_COORDINATES_BACK[] = {0x45 , 0x58 , 0x20 , 0x31 , 0x31 , 0x31 , 0x31 , 0x31 , 0x0D , 0x0A , 0x3E };
const uint8_t RDI_START_MEASURE[] = {"CS\r\n"};
const uint8_t RDI_START_MEASURE_BACK[] = {"CS\r\n>"};
const uint8_t RDI_STOP_MEASURE[] = {"CSTOP\r\n"};
const uint8_t RDI_STOP_MEASURE_BACK[] = {"CSTOP\r\n>"};

// 字节序转换函数（保持不变）
static inline uint16_t le16_to_cpu(const uint8_t* data) {
    return (data[1] << 8) | data[0];
}


static inline int16_t le16_to_cpu_int16(const uint8_t* data) {
    return (int16_t)le16_to_cpu(data);
}

// ========== 环形缓冲区实现 ==========
void rdi_ringbuffer_init(RDI_RingBuffer *rb)
{
    if (rb == NULL) return;
    
    rb->read_pos = 0;
    rb->write_pos = 0;
    rb->size = 0;
    pthread_mutex_init(&rb->mutex, NULL);
}

int rdi_ringbuffer_write(RDI_RingBuffer *rb, const uint8_t *data, int len)
{
    if (rb == NULL || data == NULL || len <= 0) {
        return 0;
    }
    
    pthread_mutex_lock(&rb->mutex);
    
    int available_space = RDI_DATA_BUFFER_SIZE - rb->size;
    int write_len = (len > available_space) ? available_space : len;
    
    if (write_len <= 0) {
        pthread_mutex_unlock(&rb->mutex);
        LOG(LOG_WARNING, "Ring buffer full, cannot write %d bytes", len);
        return 0;
    }
    
    // 计算第一次写入长度（到缓冲区末尾）
    int first_chunk = RDI_DATA_BUFFER_SIZE - rb->write_pos;
    if (first_chunk > write_len) {
        first_chunk = write_len;
    }
    
    // 第一次写入
    memcpy(rb->buffer + rb->write_pos, data, first_chunk);
    
    // 第二次写入（如果需要回绕）
    int second_chunk = write_len - first_chunk;
    if (second_chunk > 0) {
        memcpy(rb->buffer, data + first_chunk, second_chunk);
        rb->write_pos = second_chunk;
    } else {
        rb->write_pos += first_chunk;
    }
    
    // 确保写指针在有效范围内
    if (rb->write_pos >= RDI_DATA_BUFFER_SIZE) {
        rb->write_pos = 0;
    }
    
    rb->size += write_len;
    
    pthread_mutex_unlock(&rb->mutex);
    
    LOG(LOG_DEBUG, "Ring buffer write: %d bytes, total size: %d", write_len, rb->size);
    return write_len;
}

int rdi_ringbuffer_peek(RDI_RingBuffer *rb, uint8_t *buffer, int offset, int len)
{
    if (rb == NULL || buffer == NULL || len <= 0) {
        return 0;
    }
    
    pthread_mutex_lock(&rb->mutex);
    
    if (rb->size - offset < len) {
        len = rb->size - offset;
    }
    
    if (len <= 0) {
        pthread_mutex_unlock(&rb->mutex);
        return 0;
    }
    
    // 计算读取位置
    int read_pos = (rb->read_pos + offset) % RDI_DATA_BUFFER_SIZE;
    
    // 计算第一次读取长度
    int first_chunk = RDI_DATA_BUFFER_SIZE - read_pos;
    if (first_chunk > len) {
        first_chunk = len;
    }
    
    // 第一次读取
    memcpy(buffer, rb->buffer + read_pos, first_chunk);
    
    // 第二次读取（如果需要回绕）
    int second_chunk = len - first_chunk;
    if (second_chunk > 0) {
        memcpy(buffer + first_chunk, rb->buffer, second_chunk);
    }
    
    pthread_mutex_unlock(&rb->mutex);
    
    return len;
}

void rdi_ringbuffer_consume(RDI_RingBuffer *rb, int len)
{
    if (rb == NULL || len <= 0) {
        return;
    }
    
    pthread_mutex_lock(&rb->mutex);
    
    if (len > rb->size) {
        len = rb->size;
    }
    
    rb->read_pos = (rb->read_pos + len) % RDI_DATA_BUFFER_SIZE;
    rb->size -= len;
    
    pthread_mutex_unlock(&rb->mutex);
    
    LOG(LOG_DEBUG, "Ring buffer consume: %d bytes, remaining: %d", len, rb->size);
}

int rdi_ringbuffer_available(RDI_RingBuffer *rb)
{
    if (rb == NULL) return 0;
    
    pthread_mutex_lock(&rb->mutex);
    int size = rb->size;
    pthread_mutex_unlock(&rb->mutex);
    
    return size;
}

void rdi_ringbuffer_clear(RDI_RingBuffer *rb)
{
    if (rb == NULL) return;
    
    pthread_mutex_lock(&rb->mutex);
    rb->read_pos = 0;
    rb->write_pos = 0;
    rb->size = 0;
    pthread_mutex_unlock(&rb->mutex);
    
    LOG(LOG_DEBUG, "Ring buffer cleared");
}

// ========== 数据包队列实现 ==========
void rdi_packetqueue_init(RDI_PacketQueue *pq)
{
    if (pq == NULL) return;
    
    pq->read_index = 0;
    pq->write_index = 0;
    pq->count = 0;
    pthread_mutex_init(&pq->mutex, NULL);
    
    for (int i = 0; i < RDI_PACKET_QUEUE_SIZE; i++) {
        pq->packets[i] = NULL;
        pq->packet_sizes[i] = 0;
    }
}

bool rdi_packetqueue_push(RDI_PacketQueue *pq, const uint8_t *packet, int size)
{
    if (pq == NULL || packet == NULL || size <= 0 || size > RDI_MAX_PACKET_SIZE) {
        return false;
    }
    
    pthread_mutex_lock(&pq->mutex);
    
    if (pq->count >= RDI_PACKET_QUEUE_SIZE) {
        pthread_mutex_unlock(&pq->mutex);
        LOG(LOG_WARNING, "Packet queue full, cannot push packet of size %d", size);
        return false;
    }
    
    // 分配内存并复制数据包
    uint8_t *packet_copy = malloc(size);
    if (packet_copy == NULL) {
        pthread_mutex_unlock(&pq->mutex);
        LOG(LOG_ERROR, "Failed to allocate memory for packet of size %d", size);
        return false;
    }
    
    memcpy(packet_copy, packet, size);
    pq->packets[pq->write_index] = packet_copy;
    pq->packet_sizes[pq->write_index] = size;
    pq->write_index = (pq->write_index + 1) % RDI_PACKET_QUEUE_SIZE;
    pq->count++;
    
    pthread_mutex_unlock(&pq->mutex);
    
    LOG(LOG_DEBUG, "Packet pushed to queue: size=%d, count=%d", size, pq->count);
    return true;
}


bool rdi_packetqueue_pop(RDI_PacketQueue *pq, uint8_t **packet, int *size)
{
    if (pq == NULL || packet == NULL || size == NULL) {
        return false;
    }
    
    pthread_mutex_lock(&pq->mutex);
    
    if (pq->count == 0) {
        pthread_mutex_unlock(&pq->mutex);
        return false;
    }
    
    *packet = pq->packets[pq->read_index];
    *size = pq->packet_sizes[pq->read_index];
    
    pq->packets[pq->read_index] = NULL;
    pq->packet_sizes[pq->read_index] = 0;
    pq->read_index = (pq->read_index + 1) % RDI_PACKET_QUEUE_SIZE;
    pq->count--;
    
    pthread_mutex_unlock(&pq->mutex);
    
    return true;
}

int rdi_packetqueue_count(RDI_PacketQueue *pq)
{
    if (pq == NULL) return 0;
    
    pthread_mutex_lock(&pq->mutex);
    int count = pq->count;
    pthread_mutex_unlock(&pq->mutex);
    
    return count;
}

void rdi_packetqueue_clear(RDI_PacketQueue *pq)
{
    if (pq == NULL) return;
    
    pthread_mutex_lock(&pq->mutex);
    
    for (int i = 0; i < RDI_PACKET_QUEUE_SIZE; i++) {
        if (pq->packets[i] != NULL) {
            free(pq->packets[i]);
            pq->packets[i] = NULL;
            pq->packet_sizes[i] = 0;
        }
    }
    
    pq->read_index = 0;
    pq->write_index = 0;
    pq->count = 0;
    
    pthread_mutex_unlock(&pq->mutex);
    
    LOG(LOG_DEBUG, "Packet queue cleared");
}

// ========== 状态机初始化 ==========
void rdi_state_machine_init(void)
{
    memset(&g_rdiSM, 0, sizeof(RDI_StateMachine));
    
    g_rdiSM.state = RDI_STATE_IDLE;
    g_rdiSM.cmdIndex = 0;
    g_rdiSM.dataPacketReady = false;
    
    // 初始化环形缓冲区
    rdi_ringbuffer_init(&g_rdiSM.dataBuffer);
    
    // 初始化数据包队列
    rdi_packetqueue_init(&g_rdiSM.packetQueue);
    
    LOG(LOG_DEBUG, "RDI state machine initialized");
}

// ========== 命令处理函数 ==========

// 清空命令缓冲区
static void clear_command_buffer(RDI_StateMachine* sm)
{
    if (sm == NULL) return;
    
    sm->cmdIndex = 0;
}

// 检查响应
void check_for_response(RDI_StateMachine* sm, const uint8_t* expected, 
                              size_t expected_len, bool* flag, const char* name)
{
    if (sm == NULL || *flag) return; // 已经收到
    
    if (sm->cmdIndex >= (int)expected_len) {
        for (int i = 0; i <= sm->cmdIndex - (int)expected_len; i++) {
            if (memcmp(sm->cmdBuffer + i, expected, expected_len) == 0) {
                LOG(LOG_DEBUG, "RDI %s ack received", name);
                *flag = true;
                
                // 移除已处理的数据
                int remaining = sm->cmdIndex - (i + expected_len);
                if (remaining > 0) {
                    memmove(sm->cmdBuffer, sm->cmdBuffer + i + expected_len, remaining);
                }
                sm->cmdIndex = remaining;
                break;
            }
        }
    }
}

// 处理命令响应
void process_command_responses(RDI_StateMachine* sm)
{
    if (sm == NULL || sm->cmdIndex == 0) return;
    
    // 检查各种回码
    check_for_response(sm, RDI_SET_DEFAULT_PARA_BACK, sizeof(RDI_SET_DEFAULT_PARA_BACK),
                      &sm->defaultParaAckReceived, "default para");
    
    check_for_response(sm, RDI_EXPORT_EARTH_COORDINATES_BACK, sizeof(RDI_EXPORT_EARTH_COORDINATES_BACK),
                      &sm->earthCoordAckReceived, "earth coordinates");
    
    check_for_response(sm, RDI_START_MEASURE_BACK, sizeof(RDI_START_MEASURE_BACK),
                      &sm->startMeasureAckReceived, "start measure acked");
    
    check_for_response(sm, RDI_STOP_MEASURE_BACK, sizeof(RDI_STOP_MEASURE_BACK),
                      &sm->stopMeasureAckReceived, "stop measure");
}

// ========== 数据包处理函数 ==========

// 修改check_data_packet_complete函数,添加包头检测日志
bool check_data_packet_complete(RDI_StateMachine* sm)
{
    if (sm == NULL || rdi_ringbuffer_available(&sm->dataBuffer) < 4) {
        return false;
    }
    
    int available_data = rdi_ringbuffer_available(&sm->dataBuffer);
    LOG(LOG_DEBUG, "Checking packet completeness: %d bytes available", available_data);
    
    // 查找有效的包头 (0x7F 0x7F)
    int header_pos = -1;
    uint8_t test_buffer[4];
    
    for (int i = 0; i <= available_data - 4; i++) {
        if (rdi_ringbuffer_peek(&sm->dataBuffer, test_buffer, i, 2) >= 2) {
            if (test_buffer[0] == 0x7F && test_buffer[1] == 0x7F) {
                header_pos = i;
                LOG(LOG_INFO, "Found valid header at position %d", header_pos);
                break;
            }
        }
    }
    
    if (header_pos == -1) {
        // 没有找到有效包头
        if (available_data > 1000) {
            LOG(LOG_WARNING, "No valid header found in %d bytes, clearing buffer", available_data);
            
            // 输出前16字节用于调试
            uint8_t debug_buffer[16];
            int debug_len = rdi_ringbuffer_peek(&sm->dataBuffer, debug_buffer, 0, 
                (available_data < 16) ? available_data : 16);
            LOG(LOG_DEBUG, "First %d bytes:", debug_len);
            for (int i = 0; i < debug_len; i++) {
                LOG(LOG_DEBUG, "  [%d] = 0x%02X", i, debug_buffer[i]);
            }
            
            rdi_ringbuffer_clear(&sm->dataBuffer);
        }
        return false;
    }
    
    // 跳过包头前的无效数据
    if (header_pos > 0) {
        LOG(LOG_DEBUG, "Discarding %d invalid bytes before header", header_pos);
        rdi_ringbuffer_consume(&sm->dataBuffer, header_pos);
        available_data = rdi_ringbuffer_available(&sm->dataBuffer);
    }
    
    // 获取数据包长度
    uint8_t size_bytes[2];
    if (rdi_ringbuffer_peek(&sm->dataBuffer, size_bytes, 2, 2) < 2) {
        return false;
    }
    
    uint16_t ensemble_bytes = le16_to_cpu(size_bytes);
    uint32_t total_packet_size = ensemble_bytes + 2;
    
    LOG(LOG_INFO, "Packet check: ensemble_bytes=%u, total_size=%u, available=%d", 
        ensemble_bytes, total_packet_size, available_data);
    
    // 验证数据包大小是否合理
    if (total_packet_size < sizeof(rdi_header_t) || 
        total_packet_size > RDI_MAX_PACKET_SIZE) {
        LOG(LOG_ERROR, "Invalid packet size: %u bytes, discarding header", total_packet_size);
        
        // 输出错误数据用于调试
        uint8_t error_buffer[10];
        int error_len = rdi_ringbuffer_peek(&sm->dataBuffer, error_buffer, 0, 
            (available_data < 10) ? available_data : 10);
        LOG(LOG_DEBUG, "Error data (first %d bytes):", error_len);
        for (int i = 0; i < error_len; i++) {
            LOG(LOG_DEBUG, "  [%d] = 0x%02X", i, error_buffer[i]);
        }
        
        rdi_ringbuffer_consume(&sm->dataBuffer, 2); // 只丢弃包头
        return false;
    }
    
    if (available_data >= total_packet_size) 
    {
        // 提取完整的数据包到队列
        uint8_t packet_buffer[RDI_MAX_PACKET_SIZE];
        if (rdi_ringbuffer_peek(&sm->dataBuffer, packet_buffer, 0, total_packet_size) >= total_packet_size) 
        {
            // 验证包头完整性
            if (packet_buffer[0] == 0x7F && packet_buffer[1] == 0x7F) 
            {
                if (rdi_packetqueue_push(&sm->packetQueue, packet_buffer, total_packet_size)) 
                {
                    rdi_ringbuffer_consume(&sm->dataBuffer, total_packet_size);
                    LOG(LOG_DEBUG, "Packet queued: %u bytes, queue count: %d", total_packet_size, rdi_packetqueue_count(&sm->packetQueue));
                    return true;
                } 
                else 
                {
                    LOG(LOG_WARNING, "Failed to queue packet of size %u", total_packet_size);
                }
            } else {
                LOG(LOG_ERROR, "Packet header corrupted after extraction");
                rdi_ringbuffer_consume(&sm->dataBuffer, 2); // 丢弃包头
            }
        }
    } 
    else 
    {
        LOG(LOG_DEBUG, "Incomplete packet: need %u, have %d", total_packet_size, available_data);
    }
    
    return false;
}

// ========== 设备命令函数 ==========

int send_rdi_set_default_para(void)
{
    int writeBytes = 0;
    
    writeBytes = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, 
                      RDI_SET_DEFAULT_PARA, sizeof(RDI_SET_DEFAULT_PARA)-1);
    if(writeBytes < sizeof(RDI_SET_DEFAULT_PARA)-1)
    {
        LOG(LOG_ERROR, "send_rdi_set_default_para -1");
        return ERROR;
    }
    LOG(LOG_DEBUG, "RDI set default para sent, length: %d", writeBytes);
    LOG_ARRAY(LOG_DEBUG, RDI_SET_DEFAULT_PARA, sizeof(RDI_SET_DEFAULT_PARA)-1, "%c");
    return SUCCESS;
}

int send_rdi_export_earth_coordinates(void)
{
    int writeBytes = 0;
    
    writeBytes = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, 
                      RDI_EXPORT_EARTH_COORDINATES, sizeof(RDI_EXPORT_EARTH_COORDINATES)-1);
    if(writeBytes < sizeof(RDI_EXPORT_EARTH_COORDINATES)-1)
    {
        LOG(LOG_ERROR, "send_rdi_export_earth_coordinates -1");
        return ERROR;
    }
    LOG(LOG_DEBUG, "RDI export earth coordinates sent, length: %d", writeBytes);
    LOG_ARRAY(LOG_DEBUG, RDI_EXPORT_EARTH_COORDINATES, sizeof(RDI_EXPORT_EARTH_COORDINATES)-1, "%c");
    return SUCCESS;
}

int send_rdi_start_measure(void)
{
    int writeBytes = 0;
    
    writeBytes = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, 
                      RDI_START_MEASURE, sizeof(RDI_START_MEASURE)-1);
    if(writeBytes < sizeof(RDI_START_MEASURE)-1)
    {
        LOG(LOG_ERROR, "send_rdi_start_measure -1");
        return ERROR;
    }
    LOG(LOG_DEBUG, "RDI start measure sent, length: %d", writeBytes);
    LOG_ARRAY(LOG_DEBUG, RDI_START_MEASURE, sizeof(RDI_START_MEASURE)-1, "%c");
    return SUCCESS;
}

int send_rdi_stop_measure(void)
{
    int writeBytes = 0;
    
    writeBytes = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, 
                      RDI_STOP_MEASURE, sizeof(RDI_STOP_MEASURE)-1);
    if(writeBytes < sizeof(RDI_STOP_MEASURE)-1)
    {
        LOG(LOG_ERROR, "send_rdi_stop_measure -1");
        return ERROR;
    }
    LOG(LOG_DEBUG, "RDI stop measure sent, length: %d", writeBytes);
    return SUCCESS;
}

// ========== 状态机处理函数 ==========

// 超时处理
static void handle_timeout(RDI_StateMachine* sm, int* retryCount, RDI_State retryState, const char* operation)
{
    if (*retryCount < RDI_CONFIG_RETRY_COUNT) {
        (*retryCount)++;
        LOG(LOG_WARNING, "RDI %s timeout, retry %d/%d", operation, *retryCount, RDI_CONFIG_RETRY_COUNT);
        sm->state = retryState;
        clear_command_buffer(sm);
    } else {
        LOG(LOG_ERROR, "RDI %s max retries reached", operation);
        sm->state = RDI_STATE_ERROR;
    }
}



// 全局状态机变量
RDI_StateMachine g_rdiSM;

// 设置启动信号
void set_rdi_start_signal(bool signal) {
    if (signal) {
        force_reset_rdi_state_machine();
        g_rdiSM.startSignal = true;
        LOG(LOG_DEBUG, "RDI start signal set");
    }
}

// 设置停止信号
void set_rdi_stop_signal(bool signal) {
    if (signal) {
        g_rdiSM.stopSignal = true;
        LOG(LOG_DEBUG, "RDI stop signal set");
    }
}


// 强制重置状态机
void force_reset_rdi_state_machine(void) 
{
    RDI_State oldState = g_rdiSM.state;
    
    // 清空命令缓冲区
    clear_command_buffer(&g_rdiSM);
    
    // 清空环形缓冲区
    rdi_ringbuffer_clear(&g_rdiSM.dataBuffer);
    
    // 清空数据包队列
    rdi_packetqueue_clear(&g_rdiSM.packetQueue);
    
    // 重置状态
    memset(&g_rdiSM, 0, sizeof(RDI_StateMachine));
    g_rdiSM.state = RDI_STATE_IDLE;
    
    // 重新初始化缓冲区
    rdi_ringbuffer_init(&g_rdiSM.dataBuffer);
    rdi_packetqueue_init(&g_rdiSM.packetQueue);
    
    LOG(LOG_DEBUG, "RDI state machine force reset from state %d to IDLE", oldState);
}

// 重置状态机
void reset_rdi_state_machine(void) {
    force_reset_rdi_state_machine();
}

// 状态机定时处理
void RDI_StateMachine_TimerProcess(void) {
    RDI_StateMachine_Process(NULL, 0);
}

// 主状态机处理函数
int RDI_StateMachine_Process(uint8_t* newData, int newDataLen) 
{
    RDI_StateMachine* sm = &g_rdiSM;
    uint64_t currentTime = getCurrentTimeMs();
    int consumed = 0;
    
    // ========== 1. 处理新接收的数据 ==========
    if (newData != NULL && newDataLen > 0) {
        LOG(LOG_INFO, "Processing %d bytes of new data in state %d", newDataLen, sm->state);
        
        // 检查新数据中是否包含测量数据包头
        bool has_measurement_data = false;
        for (int i = 0; i <= newDataLen - 2; i++) {
            if (newData[i] == 0x7F && newData[i+1] == 0x7F) {
                has_measurement_data = true;
                //LOG(LOG_DEBUG, "Found measurement header (0x7F 0x7F) in new data at position %d", i);
                break;
            }
        }
        
        // 根据当前状态和数据类型决定数据流向
        switch (sm->state) {
            case RDI_STATE_WAIT_START_MEASURE_REC:
                // 在等待开始测量回码时,如果收到测量数据,优先处理测量数据
                if (has_measurement_data) {
                    LOG(LOG_DEBUG, "Measurement data received while waiting for start ack, switching to measuring");
                    sm->measurementDataDetected = true;
                    
                    // 测量数据写入环形缓冲区
                    consumed = rdi_ringbuffer_write(&sm->dataBuffer, newData, newDataLen);
                    
                    // 如果还有命令响应（如">"）,也写入命令缓冲区
                    if (consumed < newDataLen) {
                        int remaining = newDataLen - consumed;
                        int cmd_space = sizeof(sm->cmdBuffer) - sm->cmdIndex;
                        int copy_len = (remaining > cmd_space) ? cmd_space : remaining;
                        if (copy_len > 0) {
                            memcpy(sm->cmdBuffer + sm->cmdIndex, newData + consumed, copy_len);
                            sm->cmdIndex += copy_len;
                            consumed += copy_len;
                        }
                    }
                } else {
                    // 没有测量数据,作为命令响应处理
                    int space = sizeof(sm->cmdBuffer) - sm->cmdIndex;
                    int copy_len = (newDataLen > space) ? space : newDataLen;
                    if (copy_len > 0) {
                        memcpy(sm->cmdBuffer + sm->cmdIndex, newData, copy_len);
                        sm->cmdIndex += copy_len;
                        consumed = copy_len;
                    }
                }
                break;
                
            case RDI_STATE_MEASURING:
                // 测量状态：数据可能包含测量数据和命令响应
                if (has_measurement_data) {
                    // 测量数据,写入环形缓冲区
                    consumed = rdi_ringbuffer_write(&sm->dataBuffer, newData, newDataLen);
                } else {
                    // 检查是否为停止命令响应
                    bool is_stop_response = false;
                    if (newDataLen >= sizeof(RDI_STOP_MEASURE_BACK)-1) {
                        for (int i = 0; i <= newDataLen - (sizeof(RDI_STOP_MEASURE_BACK)-1); i++) {
                            if (memcmp(newData + i, RDI_STOP_MEASURE_BACK, sizeof(RDI_STOP_MEASURE_BACK)-1) == 0) {
                                is_stop_response = true;
                                break;
                            }
                        }
                    }
                    
                    if (is_stop_response) {
                        // 停止命令响应,写入命令缓冲区
                        int space = sizeof(sm->cmdBuffer) - sm->cmdIndex;
                        int copy_len = (newDataLen > space) ? space : newDataLen;
                        if (copy_len > 0) {
                            memcpy(sm->cmdBuffer + sm->cmdIndex, newData, copy_len);
                            sm->cmdIndex += copy_len;
                            consumed = copy_len;
                        }
                    } else {
                        // 可能是测量数据的一部分（没有包头）或其他数据,写入环形缓冲区
                        consumed = rdi_ringbuffer_write(&sm->dataBuffer, newData, newDataLen);
                    }
                }
                break;
                
            default:
            {
                // 非测量状态：所有数据都视为命令响应
                int space = sizeof(sm->cmdBuffer) - sm->cmdIndex;
                int copy_len = (newDataLen > space) ? space : newDataLen;
                if (copy_len > 0) {
                    memcpy(sm->cmdBuffer + sm->cmdIndex, newData, copy_len);
                    sm->cmdIndex += copy_len;
                    consumed = copy_len;
                }
                break;
            }
        }
        
        // 记录日志
        if (consumed > 0) {
            LOG(LOG_DEBUG, "RDI processed %d/%d bytes (state: %d)", consumed, newDataLen, sm->state);
        }
    }
    
    // ========== 2. 处理命令响应 ==========
    process_command_responses(sm);
    
    
    // ========== 3. 状态机主循环 ==========
    switch (sm->state) {
        case RDI_STATE_IDLE:
            if (sm->startSignal) {
                LOG(LOG_DEBUG, "RDI start signal received, starting configuration");
                force_reset_rdi_state_machine();
                sm->startSignal = false;
                sm->state = RDI_STATE_SEND_DEFAULT_PARA;
                sm->defaultParaRetryCount = 0;
                DMA_5213_POWER_ON(RS232_COM);
            }
            break;
            
        case RDI_STATE_SEND_DEFAULT_PARA:
            if (send_rdi_set_default_para() == SUCCESS) {
                LOG(LOG_DEBUG, "RDI default para sent, waiting for response");
                sm->state = RDI_STATE_WAIT_DEFAULT_PARA_REC;
                sm->timerStart = currentTime;
            } else {
                LOG(LOG_ERROR, "Failed to send RDI default para");
                sm->state = RDI_STATE_ERROR;
            }
            break;
            
        case RDI_STATE_WAIT_DEFAULT_PARA_REC:
            if (sm->defaultParaAckReceived) {
                LOG(LOG_DEBUG, "RDI default para ack confirmed");
                sm->defaultParaAckReceived = false;
                sm->state = RDI_STATE_SEND_EARTH_COORD;
                sm->earthCoordRetryCount = 0;
                clear_command_buffer(sm);
            } else if (currentTime - sm->timerStart > 3000) {
                handle_timeout(sm, &sm->defaultParaRetryCount, RDI_STATE_SEND_DEFAULT_PARA, 
                              "default para");
            }
            break;
            
        case RDI_STATE_SEND_EARTH_COORD:
            if (send_rdi_export_earth_coordinates() == SUCCESS) {
                LOG(LOG_DEBUG, "RDI earth coordinates sent, waiting for response");
                sm->state = RDI_STATE_WAIT_EARTH_COORD_REC;
                sm->timerStart = currentTime;
            } else {
                LOG(LOG_ERROR, "Failed to send RDI earth coordinates");
                sm->state = RDI_STATE_ERROR;
            }
            break;
            
        case RDI_STATE_WAIT_EARTH_COORD_REC:
            if (sm->earthCoordAckReceived) {
                LOG(LOG_DEBUG, "RDI earth coordinates ack confirmed");
                sm->earthCoordAckReceived = false;
                sm->state = RDI_STATE_SEND_START_MEASURE;
                sm->startMeasureRetryCount = 0;
                clear_command_buffer(sm);
            } else if (currentTime - sm->timerStart > 3000) {
                handle_timeout(sm, &sm->earthCoordRetryCount, RDI_STATE_SEND_EARTH_COORD, 
                              "earth coordinates");
            }
            break;
            
        case RDI_STATE_SEND_START_MEASURE:
            if (sm->startMeasureAckReceived) 
            {
                LOG(LOG_DEBUG, "RDI start measure ack confirmed, entering measuring state");
                sm->startMeasureAckReceived = false;
                sm->state = RDI_STATE_MEASURING;
                sm->isMeasuring = true;
                clear_command_buffer(sm);
                
                // 检查环形缓冲区中是否有等待的测量数据
                if (rdi_ringbuffer_available(&sm->dataBuffer) > 0) 
                {
                    LOG(LOG_DEBUG, "Found %d bytes in ring buffer, checking for packets", rdi_ringbuffer_available(&sm->dataBuffer));
                }
            } 
            // 检查是否检测到测量数据
            else if (sm->measurementDataDetected) 
            {
                LOG(LOG_DEBUG, "Measurement data detected while waiting for start ack, switching to measuring state");
                sm->measurementDataDetected = false;
                sm->state = RDI_STATE_MEASURING;
                sm->isMeasuring = true;
                clear_command_buffer(sm);
                
                // 记录测量数据到达时间
                LOG(LOG_INFO, "RDI measurement started with data detection (no ack received)");
            }
            // 检查命令缓冲区中是否有测量数据包头
            else if (sm->cmdIndex >= 2) 
            {
                for (int i = 0; i <= sm->cmdIndex - 2; i++) 
                {
                    if (sm->cmdBuffer[i] == 0x7F && sm->cmdBuffer[i+1] == 0x7F) {
                        LOG(LOG_DEBUG, "Found measurement header in command buffer, switching to measuring");
                        
                        // 将命令缓冲区中的数据转移到环形缓冲区
                        int move_len = sm->cmdIndex - i;
                        if (move_len > 0) {
                            int written = rdi_ringbuffer_write(&sm->dataBuffer, sm->cmdBuffer + i, move_len);
                            LOG(LOG_DEBUG, "Moved %d bytes from command buffer to ring buffer", written);
                        }
                        
                        sm->state = RDI_STATE_MEASURING;
                        sm->isMeasuring = true;
                        clear_command_buffer(sm);
                        break;
                    }
                }
            }
            // 超时处理
            else if (currentTime - sm->timerStart > 5000) 
            {
                if (sm->startMeasureRetryCount < RDI_CONFIG_RETRY_COUNT) 
                {
                    send_rdi_start_measure();
                    sm->startMeasureRetryCount++;
                    LOG(LOG_WARNING, "RDI start measure timeout, retry %d/%d", sm->startMeasureRetryCount, RDI_CONFIG_RETRY_COUNT);
                    sm->state = RDI_STATE_SEND_START_MEASURE;
                    clear_command_buffer(sm);
                } 
                else 
                {
                    LOG(LOG_ERROR, "RDI start measure max retries reached");
                    
                    // 即使超时,如果环形缓冲区中有数据,也切换到测量状态
                    if (rdi_ringbuffer_available(&sm->dataBuffer) > 100) {
                        LOG(LOG_WARNING, "But found %d bytes in ring buffer, switching to measuring state",
                            rdi_ringbuffer_available(&sm->dataBuffer));
                        sm->state = RDI_STATE_MEASURING;
                        sm->isMeasuring = true;
                    } else {
                        sm->state = RDI_STATE_ERROR;
                    }
                }
            }
        break;
            
        case RDI_STATE_WAIT_START_MEASURE_REC:
            if (sm->startMeasureAckReceived) 
            {
                LOG(LOG_DEBUG, "RDI start measure ack confirmed, entering measuring state");
                sm->startMeasureAckReceived = false;
                sm->state = RDI_STATE_MEASURING;
                sm->isMeasuring = true;
                clear_command_buffer(sm);
            } 
            else if (currentTime - sm->timerStart > 1500) 
            {
                if (sm->startMeasureRetryCount < RDI_CONFIG_RETRY_COUNT) 
                {
                    sm->startMeasureRetryCount++;
                    LOG(LOG_WARNING, "RDI start measure timeout, retry %d/%d", 
                        sm->startMeasureRetryCount, RDI_CONFIG_RETRY_COUNT);
                    sm->state = RDI_STATE_SEND_START_MEASURE;
                    clear_command_buffer(sm);
                } else {
                    LOG(LOG_ERROR, "RDI start measure max retries reached");
                    sm->state = RDI_STATE_ERROR;
                }
            }
            break;
            
        case RDI_STATE_MEASURING:
        {
            // 从环形缓冲区提取完整数据包到队列
            bool packet_extracted = false;
            int packets_extracted = 0;
            do 
            {
                packet_extracted = check_data_packet_complete(sm);
                if (packet_extracted) 
                {
                    packets_extracted++;
                }
            } while (packet_extracted && packets_extracted < 5); // 每次最多提取5个数据包,避免长时间阻塞
            
            if (packets_extracted > 0) {
                LOG(LOG_DEBUG, "Extracted %d packets from ring buffer to queue", packets_extracted);
            }
            
            // 处理队列中的数据包（每次最多处理一个）
            if (rdi_packetqueue_count(&sm->packetQueue) > 0) {
                int queue_count = rdi_packetqueue_count(&sm->packetQueue);
                if (queue_count > 3) {
                    LOG(LOG_WARNING, "Packet queue has %d packets, processing backlog", queue_count);
                }
                
                // 处理一个数据包
                int processed = process_measurement_data(sm);
                if (processed > 0) {
                    LOG(LOG_DEBUG, "Processed 1 packet (%d bytes), %d remaining in queue", 
                        processed, rdi_packetqueue_count(&sm->packetQueue));
                }
            }
            
            // 处理停止信号
            if (sm->stopSignal) {
                LOG(LOG_DEBUG, "RDI stop signal received in measuring state");
                sm->stopSignal = false;
                sm->state = RDI_STATE_SEND_STOP_MEASURE;
                sm->stopMeasureRetryCount = 0;
                sm->isMeasuring = false;
            }
            break;
        }
        case RDI_STATE_SEND_STOP_MEASURE:
            if (send_rdi_stop_measure() == SUCCESS) {
                LOG(LOG_DEBUG, "RDI stop measure sent, waiting for response");
                sm->state = RDI_STATE_WAIT_STOP_MEASURE_REC;
                sm->timerStart = currentTime;
            } else {
                LOG(LOG_ERROR, "Failed to send RDI stop measure");
                sm->state = RDI_STATE_ERROR;
            }
            break;
            
        case RDI_STATE_WAIT_STOP_MEASURE_REC:
            if (sm->stopMeasureAckReceived) {
                LOG(LOG_DEBUG, "RDI stop measure ack confirmed");
                sm->stopMeasureAckReceived = false;
                sm->state = RDI_STATE_STOP_END;
                clear_command_buffer(sm);
            } else if (currentTime - sm->timerStart > 3000) {
                handle_timeout(sm, &sm->stopMeasureRetryCount, RDI_STATE_SEND_STOP_MEASURE, 
                              "stop measure");
            }
            break;
            
        case RDI_STATE_STOP_END:
            //DMA_5213_POWER_OFF(RS232_COM);
            sm->state = RDI_STATE_IDLE;
            sm->isMeasuring = false;
            rdi_ringbuffer_clear(&sm->dataBuffer);
            rdi_packetqueue_clear(&sm->packetQueue);
            LOG(LOG_DEBUG, "RDI stopped and powered off");
            break;
            
        case RDI_STATE_ERROR:
            LOG(LOG_ERROR, "RDI in error state, resetting");
            reset_rdi_state_machine();
            break;
    }
    
    return consumed;
}

// ========== 数据接收处理函数 ==========

int rdi_adcp_recData_Proc(KFIFO_ID pData) 
{
    uint32_t u32fifolen = kfifo_len(pData);

    if (pData == NULL) {
        LOG(LOG_ERROR, "pData is NULL");
        return ERROR;
    }
    
    if(u32fifolen > MAX_FIFO_LEN) {
        LOG(LOG_WARNING, "RDI FIFO overflow, clearing");
        kfifo_clear(pData); 
        return ERROR;
    }

    if(u32fifolen > 0) 
    {
        uint8_t tempbuff[MAX_FIFO_LEN];
        int chunkSize = (u32fifolen > sizeof(tempbuff)) ? sizeof(tempbuff) : u32fifolen;
        
        kfifo_preview(pData, tempbuff, chunkSize);
        LOG(LOG_INFO, "RDI RECEIVE: %d bytes in FIFO, state: %d", chunkSize, g_rdiSM.state);
        
        // 交给状态机处理
        int consumed = RDI_StateMachine_Process(tempbuff, chunkSize);
        
        if(consumed > 0) 
        {
            int getSize = (consumed > u32fifolen) ? u32fifolen : consumed; 
            kfifo_get(pData, tempbuff, getSize);
        }
    }
    
    return SUCCESS;
}

// ========== 测量数据处理函数 ==========

int process_measurement_data(RDI_StateMachine* sm)
{
    if (sm == NULL) {
        LOG(LOG_ERROR, "State machine is NULL");
        return 0;
    }
    
    // 从队列获取数据包
    uint8_t *packet_data = NULL;
    int packet_size = 0;
    
    if (!rdi_packetqueue_pop(&sm->packetQueue, &packet_data, &packet_size)) {
        return 0;
    }
    
    LOG(LOG_DEBUG, "=== Processing queued packet ===");
    LOG(LOG_DEBUG, "Packet size: %d bytes, remaining in queue: %d", 
        packet_size, rdi_packetqueue_count(&sm->packetQueue));
    
     // ===== 原始数据模式处理 =====
     if (g_stTyls_config.u8AdcpRawMode == 1) 
     {
        int ret = send_adcp_raw_data(packet_data, packet_size);
        free(packet_data);
        return ret > 0 ? packet_size : 0;
    }
    else
    {
        // 创建测量结构体
        ADCPMeasurement measurement;
        memset(&measurement, 0, sizeof(ADCPMeasurement));
        measurement.timestamp = getCurrentTimeMs();

        // 解析数据包
        int result = parse_rdi_data(packet_data, packet_size, &measurement);

        // 输出分层流速数据
        if (result > 0 && measurement.num_layers > 0) {
            output_layer_velocities(&measurement);
        }

        // 释放分配的内存
        if (measurement.layers != NULL) {
            free(measurement.layers);
            measurement.layers = NULL;
        }

        // 释放数据包内存
        free(packet_data);

        LOG(LOG_DEBUG, "Packet processing completed: %d bytes", packet_size);
        return packet_size;
    }

    
}
void dump_rdi_packet_debug(const uint8_t *data, size_t data_len, const char *context)
{
    if (data == NULL || data_len == 0) {
        LOG(LOG_DEBUG, "%s: No data to dump", context);
        return;
    }
    
    LOG(LOG_DEBUG, "=== RDI Packet Dump (%s) ===", context);
    LOG(LOG_DEBUG, "Total length: %zu bytes", data_len);
    
    // 打印包头信息
    if (data_len >= 6) {
        LOG(LOG_DEBUG, "Header: %02X %02X %02X %02X %02X %02X",
            data[0], data[1], data[2], data[3], data[4], data[5]);
        LOG(LOG_DEBUG, "  Header ID: 0x%02X%02X", data[0], data[1]);
        LOG(LOG_DEBUG, "  Ensemble bytes: %u", le16_to_cpu(data + 2));
        LOG(LOG_DEBUG, "  Spare byte: 0x%02X", data[4]);
        LOG(LOG_DEBUG, "  Num data types: %u", data[5]);
    }
    
    // 打印偏移量数组
    if (data_len >= 6 + data[5] * 2) {
        LOG(LOG_DEBUG, "Offset array (%u types):", data[5]);
        for (int i = 0; i < data[5]; i++) {
            uint16_t offset = le16_to_cpu(data + 6 + i * 2);
            LOG(LOG_DEBUG, "  [%d] offset=0x%04X (%u)", i, offset, offset);
        }
    }
    
    // 打印数据块信息
    if (data_len >= 6) {
        uint8_t num_types = data[5];
        for (int i = 0; i < num_types && (6 + i*2 + 2) < data_len; i++) {
            uint16_t offset = le16_to_cpu(data + 6 + i * 2);
            if (offset > 0 && offset + 2 <= data_len) {
                uint16_t block_id = le16_to_cpu(data + offset);
                LOG(LOG_DEBUG, "Block %d at offset %u: ID=0x%04X", i, offset, block_id);
            }
        }
    }
}




// ==================== 提取固定引导段 ====================
const rdi_fixed_leader_t* extract_fixed_leader(const uint8_t *data, size_t data_len, uint16_t offset, uint8_t *num_cells, uint8_t *num_beams, int *critical_blocks_found)
{
    if (offset + sizeof(rdi_fixed_leader_t) > data_len) 
    {
        LOG(LOG_WARNING, "Fixed leader exceeds packet boundary");
        return NULL;
    }

    const rdi_fixed_leader_t *fixed_leader = (const rdi_fixed_leader_t *)(data + offset);

    LOG(LOG_DEBUG,"num_cells %d,num_beams %d",fixed_leader->num_cells,fixed_leader->num_beams);
    // 获取单元格和波束数量
    *num_cells =*(uint8_t*) &fixed_leader->num_cells;
    *num_beams =*(uint8_t *) &fixed_leader->num_beams;

    // 验证参数合理性
    if (*num_cells > 200 || *num_beams > 4 || *num_cells == 0 || *num_beams == 0) {
    LOG(LOG_WARNING, "Invalid cells/beams in fixed leader: %u/%u", *num_cells, *num_beams);
    *num_cells = 0;
    *num_beams = 0;
    return NULL;
    }

    LOG(LOG_DEBUG, "Fixed Leader found: %u cells, %u beams", *num_cells, *num_beams);

    if (critical_blocks_found) {
    (*critical_blocks_found)++;
    }

    return fixed_leader;
}

// ==================== 提取可变引导段 ====================
const rdi_variable_leader_t* extract_variable_leader(const uint8_t *data, size_t data_len, 
          uint16_t offset, int *critical_blocks_found)
{
if (offset + sizeof(rdi_variable_leader_t) > data_len) {
LOG(LOG_WARNING, "Variable leader exceeds packet boundary");
return NULL;
}

const rdi_variable_leader_t *variable_leader = (const rdi_variable_leader_t *)(data + offset);

LOG(LOG_DEBUG, "Variable leader found at offset %u", offset);

if (critical_blocks_found) {
(*critical_blocks_found)++;
}

return variable_leader;
}

// ==================== 提取速度数据 ====================
const int16_t* extract_velocity_data(const uint8_t *data, size_t data_len, uint16_t offset,uint16_t num_cells, uint16_t num_beams,uint16_t *velocity_data_size, int *critical_blocks_found)
{
    if (offset + sizeof(uint16_t) >= data_len) {
        return NULL;
    }

    const int16_t *velocity_data = (const int16_t *)(data + offset + sizeof(uint16_t));

    // 计算速度数据所需的大小
    if (num_cells > 0 && num_beams > 0) 
    {
        *velocity_data_size = num_cells * num_beams * sizeof(int16_t);
        size_t velocity_data_offset = (const uint8_t*)velocity_data - data;

        if (velocity_data_offset + *velocity_data_size <= data_len) 
        {
            LOG(LOG_DEBUG, "Velocity data found at offset %u, size: %u bytes", offset, *velocity_data_size);

            if (critical_blocks_found) 
            {
            (   *critical_blocks_found)++;
            }

            return velocity_data;
        } 
        else 
        {
            LOG(LOG_ERROR, "Velocity data exceeds packet boundary");
            *velocity_data_size = 0;
            return NULL;
        }
    } 
    else 
    {
        LOG(LOG_WARNING, "Velocity data found but no valid cell/beam count");
        *velocity_data_size = 0;
        return NULL;
    }
}

// ==================== 提取底跟踪数据 ====================
const rdi_bottom_track_t* extract_bottom_track(const uint8_t *data, size_t data_len, uint16_t offset, int *critical_blocks_found)
{
    if (offset + sizeof(rdi_bottom_track_t) > data_len) 
    {
        return NULL;
    }

    const rdi_bottom_track_t *bottom_track = (const rdi_bottom_track_t *)(data + offset);

    LOG(LOG_DEBUG, "Bottom Track found at offset %u,", offset);
    /* for (int i = 0;i< 4;i++)
    {
        LOG(LOG_DEBUG,"bottom_track.beam_vel[%d] : %02x",i+1,bottom_track->beam_vel[i]);
    } */
    

    if (critical_blocks_found) 
    {
        (*critical_blocks_found)++;
    }

    return bottom_track;
}

// ==================== 处理速度剖面数据 ====================
void process_velocity_profile(const rdi_fixed_leader_t *fixed_leader,const rdi_variable_leader_t *variable_leader,const int16_t *velocity_data,uint16_t num_cells, uint16_t num_beams,ADCPMeasurement *measurement)
{
    if (measurement == NULL || fixed_leader == NULL || variable_leader == NULL || velocity_data == NULL || num_cells == 0 || num_beams == 0) {
        LOG(LOG_ERROR, "Invalid parameters to process_velocity_profile");
        return;
    }

    // 先释放之前的内存
    if (measurement->layers != NULL) 
    {
        free(measurement->layers);
        measurement->layers = NULL;
    }

    // 分配内存存储分层数据
    measurement->layers = malloc(num_cells * sizeof(RDI_LayerVelocity));
    if (measurement->layers == NULL) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for %u layers", num_cells);
        measurement->num_layers = 0;
        return;
    }

    measurement->num_layers = num_cells;

    // 初始化所有层的数据
    for (int i = 0; i < num_cells; i++) 
    {
        RDI_LayerVelocity *layer = &measurement->layers[i];
        memset(layer, 0, sizeof(RDI_LayerVelocity));
        layer->cell_number = i + 1;
        layer->velocity.valid = false;
    }

    // 获取设备参数
    uint16_t cell_size_cm = le16_to_cpu((uint8_t*)&fixed_leader->cell_size);
    uint16_t bin1_distance_cm = le16_to_cpu((uint8_t*)&fixed_leader->bin1_distance);

    // 速度值合理范围检查 (cm/s)
    const float MAX_REASONABLE_VELOCITY = 500.0f;
    const float MIN_REASONABLE_VELOCITY = -500.0f;

    // 计算平均流速的累加器
    float total_east = 0.0f, total_north = 0.0f, total_vertical = 0.0f;
    int valid_layers = 0;

    LOG(LOG_DEBUG, "Processing %u cells with %u beams", num_cells, num_beams);

    for (int cell = 0; cell < num_cells; cell++) 
    {
        RDI_LayerVelocity *layer = &measurement->layers[cell];

        // 计算深度（从水面到单元格中心的距离）
        // 注意：ADCP安装深度需要加上,这里假设安装深度为0或已经在bin1_distance中包含
        float cell_depth = (bin1_distance_cm + cell * cell_size_cm) / 100.0f; // cm to m
        layer->depth = cell_depth;

        // 获取速度数据索引
        int data_index = cell * num_beams;

        // 检查索引边界
        if (data_index < 0 || data_index + num_beams > num_cells * num_beams) 
        {
            layer->velocity.valid = false;
            continue;
        }

        // 读取波束速度（小端字节序）
        int16_t beam1_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 0]);
        int16_t beam2_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 1]);
        int16_t beam3_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 2]);
        int16_t beam4_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 3]);

        // 检查无效数据 (0x8000 = -32768)
        bool valid_data = (beam1_vel != -32768 && beam2_vel != -32768 && beam3_vel != -32768 && beam4_vel != -32768);
        if (valid_data) 
        {
            // 转换为地球坐标系的速度 (mm/s to cm/s)
            float east_vel = beam1_vel / 10.0f;
            float north_vel = beam2_vel / 10.0f;
            float vertical_vel = beam3_vel / 10.0f;

            // 检查速度值是否在合理范围内
            bool reasonable_velocity = (east_vel >= MIN_REASONABLE_VELOCITY && east_vel <= MAX_REASONABLE_VELOCITY) &&
                                        (north_vel >= MIN_REASONABLE_VELOCITY && north_vel <= MAX_REASONABLE_VELOCITY) &&
                                        (vertical_vel >= MIN_REASONABLE_VELOCITY && vertical_vel <= MAX_REASONABLE_VELOCITY);

            if (reasonable_velocity) 
            {
                layer->velocity.east_vel = east_vel;
                layer->velocity.north_vel = north_vel;
                layer->velocity.vertical_vel = vertical_vel;

                // 计算流速大小和方向
                layer->velocity.magnitude = calculate_magnitude(layer->velocity.east_vel, layer->velocity.north_vel);
                layer->velocity.direction = calculate_direction(layer->velocity.east_vel, layer->velocity.north_vel);
                layer->velocity.valid = true;

                // 累加用于平均计算
                total_east += layer->velocity.east_vel;
                total_north += layer->velocity.north_vel;
                total_vertical += layer->velocity.vertical_vel;
                valid_layers++;

                if (cell < 5) 
                { // 只记录前5层调试信息
                    LOG(LOG_DEBUG, "Cell %d: Depth=%.2fm, East=%.2f cm/s, North=%.2f cm/s, ""Vert=%.2f cm/s, Mag=%.2f cm/s, Dir=%.1f deg",
                            cell + 1, cell_depth, layer->velocity.east_vel, layer->velocity.north_vel,
                            layer->velocity.vertical_vel, layer->velocity.magnitude, 
                            layer->velocity.direction);
                }
            } 
            else 
            {
                layer->velocity.valid = false;
            }
        } 
        else 
        {
            layer->velocity.valid = false;
        }
    }

    // 计算平均流速
    if (valid_layers > 0) 
    {
        measurement->average_velocity.east_vel = total_east / valid_layers;
        measurement->average_velocity.north_vel = total_north / valid_layers;
        measurement->average_velocity.vertical_vel = total_vertical / valid_layers;
        measurement->average_velocity.magnitude = calculate_magnitude(measurement->average_velocity.east_vel, measurement->average_velocity.north_vel);
        measurement->average_velocity.direction = calculate_direction(measurement->average_velocity.east_vel, measurement->average_velocity.north_vel);
        measurement->average_velocity.valid = true;

        


        LOG(LOG_DEBUG, "Average Velocity: %.2f cm/s, Direction: %.1f deg, Valid layers: %d/%d",measurement->average_velocity.magnitude,measurement->average_velocity.direction,valid_layers, num_cells);
    } 
    else 
    {
        measurement->average_velocity.valid = false;
        LOG(LOG_WARNING, "No valid velocity data in ensemble");
    }
}

// ==================== 处理底跟踪数据 ====================
void process_bottom_track(const rdi_bottom_track_t *bottom_track,const rdi_variable_leader_t *variable_leader,ADCPMeasurement *measurement)
{
    if (measurement == NULL || bottom_track == NULL) 
    {
        return;
    }
    g_u32TotalButtomTrackCount ++;
    // 检查底跟踪数据是否有效
    bool bt_valid = true;
    for (int i = 0; i < 4; i++) 
    {
        LOG(LOG_DEBUG,"bottom track beam[%d]  vel = %.03f", i,(float)(bottom_track->beam_vel[i] / 10.0f));
        if (bottom_track->beam_vel[i] == -32768) 
        {
            bt_valid = false;
            break;
        }
    }

    measurement->bottom_track_valid = bt_valid;

    if (bt_valid) 
    {
        // 地球坐标系 (速度1=东, 速度2=北, 速度3=上, 速度4=误差)
        float bt_east = le16_to_cpu_int16((uint8_t*)&bottom_track->beam_vel[0]) / 10.0f;  // mm/s to cm/s
        float bt_north = le16_to_cpu_int16((uint8_t*)&bottom_track->beam_vel[1]) / 10.0f;
        float bt_vertical = le16_to_cpu_int16((uint8_t*)&bottom_track->beam_vel[2]) / 10.0f;

        measurement->bottom_velocity.east_vel = bt_east;
        measurement->bottom_velocity.north_vel = bt_north;
        measurement->bottom_velocity.vertical_vel = bt_vertical;
        measurement->bottom_velocity.magnitude = calculate_magnitude(bt_east, bt_north);
        measurement->bottom_velocity.direction = calculate_direction(bt_east, bt_north);
        measurement->bottom_velocity.valid = true;

        // 计算平均底跟踪范围
        float total_range = 0.0f;
        int valid_ranges = 0;
        for (int i = 0; i < 4; i++) 
        {
            uint16_t range = le16_to_cpu((uint8_t*)&bottom_track->beam_range[i]);
            LOG(LOG_DEBUG,"bottom track beam[%d]  range = %.03f", i,range);
            if (range > 0 && range < 65535) 
            {
                total_range += range;
                valid_ranges++;
            }
        }

        if (valid_ranges > 0) 
        {
            // 注意：底跟踪范围是换能器到河底的距离,需要加上换能器安装深度才是水深
            // 这里假设bin1_distance已经包含了换能器安装深度
            measurement->bottom_range = total_range / valid_ranges / 100.0f; // cm to m
        } 
        else 
        {
            measurement->bottom_range = 0.0f;
        }

        // 计算水深：ADCP安装深度 + 底跟踪范围
        // 注意：这里需要知道ADCP安装深度,可以从配置中获取
        float adcp_installation_depth = 0.0f; // 单位：米,需要从配置读取
        measurement->water_depth = adcp_installation_depth + measurement->bottom_range;
        g_u32ValidButtomTrackCount ++;
        LOG(LOG_DEBUG, "Bottom Track Velocities. East: %.2f cm/s, North: %.2f cm/s, Vertical: %.2f cm/s.Magnitude: %.2f cm/s, Direction: %.1f deg, Water depth: %.2f cm ",
            bt_east, bt_north, bt_vertical,measurement->bottom_velocity.magnitude, measurement->bottom_velocity.direction,measurement->water_depth);

    } 
    else 
    {
        measurement->bottom_velocity.valid = false;
        LOG(LOG_DEBUG, "Bottom track data invalid");
    }
    LOG(LOG_DEBUG,"BUTTOM_TRACK_COUNT =%d/ %d",g_u32ValidButtomTrackCount,g_u32TotalButtomTrackCount  );
}




// ==================== 流量计算函数 ====================
void calculate_flow_rate(ADCPMeasurement *measurement)
{
    if (measurement == NULL || measurement->num_layers == 0 || 
        measurement->water_depth <= 0 || !measurement->average_velocity.valid) {
        LOG(LOG_DEBUG, "Cannot calculate flow rate: insufficient data");
        return;
    }
    
    // 假设的河道参数（实际应用中这些参数需要从配置或测量中获取）
    float channel_width = 100.0f;      // 河道宽度（米）,需要实际测量
    
    // 从固定引导段参数获取（这里简化处理）
    float cell_size = 1.0f;            // 单元格大小（米）
    
    // 初始化流量计算变量
    float total_flow = 0.0f;           // 总流量（立方米/秒）
    float total_area = 0.0f;           // 总横截面积（平方米）
    
    // 假设速度沿水深方向线性分布（简化模型）
    // 实际应用中可能需要使用对数分布或其他模型
    
    // 计算每个深度层的流量贡献
    for (int i = 0; i < measurement->num_layers; i++) {
        RDI_LayerVelocity *layer = &measurement->layers[i];
        
        if (layer->velocity.valid) {
            // 计算该层的平均流速（矢量大小）
            float layer_velocity = layer->velocity.magnitude / 100.0f; // cm/s to m/s
            
            // 计算该层的横截面积
            // 假设每个单元格代表一个矩形区域
            float layer_top_depth = layer->depth - cell_size / 2.0f;
            float layer_bottom_depth = layer->depth + cell_size / 2.0f;
            
            // 确保深度在有效范围内
            if (layer_top_depth < 0) layer_top_depth = 0;
            if (layer_bottom_depth > measurement->water_depth) {
                layer_bottom_depth = measurement->water_depth;
            }
            
            float layer_height = layer_bottom_depth - layer_top_depth;
            
            if (layer_height > 0) {
                // 该层的横截面积 = 宽度 × 层高
                float layer_area = channel_width * layer_height;
                
                // 该层的流量 = 流速 × 面积
                float layer_flow = layer_velocity * layer_area;
                
                total_flow += layer_flow;
                total_area += layer_area;
            }
        }
    }
    
    // 计算平均流速
    float mean_velocity = (total_area > 0) ? total_flow / total_area : 0.0f;
    
    // 记录流量计算结果
    measurement->flow_rate = total_flow;              // 立方米/秒
    measurement->mean_velocity = mean_velocity;       // 米/秒
    measurement->cross_sectional_area = total_area;   // 平方米
    measurement->flow_calculated = true;
    
    LOG(LOG_INFO, "=== Flow Rate Calculation ===");
    LOG(LOG_INFO, "Water depth: %.2f m", measurement->water_depth);
    LOG(LOG_INFO, "Channel width: %.2f m (assumed)", channel_width);
    LOG(LOG_INFO, "Cross-sectional area: %.2f m²", measurement->cross_sectional_area);
    LOG(LOG_INFO, "Mean velocity: %.3f m/s", measurement->mean_velocity);
    LOG(LOG_INFO, "Flow rate: %.3f m³/s", measurement->flow_rate);
    
    // 如果需要转换为其他单位
    measurement->flow_rate_lps = measurement->flow_rate * 1000.0f;      // 升/秒
    measurement->flow_rate_m3h = measurement->flow_rate * 3600.0f;      // 立方米/小时
    
    LOG(LOG_DEBUG, "Flow rate: %.1f L/s, %.1f m³/h", 
        measurement->flow_rate_lps, measurement->flow_rate_m3h);
}

// ==================== 辅助函数 ====================

// 计算流速大小
float calculate_magnitude(float east, float north) {
    return sqrtf(east * east + north * north);
}

// 计算流速方向 (度,正北为0°,顺时针)
float calculate_direction(float east, float north) {
    if (east == 0.0f && north == 0.0f) {
        return 0.0f;
    }
    
    float direction_rad = atan2f(east, north); // 注意参数顺序：东, 北
    float direction_deg = direction_rad * 180.0f / M_PI;
    
    // 转换为0-360度
    if (direction_deg < 0) {
        direction_deg += 360.0f;
    }
    
    return direction_deg;
}




// ==================== RDI数据解析主函数 ====================
int parse_rdi_data(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement) 
{
    // 内存屏障：确保所有之前的操作完成
    __sync_synchronize();
    
    LOG(LOG_DEBUG, "=== parse_rdi_data called ===");
    LOG(LOG_DEBUG, "Data length: %zu, measurement pointer: %p", data_len, measurement);
    
    // 严格的指针检查
    if (data == NULL || measurement == NULL) {
        LOG(LOG_ERROR, "Invalid parameters to parse_rdi_data");
        return ERROR;
    }
    
    // 检查data是否在可读内存区域
    if (data_len == 0 || data_len > RDI_MAX_PACKET_SIZE) {
        LOG(LOG_ERROR, "Invalid data length: %zu", data_len);
        return ERROR;
    }
    
    // 强制数据对齐检查
    uintptr_t data_ptr = (uintptr_t)data;
    if ((data_ptr & 0x1) != 0) {
        LOG(LOG_WARNING, "Unaligned data pointer: %p", data);
    }
    
    // 输出数据包前16字节用于调试
    LOG(LOG_DEBUG, "First 16 bytes of data:");
    LOG_ARRAY(LOG_DEBUG, data, (data_len < 16) ? data_len : 16, "%02x");
    
    // 检查最小长度
    if (data_len < sizeof(rdi_header_t)) {
        LOG(LOG_ERROR, "Data too short for header: %zu < %zu", data_len, sizeof(rdi_header_t));
        return ERROR;
    }
    
    const rdi_header_t *header = (const rdi_header_t *)data;
    
    // 检查包头
    if (header->header[0] != 0x7F || header->header[1] != 0x7F) {
        LOG(LOG_ERROR, "Invalid header: %02X %02X", header->header[0], header->header[1]);
        return ERROR;
    }
    
    uint16_t bytes_in_ensemble = le16_to_cpu((uint8_t*)&header->bytes_in_ensemble);
    uint8_t num_data_types = header->u8num_data_types;
    
    LOG(LOG_DEBUG, "Header info: EnsembleBytes=%u, NumDataTypes=%u", bytes_in_ensemble, num_data_types);
    
    // 验证数据包总长度
    if (bytes_in_ensemble == 0 || bytes_in_ensemble > RDI_MAX_PACKET_SIZE - 2) {
        LOG(LOG_ERROR, "Invalid ensemble bytes: %u", bytes_in_ensemble);
        return data_len;
    }
    
    size_t expected_packet_size = bytes_in_ensemble + 2;
    
    if (expected_packet_size != data_len) {
        LOG(LOG_WARNING, "Packet size mismatch: expected %zu, got %zu", expected_packet_size, data_len);
    }
    
    // 限制数据类型数量,防止恶意数据
    if (num_data_types > 50 || num_data_types == 0) {
        LOG(LOG_WARNING, "Suspicious number of data types: %u, limiting to 25", num_data_types);
        num_data_types = (num_data_types > 50) ? 25 : num_data_types;
    }
    
    // 修正偏移量数组起始位置
    size_t offset_index = 6;
    size_t offset_array_size = num_data_types * sizeof(uint16_t);
    
    if (offset_index + offset_array_size > data_len) {
        LOG(LOG_ERROR, "Offset array exceeds data length: %zu > %zu", offset_index + offset_array_size, data_len);
        return ERROR;
    }
    
    // 解析数据类型偏移量
    const uint16_t *offsets = (const uint16_t *)(data + offset_index);
    
    // 用于调试：打印所有偏移量
    /* LOG(LOG_DEBUG, "Data type offsets:");
    for (int i = 0; i < num_data_types; i++) 
    {
        uint16_t offset = le16_to_cpu((uint8_t*)&offsets[i]);
        LOG(LOG_DEBUG, "  Type %d: offset=%u (0x%04X)", i, offset, offset);
    } */
    
    // 关键数据块
    const rdi_fixed_leader_t *fixed_leader = NULL;
    const rdi_variable_leader_t *variable_leader = NULL;
    const rdi_bottom_track_t *bottom_track = NULL;
    const int16_t *velocity_data = NULL;
    
    uint16_t num_cells = 0;
    uint16_t num_beams = 0;
    uint16_t velocity_data_size = 0;
    
    // 关键数据块计数器
    int critical_blocks_found = 0;
    int invalid_blocks = 0;
    int skipped_blocks = 0;
    
    // 处理所有数据块
    for (int i = 0; i < num_data_types; i++) 
    {
        uint16_t offset = le16_to_cpu((uint8_t*)&offsets[i]);
        
        // 严格检查偏移量有效性
        if (offset == 0 || offset >= data_len) {
            invalid_blocks++;
            continue;
        }
        
        if (offset + sizeof(uint16_t) > data_len) {
            invalid_blocks++;
            continue;
        }
        
        uint16_t block_id = le16_to_cpu(data + offset);
        
        //LOG(LOG_DEBUG, "Processing data type %d: offset=%u, block_id=0x%04X", i, offset, block_id);
        
        // 处理关键数据块
        switch (block_id) {
            case RDI_DATA_ID_FIXED_LEAD:
                fixed_leader = extract_fixed_leader(data, data_len, offset,  (uint8_t *)&num_cells, (uint8_t*)&num_beams, &critical_blocks_found);
                break;
                
            case RDI_DATA_ID_VARIABLE_LEAD:
                variable_leader = extract_variable_leader(data, data_len, offset, &critical_blocks_found);
                break;
                
            case RDI_DATA_ID_VELOCITY_PROFILE:
                velocity_data = extract_velocity_data(data, data_len, offset, num_cells, num_beams,
                                                     &velocity_data_size, &critical_blocks_found);
                break;
                
            case RDI_DATA_ID_BOTTOM_TRACK:
                bottom_track = extract_bottom_track(data, data_len, offset, &critical_blocks_found);
                break;
                
            case RDI_DATA_ID_NMEA_GPS_DATA:
                if (offset + sizeof(uint16_t) < data_len) 
                {
                    parse_nmea_gps_data(data + offset, data_len - offset, measurement);
                }
                break;
            

            case RDI_DATA_ID_AUTO_MODE_SETUP:

            {
                LOG(LOG_DEBUG, "Processing Auto Mode Setup data block");
                
                // 检查数据块长度
                if (data_len >= offset + 2) {
                    // 验证数据块ID
                    uint16_t block_id = le16_to_cpu(data + offset);
                    if (block_id == RDI_DATA_ID_AUTO_MODE_SETUP) {
                        // 计算数据块的实际大小（至少84字节）
                        size_t block_size = data_len - offset;
                        
                        // 调用自动模式解析函数
                        parse_auto_mode_setup(data + offset, block_size, measurement);
                        
                        // 可选：打印自动模式信息
                        print_auto_mode_info(measurement);
                    } 
                    else {
                        LOG(LOG_WARNING, "Unexpected block ID for auto mode setup: 0x%04X", block_id);
                    }
                } 
                else {
                    LOG(LOG_WARNING, "Auto Mode Setup data block too short");
                }
                
                // 不将此数据块视为关键数据块,不增加critical_blocks_found计数
                skipped_blocks++;
                break;
            }

            default:
                // 忽略非关键数据块
                if (block_id != 0x0000) {
                    skipped_blocks++;
                }
                break;
        }
    }
    
    // 记录数据块统计
    if (invalid_blocks > 0) {
        LOG(LOG_WARNING, "Skipped %d invalid data blocks out of %d total", invalid_blocks, num_data_types);
    }
    
    LOG(LOG_DEBUG, "Data block summary: FixedLeader=%s, VariableLeader=%s, VelocityData=%s, BottomTrack=%s",
                    fixed_leader ? "found" : "not found",
                    variable_leader ? "found" : "not found",
                    velocity_data ? "found" : "not found",
                    bottom_track ? "found" : "not found");
    
    // 检查是否找到足够的关键数据块
    if (critical_blocks_found < 2) {
        LOG(LOG_WARNING, "Insufficient critical data blocks found: %d", critical_blocks_found);
        return ERROR;
    }
    
    // 初始化测量结果
    memset(measurement, 0, sizeof(ADCPMeasurement));
    measurement->timestamp = getCurrentTimeMs();
    measurement->num_layers = 0;
    measurement->layers = NULL;
    measurement->average_velocity.valid = false;
    measurement->bottom_track_valid = false;
    measurement->bottom_velocity.valid = false;
    measurement->water_depth = 0.0f;
    measurement->bottom_range = 0.0f;
    
    // ==================== 处理速度数据 ====================
    if (fixed_leader != NULL && variable_leader != NULL && velocity_data != NULL && num_cells > 0 && num_beams > 0) {
        
        // 验证速度数据指针和大小
        size_t velocity_data_offset = (const uint8_t*)velocity_data - data;
        
        if (velocity_data_offset + velocity_data_size <= data_len) 
        {
            // 处理速度剖面数据
            process_velocity_profile(fixed_leader, variable_leader, velocity_data,num_cells, num_beams, measurement);
        } 
        else 
        {
            LOG(LOG_ERROR, "Velocity data size exceeds packet boundary");
            measurement->num_layers = 0;
            measurement->layers = NULL;
            measurement->average_velocity.valid = false;
        }
    } 
    else 
    {
        LOG(LOG_WARNING, "Missing required data for velocity calculation");
        measurement->num_layers = 0;
        measurement->layers = NULL;
        measurement->average_velocity.valid = false;
    }
    
    // ==================== 处理底跟踪数据 ====================
    if (bottom_track != NULL && variable_leader != NULL) 
    {
        process_bottom_track(bottom_track, variable_leader, measurement);
    } 
    else 
    {
        measurement->bottom_track_valid = false;
        measurement->bottom_velocity.valid = false;
        LOG(LOG_DEBUG, "No bottom track data available");
    }
    
    // ==================== 计算流量（如果数据完整）====================
    if (measurement->average_velocity.valid && measurement->water_depth > 0 && measurement->num_layers > 0) 
    {
        // 存储走航ADCP数据
        VE_ADCPResult stResult;
        
        stResult.fAbsoluteSpeed = measurement->average_velocity.magnitude / 100;
        
        
        //stResult.fAvageDepth = measurement->water_depth / 100;
        stResult.fAvageDepth = g_fWaterDepth_m;
        stResult.u64GetDataTime = getCurrentTimeMs();
        HEX_DATETIME stDateTime;
        get_hex_time(&stDateTime);
        AddVEADCPMeasurement(&stResult, &stDateTime);
        LOG(LOG_DEBUG,"ADD VE_ADCP_DATA,AbsoluteSpeed: %.02f m/s, Depth: %.02f m ",stResult.fAbsoluteSpeed,stResult.fAvageDepth);
        //calculate_flow_rate(measurement);
    }
    
    // 记录最终解析结果
    //LOG(LOG_DEBUG, "RDI data parsing completed: %d layers, velocity_valid=%d, bottom_track_valid=%d",measurement->num_layers, measurement->average_velocity.valid, measurement->bottom_track_valid);
    
    // 如果解析成功,返回成功
    if (measurement->num_layers > 0 || measurement->average_velocity.valid) 
    {
        return SUCCESS;
    } 
    else 
    {
        return ERROR;
    }
}









int handle_large_packet(RDI_StateMachine *sm, KFIFO_ID pData, ADCPMeasurement *measurement)
{
    uint8_t tempbuff[RDI_MAX_PACKET_SIZE];
    uint32_t fifo_len = kfifo_len(pData);
    
    if (fifo_len < 4) {
        return 0; // 数据不足,等待更多数据
    }
    LOG(LOG_DEBUG, "handle_large_packet,fifo_len is %d",fifo_len);
    // 预览数据包头部
    kfifo_preview(pData, tempbuff, 4);
    
    /* // 检查头ID
    if (tempbuff[0] != 0x7F || tempbuff[1] != 0x7F) {
        LOG(LOG_WARNING, "Invalid packet header, discarding 1 byte");
        kfifo_get(pData, tempbuff, 1);
        return 1;
    } */
    
    // 获取数据包长度
    uint16_t ensemble_bytes = le16_to_cpu(tempbuff + 2);
    uint32_t total_packet_size = ensemble_bytes + 2;
    
    LOG(LOG_DEBUG, "Detected packet: ensemble_bytes=%u, total_size=%u, fifo_len=%u", 
        ensemble_bytes, total_packet_size, fifo_len);
    
    if (total_packet_size > RDI_MAX_PACKET_SIZE) {
        LOG(LOG_ERROR, "Packet too large: %u bytes, max: %d", total_packet_size, RDI_MAX_PACKET_SIZE);
            total_packet_size = RDI_MAX_PACKET_SIZE;
        return 0;
    }
    
    if (fifo_len < total_packet_size) {
        LOG(LOG_DEBUG, "Incomplete packet: need %u bytes, have %u bytes", total_packet_size, fifo_len);
        return 0; // 等待更多数据
    }
    
    // 读取完整数据包
    kfifo_get(pData, tempbuff, total_packet_size);
    
    // 解析数据包
    int result = parse_rdi_data(tempbuff, total_packet_size, measurement);
    
    if (result > 0) 
    {
        LOG(LOG_DEBUG, "Successfully parsed packet of %d bytes", result);
        return result;
    } 
    else if (result == -2) 
    {
        LOG(LOG_DEBUG, "Packet incomplete in parser");
        // 这种情况不应该发生,因为我们已经检查了长度
        return 0;
    } 
    else {
        LOG(LOG_ERROR, "Failed to parse packet: %d", result);
        return total_packet_size; // 仍然消耗数据,避免死循环
    }
}



// 计算底跟踪流速
void calculate_bottom_track_velocity(const rdi_bottom_track_t *bottom_track,
    const rdi_variable_leader_t *variable_leader,ADCPMeasurement *measurement) 
{
    if (measurement == NULL) return;

    // 检查底跟踪数据是否有效
    bool bt_valid = true;
    for (int i = 0; i < 4; i++) {
        if (bottom_track->beam_vel[i] == -32768) {
            bt_valid = false;
        break;
        }
    }

    measurement->bottom_track_valid = bt_valid;

    if (bt_valid) {
        // 假设地球坐标系 (速度1=东, 速度2=北, 速度3=上, 速度4=误差)
        float bt_east = bottom_track->beam_vel[0] / 10.0f;  // mm/s to cm/s
        float bt_north = bottom_track->beam_vel[1] / 10.0f;
        float bt_vertical = bottom_track->beam_vel[2] / 10.0f;

        measurement->bottom_velocity.east_vel = bt_east;
        measurement->bottom_velocity.north_vel = bt_north;
        measurement->bottom_velocity.vertical_vel = bt_vertical;
        measurement->bottom_velocity.magnitude = calculate_magnitude(bt_east, bt_north);
        measurement->bottom_velocity.direction = calculate_direction(bt_east, bt_north);
        measurement->bottom_velocity.valid = true;

        // 计算平均底跟踪范围
        float total_range = 0.0f;
        int valid_ranges = 0;
        for (int i = 0; i < 4; i++) {
            if (bottom_track->beam_range[i] > 0) {
                total_range += bottom_track->beam_range[i];
                valid_ranges++;
            }
        }
        if (valid_ranges > 0) {
            measurement->bottom_range = total_range / valid_ranges / 100.0f; // cm to m
        }

        LOG(LOG_DEBUG, "=== Bottom Track Velocities ===");
        LOG(LOG_DEBUG, "East: %.2f cm/s, North: %.2f cm/s, Vertical: %.2f cm/s",
        bt_east, bt_north, bt_vertical);
        LOG(LOG_DEBUG, "Magnitude: %.2f cm/s, Direction: %.1f°, Range: %.2f m",
        measurement->bottom_velocity.magnitude,
        measurement->bottom_velocity.direction,
        measurement->bottom_range);

        // 更新水深
        measurement->water_depth = measurement->bottom_range;
    } 
    else 
    {
        measurement->bottom_velocity.valid = false;
        LOG(LOG_DEBUG, "Bottom track data invalid");
    }
}


// 计算分层流速和平均流速

void rdi_calculate_layer_velocities(const rdi_fixed_leader_t *fixed_leader,const rdi_variable_leader_t *variable_leader,const int16_t *velocity_data,const uint8_t *correlation_data,const uint8_t *echo_intensity_data,const uint8_t *percent_good_data,uint16_t num_cells, uint16_t num_beams,ADCPMeasurement *measurement) 
{
    if (measurement == NULL) {
        LOG(LOG_ERROR, "Measurement is NULL in rdi_calculate_layer_velocities");
        return;
    }

    // 先释放之前的内存
    if (measurement->layers != NULL) {
        free(measurement->layers);
        measurement->layers = NULL;
    }

    // 检查所有输入参数
    if (fixed_leader == NULL || variable_leader == NULL || velocity_data == NULL) {
        LOG(LOG_ERROR, "NULL parameter in rdi_calculate_layer_velocities");
        measurement->num_layers = 0;
        return;
    }

    // 检查参数合理性
    if (num_cells == 0 || num_cells > 200 || num_beams == 0 || num_beams > 4) {
        LOG(LOG_ERROR, "Invalid parameters: cells=%u, beams=%u", num_cells, num_beams);
        measurement->num_layers = 0;
        return;
    }

    // 分配内存存储分层数据
    measurement->layers = malloc(num_cells * sizeof(RDI_LayerVelocity));
    if (measurement->layers == NULL) {
        LOG(LOG_ERROR, "Failed to allocate memory for %u layers", num_cells);
        measurement->num_layers = 0;
        return;
    }

    measurement->num_layers = num_cells;

    // 初始化所有层的数据
    for (int i = 0; i < num_cells; i++) {
        RDI_LayerVelocity *layer = &measurement->layers[i];
        memset(layer, 0, sizeof(RDI_LayerVelocity));
        layer->cell_number = i + 1;
        layer->velocity.valid = false;
    }

    // 获取设备参数
    uint16_t cell_size_cm = le16_to_cpu((uint8_t*)&fixed_leader->cell_size);
    uint16_t bin1_distance_cm = le16_to_cpu((uint8_t*)&fixed_leader->bin1_distance);

    // 计算平均流速的累加器
    float total_east = 0.0f, total_north = 0.0f, total_vertical = 0.0f;
    int valid_layers = 0;

    LOG(LOG_DEBUG, "Processing %u cells with %u beams", num_cells, num_beams);

    // 速度值合理范围检查 (cm/s)
    const float MAX_REASONABLE_VELOCITY = 500.0f;
    const float MIN_REASONABLE_VELOCITY = -500.0f;

    for (int cell = 0; cell < num_cells; cell++) {
        RDI_LayerVelocity *layer = &measurement->layers[cell];

        // 计算深度
        float cell_depth = (bin1_distance_cm + cell * cell_size_cm) / 100.0f;
        layer->depth = cell_depth;

        // 获取速度数据 - 修正索引计算
        int data_index = cell * num_beams;
        
        // 严格检查索引边界
        if (data_index < 0 || data_index + num_beams >= num_cells * num_beams) {
            LOG(LOG_ERROR, "Velocity data index out of bounds: cell=%d, index=%d, max=%d", 
                cell, data_index, num_cells * num_beams);
            layer->velocity.valid = false;
            continue;
        }

        // 检查velocity_data指针有效性
        if (velocity_data == NULL) {
            LOG(LOG_ERROR, "Velocity data pointer is NULL");
            layer->velocity.valid = false;
            continue;
        }

        int16_t beam1_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 0]);
        int16_t beam2_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 1]);
        int16_t beam3_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 2]);
        int16_t beam4_vel = le16_to_cpu_int16((uint8_t*)&velocity_data[data_index + 3]);

        // 检查无效数据 (0x8000 = -32768)
        bool valid_data = (beam1_vel != -32768 && beam2_vel != -32768 && 
                          beam3_vel != -32768 && beam4_vel != -32768);

        if (valid_data) {
            // 转换为地球坐标系的速度 (mm/s to cm/s)
            float east_vel = beam1_vel / 10.0f;
            float north_vel = beam2_vel / 10.0f;
            float vertical_vel = beam3_vel / 10.0f;

            // 检查速度值是否在合理范围内
            bool reasonable_velocity = 
                (east_vel >= MIN_REASONABLE_VELOCITY && east_vel <= MAX_REASONABLE_VELOCITY) &&
                (north_vel >= MIN_REASONABLE_VELOCITY && north_vel <= MAX_REASONABLE_VELOCITY) &&
                (vertical_vel >= MIN_REASONABLE_VELOCITY && vertical_vel <= MAX_REASONABLE_VELOCITY);

            if (reasonable_velocity) {
                layer->velocity.east_vel = east_vel;
                layer->velocity.north_vel = north_vel;
                layer->velocity.vertical_vel = vertical_vel;

                // 计算流速大小和方向
                layer->velocity.magnitude = calculate_magnitude(
                    layer->velocity.east_vel, 
                    layer->velocity.north_vel);
                layer->velocity.direction = calculate_direction(
                    layer->velocity.east_vel, 
                    layer->velocity.north_vel);
                layer->velocity.valid = true;

                // 累加用于平均计算
                total_east += layer->velocity.east_vel;
                total_north += layer->velocity.north_vel;
                total_vertical += layer->velocity.vertical_vel;
                valid_layers++;

                if (cell < 5) { // 只记录前5层调试信息,避免日志过多
                    LOG(LOG_DEBUG, "Cell %d: Depth=%.2fm, East=%.2f cm/s, North=%.2f cm/s, "
                        "Vert=%.2f cm/s, Mag=%.2f cm/s, Dir=%.1f°",
                        cell + 1, cell_depth, layer->velocity.east_vel, layer->velocity.north_vel,
                        layer->velocity.vertical_vel, layer->velocity.magnitude, 
                        layer->velocity.direction);
                }
            } else {
                LOG(LOG_WARNING, "Unreasonable velocity at cell %d: East=%.2f, North=%.2f, Vert=%.2f cm/s",
                    cell + 1, east_vel, north_vel, vertical_vel);
                layer->velocity.valid = false;
            }
        } else {
            layer->velocity.valid = false;
        }
    }

    // 计算平均流速
    if (valid_layers > 0) 
    {
        measurement->average_velocity.east_vel = total_east / valid_layers;
        measurement->average_velocity.north_vel = total_north / valid_layers;
        measurement->average_velocity.vertical_vel = total_vertical / valid_layers;
        measurement->average_velocity.magnitude = calculate_magnitude( measurement->average_velocity.east_vel,  measurement->average_velocity.north_vel);
        measurement->average_velocity.direction = calculate_direction(measurement->average_velocity.east_vel, measurement->average_velocity.north_vel);
        measurement->average_velocity.valid = true;
        // 存储走航ADCP数据
        VE_ADCPResult stResult;
        stResult.fAbsoluteSpeed = measurement->average_velocity.magnitude ;
        stResult.fAvageDepth = measurement->bottom_range;
        stResult.u64GetDataTime = getCurrentTimeMs();
        HEX_DATETIME stDateTime;
        get_hex_time(&stDateTime);
        AddVEADCPMeasurement(&stResult, &stDateTime);


        LOG(LOG_DEBUG, "Average Velocity: %.2f cm/s, Direction: %.1f°, Valid layers: %d/%d",measurement->average_velocity.magnitude,measurement->average_velocity.direction,valid_layers, num_cells);
    } 
    else 
    {
        measurement->average_velocity.valid = false;
        LOG(LOG_WARNING, "No valid velocity data in ensemble");
    }
}




void calculate_earth_coordinates(const rdi_fixed_leader_t *fixed_leader,
                                const rdi_variable_leader_t *variable_leader,
                                const int16_t *beam_velocities,
                                int num_cells,
                                float *east_vel, float *north_vel, float *vertical_vel) {
    // 简化的坐标转换 - 实际应用中需要完整的变换矩阵
    // 这里假设数据已经是地球坐标系 (EX111xxx)
    
    
    for (int i = 0; i < num_cells; i++) {
        // 假设速度数据顺序: 东, 北, 上, 误差
        int16_t vel_east = beam_velocities[i * 4];
        int16_t vel_north = beam_velocities[i * 4 + 1];
        int16_t vel_up = beam_velocities[i * 4 + 2];
        
        // 转换为cm/s (原始数据是mm/s)
        east_vel[i] = vel_east / 10.0f;
        north_vel[i] = vel_north / 10.0f;
        vertical_vel[i] = vel_up / 10.0f;
        
        // 在实际应用中,这里应该包含完整的坐标变换
        // 包括倾斜补偿和航向补偿
    }
}




// 输出测量结果
void output_measurement_results(const ADCPMeasurement *measurement)
{
    if (measurement == NULL) return;
    
    LOG(LOG_INFO, "=== ADCP Measurement Results ===");
    LOG(LOG_INFO, "Timestamp: %u, Number of layers: %d", 
        measurement->timestamp, measurement->num_layers);
    
    if (measurement->average_velocity.valid) {
        // 检查平均速度是否合理
        if (measurement->average_velocity.magnitude <= 500.0f) {
            LOG(LOG_INFO, "Average Velocity - East: %.2f cm/s, North: %.2f cm/s", 
                measurement->average_velocity.east_vel, 
                measurement->average_velocity.north_vel);
            LOG(LOG_INFO, "Average Velocity - Magnitude: %.2f cm/s, Direction: %.1f°", 
                measurement->average_velocity.magnitude, 
                measurement->average_velocity.direction);
        } else {
            LOG(LOG_WARNING, "Average velocity magnitude too large: %.2f cm/s, skipping output",
                measurement->average_velocity.magnitude);
        }
    }
    
    if (measurement->bottom_track_valid && measurement->bottom_velocity.valid) {
        LOG(LOG_INFO, "Bottom Track - Velocity: %.2f cm/s, Direction: %.1f°, Range: %.2f m", 
            measurement->bottom_velocity.magnitude,
            measurement->bottom_velocity.direction,
            measurement->bottom_range);
    }
    
    // 输出前几层有效数据作为示例
    int layers_shown = 0;
    int max_layers_to_show = 5;
    
    for (int i = 0; i < measurement->num_layers && layers_shown < max_layers_to_show; i++) {
        const RDI_LayerVelocity *layer = &measurement->layers[i];
        if (layer->velocity.valid && layer->velocity.magnitude <= 500.0f) {
            LOG(LOG_DEBUG, "Layer %d - Depth: %.2fm, Velocity: %.2f cm/s, Dir: %.1f°", 
                layer->cell_number, layer->depth, layer->velocity.magnitude, 
                layer->velocity.direction);
            layers_shown++;
        }
    }
}
/**
 * @brief 详细解析NMEA GPS数据
 * @param data NMEA数据指针
 * @param data_len 数据长度
 * @param measurement 测量结果结构体
 */
/**
 * @brief 详细解析NMEA GPS数据
 * @param data NMEA数据指针
 * @param data_len 数据长度
 * @param measurement 测量结果结构体
 */
void parse_nmea_gps_data(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement)
{
    if (data == NULL || data_len < 8 || measurement == NULL) {
        LOG(LOG_DEBUG, "Invalid parameters for NMEA GPS data parsing");
        return;
    }
    
    // 跳过数据块ID (2字节)
    const uint8_t *nmea_data = data + 2;
    size_t nmea_len = data_len - 2;
    
    if (nmea_len < 6) {
        LOG(LOG_DEBUG, "NMEA data too short: %zu bytes", nmea_len);
        return;
    }
    
    // 解析NMEA GPS数据头
    uint16_t message_id = le16_to_cpu(nmea_data);
    uint16_t message_size = le16_to_cpu(nmea_data + 2);
    
    LOG(LOG_DEBUG, "NMEA GPS data block - data ID: 0x%04X, data size: %u bytes", 
        message_id, message_size);
    
    // 检查消息大小是否合理
    if (message_size == 0 || message_size > nmea_len - 4) {
        LOG(LOG_WARNING, "NMEA message size invalid: %u bytes, available: %zu bytes", 
            message_size, nmea_len - 4);
        return;
    }
    
    // 跳过消息头和大小字段
    const uint8_t *message_content = nmea_data + 4;
    size_t content_len = message_size;
    
    // 解析Delta时间 (8字节 IEEE双浮点)
    double delta_time = 0.0;
    if (content_len >= 8) 
    {
        delta_time = parse_ieee_double(message_content);
        LOG(LOG_DEBUG, "NMEA Delta time: %f s", delta_time);
    } else {
        LOG(LOG_WARNING, "NMEA content too short for delta time: %zu bytes", content_len);
        return;
    }
    
    // 计算NMEA消息的实际长度（不包括8字节的Delta时间）
    size_t nmea_msg_len = content_len - 8;
    
    if (nmea_msg_len == 0) {
        LOG(LOG_WARNING, "NMEA message has zero length after delta time");
        return;
    }
    
    // 获取NMEA消息内容
    const uint8_t *nmea_message = message_content + 8;
    
    // 创建一个缓冲区来存储NMEA消息,并确保以NULL结尾
    char nmea_buffer[512];
    size_t copy_len = (nmea_msg_len < sizeof(nmea_buffer) - 1) ? 
                     nmea_msg_len : sizeof(nmea_buffer) - 1;
    
    // 复制NMEA消息
    memcpy(nmea_buffer, nmea_message, copy_len);
    nmea_buffer[copy_len] = '\0';
    
    LOG(LOG_DEBUG, "NMEA raw message (len=%zu): %s", copy_len, nmea_buffer);
    
    // 检查NMEA消息是否以'$'开头
    if (nmea_buffer[0] != '$') {
        LOG(LOG_DEBUG, "NMEA message does not start with '$': first char=0x%02X", nmea_buffer[0]);
        
        // 尝试在消息中查找'$'
        char *dollar_pos = strchr(nmea_buffer, '$');
        if (dollar_pos != NULL) {
            LOG(LOG_DEBUG, "Found '$' at position %ld, adjusting buffer", dollar_pos - nmea_buffer);
            
            // 移动缓冲区内容,使'$'在开头
            size_t new_len = copy_len - (dollar_pos - nmea_buffer);
            if (new_len > 0 && new_len < sizeof(nmea_buffer)) {
                memmove(nmea_buffer, dollar_pos, new_len);
                nmea_buffer[new_len] = '\0';
                copy_len = new_len;
                LOG(LOG_DEBUG, "Adjusted NMEA message: %s", nmea_buffer);
            }
        }
    }
    
    // 验证校验和
    bool checksum_valid = verify_nmea_checksum(nmea_buffer);
    if (!checksum_valid) 
    {
        LOG(LOG_WARNING, "NMEA check sum error for message: %s", nmea_buffer);
        
        // 尝试手动修复可能的校验和问题
        char *asterisk_pos = strchr(nmea_buffer, '*');
        if (asterisk_pos == NULL) {
            LOG(LOG_DEBUG, "No '*' found in NMEA message, trying to find end of sentence");
            
            // 查找NMEA消息的结束（通常以换行符或回车符结束）
            char *end_pos = strpbrk(nmea_buffer, "\r\n");
            if (end_pos != NULL) {
                *end_pos = '\0'; // 截断到换行符
                LOG(LOG_DEBUG, "Truncated to before CR/LF: %s", nmea_buffer);
                
                // 重新检查是否有'*'
                asterisk_pos = strchr(nmea_buffer, '*');
                if (asterisk_pos != NULL) {
                    checksum_valid = verify_nmea_checksum(nmea_buffer);
                    if (checksum_valid) {
                        LOG(LOG_DEBUG, "Checksum valid after truncation");
                    }
                }
            }
        }
        
        if (!checksum_valid) {
            // 即使校验和无效,也尝试解析,但标记为无效
            LOG(LOG_WARNING, "Proceeding with invalid checksum for analysis");
        }
    }
    
    // 初始化GPS信息结构体
    GPS_Info gps_info;
    memset(&gps_info, 0, sizeof(GPS_Info));
    gps_info.message_id = message_id;
    gps_info.delta_time = delta_time;
    gps_info.checksum_valid = checksum_valid;
    
    // 根据消息类型解析
    RDI_NMEA_type sentence_type = message_id;
    switch (sentence_type) 
    {
        case RDI_NMEA_TYPE_GGA_IN:
        case RDI_NMEA_TYPE_GGA_OUT:
            LOG(LOG_DEBUG, "=== GPS message (GGA) ===");
            parse_nmea_gga(nmea_buffer, &gps_info);
            break;
            
        case RDI_NMEA_TYPE_VTG_IN:
        case RDI_NMEA_TYPE_VTG_OUT:
            LOG(LOG_DEBUG, "=== VTG MESSAGE (VTG) ===");
            parse_nmea_vtg(nmea_buffer, &gps_info);
            break;
            
        case RDI_NMEA_TYPE_HDT_OUT:
            LOG(LOG_DEBUG, "=== HDT MESSAGE (HDT) ===");
            parse_nmea_hdt(nmea_buffer, &gps_info);
            break;
            
        case RDI_NMEA_TYPE_DBT_OUT:
            LOG(LOG_DEBUG, "=== DBT MESSAGE (DBT) ===");
            parse_nmea_dbt(nmea_buffer, &gps_info);
            break;
            
        default:
            LOG(LOG_INFO, "=== UNKNOWN NMEA MESSAGE TYPE (0x%04X) ===", message_id);
            LOG(LOG_INFO, "Message: %s", nmea_buffer);
            break;
    }
    
    // 输出GPS解析结果
    output_gps_info(&gps_info, message_id);
    
    // 将GPS信息保存到测量结果中
    if (measurement->gps_info == NULL) {
        measurement->gps_info = malloc(sizeof(GPS_Info));
        if (measurement->gps_info != NULL) {
            memcpy(measurement->gps_info, &gps_info, sizeof(GPS_Info));
        }
    }
}

// 添加IEEE双精度浮点数解析函数
double parse_ieee_double(const uint8_t *data)
{
    if (data == NULL) {
        return 0.0;
    }
    
    // 假设是小端字节序
    union {
        double d;
        uint8_t b[8];
    } converter;
    
    for (int i = 0; i < 8; i++) {
        converter.b[i] = data[i];
    }
    
    return converter.d;
}


/**
 * @brief RDI ADCP模65536校验和计算
 * @param data 数据指针
 * @param len 数据长度（不包括最后的4字节CRC字段）
 * @return 计算得到的16位校验和
 */
uint16_t rdi_adcp_checksum(const uint8_t *data, size_t len)
{
    uint32_t sum = 0;
    
    // 将所有16位字相加（小端字节序）
    for (size_t i = 0; i < len; i += 2) {
        uint16_t word;
        if (i + 1 < len) {
            word = data[i] | (data[i + 1] << 8);  // 小端字节序
        } else {
            word = data[i];  // 如果数据长度为奇数,最后一个字节单独处理
        }
        sum += word;
    }
    
    // 模65536（取低16位）
    return (uint16_t)(sum & 0xFFFF);
}

/**
 * @brief 验证RDI ADCP数据包的校验和
 * @param data 完整的数据包（包括最后的4字节CRC字段）
 * @param data_len 数据包总长度
 * @return 校验成功返回true,失败返回false
 */
bool verify_rdi_adcp_checksum(const uint8_t *data, size_t data_len)
{
    if (data == NULL || data_len < 6) {
        LOG(LOG_ERROR, "Invalid data for checksum verification");
        return false;
    }
    
    // 数据包结构：数据部分 + 2字节保留 + 2字节CRC
    // 计算数据部分的校验和（不包括最后4字节）
    size_t data_part_len = data_len - 4;
    uint16_t calculated_checksum = rdi_adcp_checksum(data, data_part_len);
    
    // 从数据包末尾读取存储的CRC（小端字节序）
    uint16_t stored_checksum = data[data_len - 2] | (data[data_len - 1] << 8);
    
    LOG(LOG_DEBUG, "Checksum verification: calculated=0x%04X, stored=0x%04X", calculated_checksum, stored_checksum);
    
    return (calculated_checksum == stored_checksum);
}

// ========== 其他函数（保持不变）==========

// 由于篇幅限制,以下函数保持原有实现,只列出函数名：
// dump_rdi_packet_debug, parse_rdi_data, handle_large_packet, 
// calculate_bottom_track_velocity, rdi_calculate_layer_velocities,
// calculate_earth_coordinates, calculate_magnitude, calculate_direction,
// output_measurement_results, output_layer_velocities, parse_nmea_gps_data,
// parse_ieee_double, rdi_adcp_checksum, verify_rdi_adcp_checksum

















// 添加分层流速输出函数
void output_layer_velocities(const ADCPMeasurement *measurement)
{
    if (measurement == NULL || measurement->num_layers == 0) {
        LOG(LOG_INFO, "No layer velocity data available");
        return;
    }
    
    LOG(LOG_INFO, "=== RDI Layer Velocities (Total: %d layers) ===", measurement->num_layers);
    
    int valid_layers = 0;
    int displayed_layers = 0;
    const int MAX_LAYERS_TO_DISPLAY = 20;
    
    for (int i = 0; i < measurement->num_layers; i++) {
        const RDI_LayerVelocity *layer = &measurement->layers[i];
        
        if (layer->velocity.valid) {
            valid_layers++;
            
            // 显示前几层和最后几层的数据
            if (i < 10 || i >= measurement->num_layers - 10 || displayed_layers < MAX_LAYERS_TO_DISPLAY) {
                LOG(LOG_INFO, "Layer %03d: Depth=%6.2fm, East=%6.2f cm/s, North=%6.2f cm/s, "
                    "Vert=%6.2f cm/s, Mag=%6.2f cm/s, Dir=%6.1f°",
                    layer->cell_number, 
                    layer->depth,
                    layer->velocity.east_vel,
                    layer->velocity.north_vel,
                    layer->velocity.vertical_vel,
                    layer->velocity.magnitude,
                    layer->velocity.direction);
                displayed_layers++;
            }
        }
    }
    
    LOG(LOG_INFO, "=== Layer Summary ===");
    float persent =  measurement->num_layers   > 0 ? (100.0 * valid_layers / measurement->num_layers) : 0.0;
    LOG(LOG_INFO, "Total layers: %d, Valid: %d (%.1f%%), Invalid: %d", measurement->num_layers, valid_layers,persent,measurement->num_layers - valid_layers);
    
    if (measurement->average_velocity.valid) {
        LOG(LOG_INFO, "Average Velocity: Mag=%6.2f cm/s, Dir=%6.1f°, East=%6.2f, North=%6.2f",
            measurement->average_velocity.magnitude,
            measurement->average_velocity.direction,
            measurement->average_velocity.east_vel,
            measurement->average_velocity.north_vel);
    }
    
    if (measurement->bottom_track_valid) {
        LOG(LOG_INFO, "Bottom Track: Range=%.2fm, Water Depth=%.2fm", 
            measurement->bottom_range, measurement->water_depth);
    }
}

// 程序初始化

void rdi_module_init(void)
{
    rdi_state_machine_init();
    LOG(LOG_DEBUG, "RDI module initialized");
}


// ========== NMEA GPS数据详细解析函数 ==========

/**
 * @brief 解析GGA消息（GPS定位信息）
 * @param gga_data GGA消息字符串
 * @param gps_info GPS信息结构体
 */
void parse_nmea_gga(const char* gga_data, GPS_Info* gps_info)
{
    if (gga_data == NULL || gps_info == NULL) {
        return;
    }
    

    // 确保数据以'$'开头
    const char* data_start = gga_data;
    if (gga_data[0] != '$') 
    {
        data_start = strchr(gga_data, '$');
        if (data_start == NULL) 
        {
            LOG(LOG_WARNING, "No '$' found in GGA data");
            return;
        }
    }
    // 示例GGA消息: $GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47
    char nmea_sentence[256];
    char* tokens[20];
    int token_count = 0;
    // 复制数据到缓冲区
    strncpy(nmea_sentence, gga_data, sizeof(nmea_sentence) - 1);
    nmea_sentence[sizeof(nmea_sentence) - 1] = '\0';
    
    // 分割字符串
    char* token = strtok(nmea_sentence, ",");
    while (token != NULL && token_count < 20) {
        tokens[token_count++] = token;
        token = strtok(NULL, ",");
    }
    
    // 至少需要15个字段
    if (token_count >= 15) {
        // 1. UTC时间 (hhmmss.ss)
        if (strlen(tokens[1]) >= 6) {
            char hour_str[3] = {0};
            char min_str[3] = {0};
            char sec_str[7] = {0};
            
            strncpy(hour_str, tokens[1], 2);
            strncpy(min_str, tokens[1] + 2, 2);
            strncpy(sec_str, tokens[1] + 4, sizeof(sec_str) - 1);
            
            gps_info->utc_hour = atoi(hour_str);
            gps_info->utc_minute = atoi(min_str);
            gps_info->utc_second = atof(sec_str);
        }
        
        // 2. 纬度
        if (strlen(tokens[2]) >= 4) {
            double latitude_degrees = atof(tokens[2]) / 100.0;
            int degrees = (int)latitude_degrees;
            double minutes = (latitude_degrees - degrees) * 100.0;
            gps_info->latitude = degrees + minutes / 60.0;
            
            // 3. 纬度方向
            if (tokens[3][0] == 'S') {
                gps_info->latitude = -gps_info->latitude;
            }
        }
        
        // 4. 经度
        if (strlen(tokens[4]) >= 5) {
            double longitude_degrees = atof(tokens[4]) / 100.0;
            int degrees = (int)longitude_degrees;
            double minutes = (longitude_degrees - degrees) * 100.0;
            gps_info->longitude = degrees + minutes / 60.0;
            
            // 5. 经度方向
            if (tokens[5][0] == 'W') {
                gps_info->longitude = -gps_info->longitude;
            }
        }
        
        // 6. 定位质量
        gps_info->fix_quality = atoi(tokens[6]);
        
        // 7. 卫星数量
        gps_info->satellites_used = atoi(tokens[7]);
        
        // 8. 水平精度因子
        gps_info->hdop = atof(tokens[8]);
        
        // 9. 海拔高度
        gps_info->altitude = atof(tokens[9]);
        
        // 10. 海拔高度单位
        gps_info->altitude_units = tokens[10][0];
        
        // 11. 大地水准面高度
        gps_info->geoid_height = atof(tokens[11]);
        
        // 设置有效标志
        gps_info->valid = (gps_info->fix_quality > 0);
        
        LOG(LOG_DEBUG, "GGA解析完成: 纬度=%.6f, 经度=%.6f, 质量=%d, 卫星=%d",
            gps_info->latitude, gps_info->longitude,
            gps_info->fix_quality, gps_info->satellites_used);
    }
}

/**
 * @brief 解析VTG消息（地面速度航向）
 * @param vtg_data VTG消息字符串
 * @param gps_info GPS信息结构体
 */
void parse_nmea_vtg(const char* vtg_data, GPS_Info* gps_info)
{
    if (vtg_data == NULL || gps_info == NULL) {
        return;
    }
    
    // 示例VTG消息: $GPVTG,054.7,T,034.4,M,005.5,N,010.2,K*48
    char nmea_sentence[256];
    char* tokens[10];
    int token_count = 0;
    
    strncpy(nmea_sentence, vtg_data, sizeof(nmea_sentence) - 1);
    nmea_sentence[sizeof(nmea_sentence) - 1] = '\0';
    
    char* token = strtok(nmea_sentence, ",");
    while (token != NULL && token_count < 10) {
        tokens[token_count++] = token;
        token = strtok(NULL, ",");
    }
    
    if (token_count >= 9) {
        // 1. 真航向
        if (strlen(tokens[1]) > 0) {
            gps_info->true_track = atof(tokens[1]);
        }
        
        // 3. 磁航向
        if (token_count >= 3 && strlen(tokens[3]) > 0) {
            gps_info->magnetic_track = atof(tokens[3]);
        }
        
        // 5. 地面速度（节）
        if (token_count >= 5 && strlen(tokens[5]) > 0) {
            gps_info->speed_knots = atof(tokens[5]);
        }
        
        // 7. 地面速度（公里/小时）
        if (token_count >= 7 && strlen(tokens[7]) > 0) {
            gps_info->speed_kph = atof(tokens[7]);
        }
    }
}


/**
 * @brief 解析DBT消息（水深）
 * @param dbt_data DBT消息字符串
 * @param gps_info GPS信息结构体
 */
void parse_nmea_dbt(const char* dbt_data, GPS_Info* gps_info)
{
    if (dbt_data == NULL || gps_info == NULL) {
        return;
    }
    
    // 示例: $SDDBT,0014.6,f,004.4,M,002.4,F*2C
    char nmea_sentence[256];
    char* tokens[7];
    int token_count = 0;
    
    strncpy(nmea_sentence, dbt_data, sizeof(nmea_sentence) - 1);
    nmea_sentence[sizeof(nmea_sentence) - 1] = '\0';
    
    char* token = strtok(nmea_sentence, ",");
    while (token != NULL && token_count < 7) {
        tokens[token_count++] = token;
        token = strtok(NULL, ",");
    }
    
    if (token_count >= 5) {
        // 第2个字段是米制水深
        if (strlen(tokens[3]) > 0) {
            gps_info->water_depth = atof(tokens[3]);
            gps_info->depth_available = true;
            LOG(LOG_DEBUG, "DBT水深: %.1f米", gps_info->water_depth);
        }
    }
}

/**
 * @brief 解析HDT消息（船头方向）
 * @param hdt_data HDT消息字符串
 * @param gps_info GPS信息结构体
 */
void parse_nmea_hdt(const char* hdt_data, GPS_Info* gps_info)
{
    if (hdt_data == NULL || gps_info == NULL) {
        return;
    }
    
    // 示例: $GPHDT,123.456,T*00
    char nmea_sentence[256];
    char* tokens[3];
    int token_count = 0;
    
    strncpy(nmea_sentence, hdt_data, sizeof(nmea_sentence) - 1);
    nmea_sentence[sizeof(nmea_sentence) - 1] = '\0';
    
    char* token = strtok(nmea_sentence, ",");
    while (token != NULL && token_count < 3) {
        tokens[token_count++] = token;
        token = strtok(NULL, ",");
    }
    
    if (token_count >= 2) {
        // 船头方向
        if (strlen(tokens[1]) > 0) {
            gps_info->heading = atof(tokens[1]);
            gps_info->heading_available = true;
            LOG(LOG_DEBUG, "HDT船头方向: %.1f度", gps_info->heading);
        }
    }
}


/**
 * @brief 改进的NMEA校验和验证函数
 * @param nmea_data 完整的NMEA数据（包括$和校验和）
 * @return 校验成功返回true,失败返回false
 */
bool verify_nmea_checksum(const char* nmea_data)
{
    if (nmea_data == NULL) 
    {
        LOG(LOG_DEBUG, "NMEA data is NULL");
        return false;
    }
    
    // 查找'$'起始符
    const char* dollar_pos = strchr(nmea_data, '$');
    if (dollar_pos == NULL) 
    {
        // 如果没有'$',检查第一个字符是否是'$'
        if (nmea_data[0] != '$') {
            LOG(LOG_DEBUG, "NMEA data does not start with '$': %s", nmea_data);
            return false;
        }
        dollar_pos = nmea_data;
    }
    
    // 查找校验和分隔符
    const char* asterisk_pos = strchr(dollar_pos, '*');
    if (asterisk_pos == NULL) 
    {
        // 尝试查找字符串结束位置
        const char* end_pos = strpbrk(dollar_pos, "\r\n");
        if (end_pos != NULL) {
            // 可能在字符串结束前没有'*'
            LOG(LOG_DEBUG, "No '*' found before CR/LF in: %.*s", 
                (int)(end_pos - dollar_pos), dollar_pos);
        } else {
            LOG(LOG_DEBUG, "No '*' found in NMEA string: %s", dollar_pos);
        }
        return false;
    }
    
    // 计算语句部分的校验和（不包括$和*）
    size_t sentence_len = asterisk_pos - (dollar_pos + 1);
    if (sentence_len == 0) 
    {
        LOG(LOG_DEBUG, "Empty NMEA sentence between $ and *");
        return false;
    }
    
    uint8_t calculated_checksum = 0;
    for (size_t i = 1; i <= sentence_len; i++) 
    {
        calculated_checksum ^= dollar_pos[i];
    }
    
    // 获取数据中的校验和
    uint8_t stored_checksum = 0;
    if (strlen(asterisk_pos + 1) >= 2) 
    {
        char hex_str[3] = {0};
        hex_str[0] = asterisk_pos[1];
        hex_str[1] = asterisk_pos[2];
        stored_checksum = (uint8_t)strtol(hex_str, NULL, 16);
    } else {
        LOG(LOG_DEBUG, "No checksum after '*' in: %s", nmea_data);
        return false;
    }
    
    LOG(LOG_DEBUG, "NMEA checksum - Calculated: 0x%02X, Stored: 0x%02X", 
        calculated_checksum, stored_checksum);
    
    return (calculated_checksum == stored_checksum);
}


/**
 * @brief 提取NMEA语句类型
 * @param nmea_data NMEA数据
 * @return NMEA语句类型
 */
// NMEA_Sentence_Type get_nmea_sentence_type(const char* nmea_data)
// {
//     if (nmea_data == NULL || strlen(nmea_data) < 6) 
//     {
//         LOG(LOG_ERROR, "no vailid NMEA data,return  NMEA_TYPE_UNKNOWN");
//         return NMEA_TYPE_UNKNOWN;
//     }
    
//     // 跳过开头的$符号
//     const char* type_start = nmea_data + 1;
    
//     // 检查常见NMEA语句类型
//     if (strncmp(type_start, "GPGGA", 5) == 0 ||
//         strncmp(type_start, "GLGGA", 5) == 0 ||
//         strncmp(type_start, "GAGGA", 5) == 0 ||
//         strncmp(type_start, "GNGGA", 5) == 0) {
//         return NMEA_TYPE_GGA;
//     }
//     else if (strncmp(type_start, "GPGLL", 5) == 0 ||
//              strncmp(type_start, "GLGLL", 5) == 0) {
//         return NMEA_TYPE_GLL;
//     }
//     else if (strncmp(type_start, "GPVTG", 5) == 0) {
//         return NMEA_TYPE_VTG;
//     }
//     else if (strncmp(type_start, "GPHDT", 5) == 0 ||
//              strncmp(type_start, "HEHDT", 5) == 0) {
//         return NMEA_TYPE_HDT;
//     }
//     else if (strncmp(type_start, "SDDBT", 5) == 0 ||
//              strncmp(type_start, "YDDBT", 5) == 0) {
//         return NMEA_TYPE_DBT;
//     }
//     else if (strncmp(type_start, "GPRMC", 5) == 0) {
//         return NMEA_TYPE_RMC;
//     }
//     else if (strncmp(type_start, "GPGSA", 5) == 0) {
//         return NMEA_TYPE_GSA;
//     }
//     else if (strncmp(type_start, "GPGSV", 5) == 0) {
//         return NMEA_TYPE_GSV;
//     }
    
//     return NMEA_TYPE_UNKNOWN;
// }

/**
 * @brief 输出GPS信息
 * @param gps_info GPS信息结构体
 * @param message_id 消息ID
 */
void output_gps_info(const GPS_Info* gps_info, uint16_t message_id)
{
    if (gps_info == NULL) {
        return;
    }
    
    LOG(LOG_INFO, "--- NMEA GPS解析结果 ---");
    LOG(LOG_INFO, "消息ID: 0x%04X, Delta时间: %.3f秒", message_id, gps_info->delta_time);
    
    if (gps_info->valid) {
        LOG(LOG_INFO, "定位状态: 有效");
        
        // 输出坐标信息
        if (gps_info->latitude != 0.0 || gps_info->longitude != 0.0) {
            LOG(LOG_INFO, "地理位置:");
            LOG(LOG_INFO, "  纬度: %.6f° (%.6f)", gps_info->latitude, gps_info->latitude);
            LOG(LOG_INFO, "  经度: %.6f° (%.6f)", gps_info->longitude, gps_info->longitude);
            
            // 转换为度分秒格式
            double lat_abs = fabs(gps_info->latitude);
            double lon_abs = fabs(gps_info->longitude);
            
            int lat_deg = (int)lat_abs;
            double lat_min = (lat_abs - lat_deg) * 60.0;
            
            int lon_deg = (int)lon_abs;
            double lon_min = (lon_abs - lon_deg) * 60.0;
            
            LOG(LOG_INFO, "  纬度(DMS): %d°%.4f'%s", 
                lat_deg, lat_min, 
                gps_info->latitude >= 0 ? "N" : "S");
            LOG(LOG_INFO, "  经度(DMS): %d°%.4f'%s", 
                lon_deg, lon_min, 
                gps_info->longitude >= 0 ? "E" : "W");
        }
        
        // 输出时间信息
        if (gps_info->utc_hour >= 0) {
            LOG(LOG_INFO, "UTC时间: %02d:%02d:%.3f", 
                gps_info->utc_hour, gps_info->utc_minute, gps_info->utc_second);
        }
        
        // 输出定位质量
        const char* fix_quality_str = "未知";
        switch (gps_info->fix_quality) {
            case 0: fix_quality_str = "无效"; break;
            case 1: fix_quality_str = "GPS定位"; break;
            case 2: fix_quality_str = "差分GPS"; break;
            case 3: fix_quality_str = "PPS"; break;
            case 4: fix_quality_str = "RTK固定"; break;
            case 5: fix_quality_str = "RTK浮点"; break;
            case 6: fix_quality_str = "估计"; break;
        }
        
        LOG(LOG_INFO, "定位质量: %d (%s)", gps_info->fix_quality, fix_quality_str);
        
        // 输出卫星信息
        if (gps_info->satellites_used > 0) {
            LOG(LOG_INFO, "使用卫星: %d 颗", gps_info->satellites_used);
        }
        
        // 输出精度因子
        if (gps_info->hdop > 0.0) {
            LOG(LOG_INFO, "水平精度因子(HDOP): %.1f", gps_info->hdop);
            if (gps_info->hdop < 1.0) {
                LOG(LOG_INFO, "  精度: 优秀");
            } else if (gps_info->hdop < 2.0) {
                LOG(LOG_INFO, "  精度: 良好");
            } else if (gps_info->hdop < 5.0) {
                LOG(LOG_INFO, "  精度: 一般");
            } else {
                LOG(LOG_INFO, "  精度: 较差");
            }
        }
        
        // 输出海拔高度
        if (gps_info->altitude != 0.0) {
            LOG(LOG_INFO, "海拔高度: %.1f %c", gps_info->altitude, gps_info->altitude_units);
        }
        
        // 输出大地水准面高度
        if (gps_info->geoid_height != 0.0) {
            LOG(LOG_INFO, "大地水准面高度: %.1f 米", gps_info->geoid_height);
        }
        
        // 输出航向信息
        if (gps_info->true_track > 0.0) {
            LOG(LOG_INFO, "真航向: %.1f°", gps_info->true_track);
        }
        
        if (gps_info->magnetic_track > 0.0) {
            LOG(LOG_INFO, "磁航向: %.1f°", gps_info->magnetic_track);
        }
        
        if (gps_info->heading_available) {
            LOG(LOG_INFO, "船头方向: %.1f°", gps_info->heading);
        }
        
        // 输出速度信息
        if (gps_info->speed_knots > 0.0) {
            LOG(LOG_INFO, "地面速度: %.1f 节 (%.1f km/h)", 
                gps_info->speed_knots, gps_info->speed_kph);
            
            // 转换为米/秒
            double speed_mps = gps_info->speed_knots * 0.514444;
            LOG(LOG_INFO, "            %.1f 米/秒", speed_mps);
        }
        
        // 输出水深信息
        if (gps_info->depth_available) {
            LOG(LOG_INFO, "水深: %.1f 米", gps_info->water_depth);
        }
        
    } else {
        LOG(LOG_INFO, "定位状态: 无效或无定位");
    }
    
    LOG(LOG_INFO, "校验和: %s", gps_info->checksum_valid ? "有效" : "无效");
    LOG(LOG_INFO, "--------------------------------");
}




/**
 * @brief 解析自动模式设置数据块
 * @param data 数据指针（指向数据块起始位置）
 * @param data_len 数据块长度
 * @param measurement 测量结果结构体
 * 
 * 数据格式说明：
 * - 字节1-2: ID代码 0x4401（小端存储）
 * - 字节3: 光束数
 * - 字节4: 模式
 * - 字节5-6: 深度1
 * - 字节7: 数据Ping计数
 * - 字节8: Ping类型
 * - 字节9-10: 细胞计数
 * - 字节11-12: 像元大小
 * - 字节13-14: 1号仓中
 * - 字节15: 代码代表
 * - 字节16-17: 传输长度
 * - 字节18-19: 滞后长度
 * - 字节20: 传输带宽
 * - 字节21: 接收器带宽
 * - 字节22-23: 最小Ping间隔
 * - 字节24: 模式
 * - 字节25-26: 深度2
 * - 字节27: 数据Ping计数
 * - 字节28: Ping类型
 * - ... (其他参数重复)
 * - 字节65-66: 深度4
 * - 字节84: 预定的
 */
void parse_auto_mode_setup(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement)
{
    if (data == NULL || data_len < 84 || measurement == NULL) 
    {
        LOG(LOG_WARNING, "Invalid parameters for auto mode setup parsing");
        return;
    }
    
    LOG(LOG_DEBUG, "=== Auto Mode Setup Data Parsing ===");
    LOG(LOG_DEBUG, "Data block size: %zu bytes", data_len);
    
    // 检查ID代码 (0x4401)
    uint16_t block_id = le16_to_cpu(data);
    if (block_id != RDI_DATA_ID_AUTO_MODE_SETUP) 
    {
        LOG(LOG_ERROR, "Invalid auto mode setup block ID: 0x%04X (expected: 0x%04X)", block_id, RDI_DATA_ID_AUTO_MODE_SETUP);
        return;
    }
    
    // 光束数（字节3）
    uint8_t beam_count = data[2];
    
    // 模式（字节4）
    uint8_t mode = data[3];
    
    LOG(LOG_DEBUG, "Auto Mode Basic Info: Beam Count=%u, Mode=%u", beam_count, mode);
    
    // 定义深度在数据块中的偏移量（从数据块起始位置计算）
    typedef struct 
    {
        const char* name;
        int offset;  // 相对于数据块起始位置的偏移量
    } DepthOffset;
    
    DepthOffset depth_offsets[4] = {
        {"Depth1", 4},   // 字节5-6
        {"Depth2", 24},  // 字节25-26
        {"Depth3", 44},  // 字节45-46
        {"Depth4", 64}   // 字节65-66
    };
    
    // 解析所有深度
    uint16_t depths_cm[4] = {0};
    int valid_depths_count = 0;
    uint32_t total_valid_depth_cm = 0;
    
    for (int i = 0; i < 4; i++) 
    {
        // 检查偏移量是否在数据范围内
        if (depth_offsets[i].offset + 2 <= data_len) 
        {
            depths_cm[i] = le16_to_cpu(data + depth_offsets[i].offset);
            
            // 检查深度是否有效（深度>0且不为0x8000表示无效）
            if (depths_cm[i] > 0 && depths_cm[i] != 0x8000) 
            {
                valid_depths_count++;
                total_valid_depth_cm += depths_cm[i];
                
                LOG(LOG_DEBUG, "%s: %u cm (VALID)", depth_offsets[i].name, depths_cm[i]);
            } 
            else 
            {
                LOG(LOG_DEBUG, "%s: %u cm (INVALID),no use", depth_offsets[i].name, depths_cm[i]);
            }
        } 
        else 
        {
            LOG(LOG_WARNING, "%s offset out of range", depth_offsets[i].name);
        }
    }
    
    // 计算平均深度（如果有有效深度）
    uint16_t average_depth_cm = 0;
    float average_depth_m = 0.0f;
    
    if (valid_depths_count > 0) 
    {
        average_depth_cm = total_valid_depth_cm / valid_depths_count;
        average_depth_m = average_depth_cm / 100.0f;  // 转换为米
        
        LOG(LOG_DEBUG, "Average Auto Mode Depth: %u cm (%.2f m)",  average_depth_cm, average_depth_m);
        LOG(LOG_DEBUG, "Valid depths: %d out of 4", valid_depths_count);
    } 
    else 
    {
        LOG(LOG_WARNING, "No valid depths found in Auto Mode Setup");
    }
    
    // 保存解析结果到测量结构体
    measurement->auto_mode_available = true;
    measurement->auto_mode_beams = beam_count;
    measurement->auto_mode_type = mode;
    measurement->auto_mode_valid_depths = valid_depths_count;
    measurement->auto_mode_depth_cm = average_depth_cm;
    measurement->auto_mode_depth_m = average_depth_m;
    g_fWaterDepth_m = average_depth_m;
    // 保存所有深度值
    for (int i = 0; i < 4; i++) {
        measurement->auto_mode_depths_cm[i] = depths_cm[i];
    }
    
    // 如果还没有水深数据,可以使用自动模式的深度作为参考
    if (measurement->water_depth <= 0 && average_depth_m > 0) {
        measurement->water_depth = average_depth_m;
        LOG(LOG_DEBUG, "Using auto mode depth as water depth reference: %.2f m", average_depth_m);
    }
    
    // 输出其他有用的参数（可选）
    if (data_len >= 84) {
        // 1号仓中（字节13-14）
        uint16_t bin1_distance = le16_to_cpu(data + 12);
        
        // 像元大小（字节11-12）
        uint16_t cell_size = le16_to_cpu(data + 10);
        
        // 细胞计数（字节9-10）
        uint16_t cell_count = le16_to_cpu(data + 8);
        
        LOG(LOG_DEBUG, "Auto Mode Additional Info:");
        LOG(LOG_DEBUG, "  Cell Count: %u", cell_count);
        LOG(LOG_DEBUG, "  Cell Size: %u cm", cell_size);
        LOG(LOG_DEBUG, "  Bin1 Distance: %u cm", bin1_distance);
    }
    
    LOG(LOG_DEBUG, "=== Auto Mode Setup Parsing Complete ===");
}

/**
 * @brief 打印自动模式设置信息
 * @param measurement 测量结果结构体
 */
void print_auto_mode_info(const ADCPMeasurement *measurement)
{
    if (measurement == NULL || !measurement->auto_mode_available) {
        LOG(LOG_DEBUG, "No auto mode setup data available");
        return;
    }
    
    LOG(LOG_INFO, "=== Auto Mode Setup Information ===");
    LOG(LOG_INFO, "Beam Count: %u", measurement->auto_mode_beams);
    LOG(LOG_INFO, "Mode Type: %u", measurement->auto_mode_type);
    LOG(LOG_INFO, "Valid Depths: %u out of 4", measurement->auto_mode_valid_depths);
    
    // 显示所有深度值
    LOG(LOG_INFO, "Depth Values (cm):");
    for (int i = 0; i < 4; i++) {
        const char* status = (measurement->auto_mode_depths_cm[i] > 0 && 
                            measurement->auto_mode_depths_cm[i] != 0x8000) ? 
                            "VALID" : "INVALID";
        LOG(LOG_INFO, "  Depth %d: %u cm [%s]", 
            i+1, measurement->auto_mode_depths_cm[i], status);
    }
    
    // 显示平均深度
    if (measurement->auto_mode_valid_depths > 0) {
        LOG(LOG_INFO, "Average Depth: %u cm (%.2f m)", 
            measurement->auto_mode_depth_cm, measurement->auto_mode_depth_m);
        
        // 显示深度统计
        float max_depth = 0;
        float min_depth = 0xFFFF;
        
        for (int i = 0; i < 4; i++) {
            if (measurement->auto_mode_depths_cm[i] > 0 && 
                measurement->auto_mode_depths_cm[i] != 0x8000) {
                
                if (measurement->auto_mode_depths_cm[i] > max_depth) {
                    max_depth = measurement->auto_mode_depths_cm[i];
                }
                if (measurement->auto_mode_depths_cm[i] < min_depth) {
                    min_depth = measurement->auto_mode_depths_cm[i];
                }
            }
        }
        
        if (max_depth > 0) {
            float range = (max_depth - min_depth) / 100.0f; // 转换为米
            LOG(LOG_INFO, "Depth Range: %.2f m (Min: %.2f m, Max: %.2f m)", 
                range, min_depth/100.0f, max_depth/100.0f);
        }
    }
    
    LOG(LOG_INFO, "================================");
}



/**
 * @brief 发送ADCP原始数据包（原始数据模式）
 * @param packet_data 原始数据缓冲区指针
 * @param packet_size 原始数据长度
 * @return 成功返回发送的字节数,失败返回 ERROR
 */
int send_adcp_raw_data(uint8_t *packet_data, int packet_size)
{
    // 构造上行命令包：SeriverCommandHead + 原始数据
    uint32_t cmd_data_len = sizeof(SeriverCommandHead) + packet_size ;
    uint8_t *send_buf = (uint8_t *)malloc(cmd_data_len);
    if (send_buf == NULL) {
        LOG(LOG_ERROR, "send_adcp_raw_data: malloc failed for %u bytes", cmd_data_len);
        return ERROR;
    }

    SeriverCommandHead cmd_head;
    memset(&cmd_head, 0, sizeof(SeriverCommandHead));
    cmd_head.u32Command = REPORT_ADCP_RAW_DATA;          // 新命令码
    cmd_head.u32CommandSeri = g_u32CommansSeri++;        // 自增序列
    cmd_head.u32CommandLen = cmd_data_len + 4;               // 总长度（不含内部通信头尾）
    memcpy(cmd_head.au8StationID, g_aStationID, sizeof(g_aStationID));

    // 打包
    memcpy(send_buf, &cmd_head, sizeof(SeriverCommandHead));
    memcpy(send_buf + sizeof(SeriverCommandHead), packet_data, packet_size);

    // 发送：源为 FISH,目标为 RTU（内部通信会自动逐级转发）
    int ret = SendDataToDes(send_buf, cmd_data_len, SD_FISH_ID, SD_RTU_ID);
    if (ret < 0) {
        LOG(LOG_ERROR, "send_adcp_raw_data: SendDataToDes failed");
    } 
    else 
    {
        LOG(LOG_DEBUG, "send_adcp_raw_data: forwarded %d bytes", packet_size);
    }

    free(send_buf);
    return ret;
}


// 辅助：更新 RDI 数据包末尾的 CRC
static void update_rdi_checksum(uint8_t *packet, size_t packet_size) 
{
    if (packet_size < 4) 
        return;
    size_t checksum_len = packet_size - 4;
    uint16_t new_checksum = rdi_adcp_checksum(packet, checksum_len);
    packet[packet_size - 2] = new_checksum & 0xFF;
    packet[packet_size - 1] = (new_checksum >> 8) & 0xFF;
    LOG(LOG_DEBUG, "Updated RDI CRC to 0x%04X", new_checksum);
}

// 辅助：小端写入 16 位
static inline void write_le16(uint8_t *buf, uint16_t val) 
{
    buf[0] = val & 0xFF;
    buf[1] = (val >> 8) & 0xFF;
}

// 主替换函数
int replace_and_adjust_gga_in_rdi_packet(const uint8_t *orig_packet, size_t orig_size,uint8_t **new_packet, size_t *new_size,
                                            const char *new_gga_str, size_t new_gga_len) 
{
    if (!orig_packet || !new_packet || !new_size || !new_gga_str) 
    {
        LOG(LOG_ERROR, "Invalid parameters");
        return ERROR;
    }

    if (orig_size < 6 || orig_packet[0] != 0x7F || orig_packet[1] != 0x7F) 
    {
        LOG(LOG_ERROR, "Invalid RDI header");
        return ERROR;
    }

    uint8_t num_types = orig_packet[5];
    if (num_types == 0 || num_types > 50) 
    {
        LOG(LOG_ERROR, "Invalid num_data_types: %u", num_types);
        return ERROR;
    }

    // 解析原始偏移量
    size_t offset_array_start = 6;
    uint16_t orig_offsets[50];
    for (int i = 0; i < num_types; i++) 
    {
        orig_offsets[i] = le16_to_cpu(orig_packet + offset_array_start + i * 2);
    }

    // 查找所有内部 GGA 块
    typedef struct 
    {
        int idx;
        size_t block_offset;      // 块起始偏移
        size_t str_offset;        // NMEA 字符串在原包中的偏移
        size_t orig_str_len;
        size_t new_str_len;
    } GgaBlock;

    GgaBlock blocks[10];
    int block_count = 0;
    int total_delta = 0;

    for (int i = 0; i < num_types; i++) 
    {
        uint16_t offset = orig_offsets[i];
        if (offset == 0 || offset + 4 > orig_size) 
            continue;
        uint16_t block_id = le16_to_cpu(orig_packet + offset);
        if (block_id != RDI_DATA_ID_NMEA_GPS_DATA) 
            continue;
        uint16_t message_id = le16_to_cpu(orig_packet + offset + 2);
        if (message_id != 0x0004 && message_id != 0x0204) 
            continue; // 只处理 GGA
        uint16_t message_size = le16_to_cpu(orig_packet + offset + 4);
        if (message_size < 8) 
            continue;
        size_t str_offset = offset + 2 + 2 + 2 + 8; // 跳过 ID(2) + msg_id(2) + msg_size(2) + delta_time(8)
        size_t str_len = message_size - 8;
        if (str_offset + str_len > orig_size) 
            continue;

        blocks[block_count].idx = i;
        blocks[block_count].block_offset = offset;
        blocks[block_count].str_offset = str_offset;
        blocks[block_count].orig_str_len = str_len;
        blocks[block_count].new_str_len = new_gga_len;
        total_delta += (new_gga_len - str_len);
        block_count++;
        if (block_count >= 10) 
            break;
    }

    if (block_count == 0) 
    {
        LOG(LOG_WARNING, "No internal GGA block found");
        return ERROR;
    }

    // 分配新数据包
    *new_size = orig_size + total_delta;
    if (*new_size > RDI_MAX_PACKET_SIZE) 
    {
        LOG(LOG_ERROR, "New packet too large: %zu", *new_size);
        return ERROR;
    }
    *new_packet = (uint8_t *)malloc(*new_size);
    if (!*new_packet) 
    {
        LOG(LOG_ERROR, "malloc failed");
        return ERROR;
    }
    uint8_t *pkt = *new_packet;
    memcpy(pkt, orig_packet, orig_size);

    // 按字符串偏移从小到大排序（从后往前移动）
    for (int i = 0; i < block_count - 1; i++) 
    {
        for (int j = i + 1; j < block_count; j++) 
        {
            if (blocks[i].str_offset > blocks[j].str_offset) 
            {
                GgaBlock tmp = blocks[i];
                blocks[i] = blocks[j];
                blocks[j] = tmp;
            }
        }
    }

    // 从后往前移动数据并替换字符串
    size_t current_size = orig_size;
    for (int b = block_count - 1; b >= 0; b--) {
        GgaBlock *blk = &blocks[b];
        int delta = blk->new_str_len - blk->orig_str_len;
        if (delta != 0) {
            size_t move_start = blk->str_offset + blk->orig_str_len;
            size_t move_size = current_size - move_start;
            if (move_size > 0) {
                memmove(pkt + move_start + delta, pkt + move_start, move_size);
            }
            current_size += delta;
        }
        memcpy(pkt + blk->str_offset, new_gga_str, blk->new_str_len);
        // 更新该块内的 message_size
        uint16_t new_message_size = 8 + blk->new_str_len;
        write_le16(pkt + blk->block_offset + 4, new_message_size);
    }

    // 更新偏移量数组
    // 先计算每个块之后累计的 delta
    // 更新所有数据类型的偏移量
    for (int i = 0; i < num_types; i++) 
    {
        uint16_t old_off = orig_offsets[i];
        uint16_t new_off = old_off;
        // 查找该偏移是否属于某个块的起始
        int is_block_start = 0;
        for (int b = 0; b < block_count; b++) 
        {
            if (blocks[b].block_offset == old_off) 
            {
                // 块起始偏移不变（因为它前面的数据未移动）
                new_off = old_off;
                is_block_start = 1;
                break;
            }
        }
        if (!is_block_start) 
        {
            // 非块起始的偏移,需要加上所有字符串偏移小于它的块的 delta 之和
            int adjust = 0;
            for (int b = 0; b < block_count; b++) 
            {
                if (blocks[b].str_offset < old_off) 
                {
                    adjust += (blocks[b].new_str_len - blocks[b].orig_str_len);
                }
            }
            new_off = old_off + adjust;
        }
        write_le16(pkt + offset_array_start + i * 2, new_off);
    }

    // 更新数据包总长度（bytes_in_ensemble）
    uint16_t new_ensemble_bytes = (*new_size) - 2; // 减去 0x7F 0x7F
    write_le16(pkt + 2, new_ensemble_bytes);

    // 重新计算 CRC
    update_rdi_checksum(pkt, *new_size);

    LOG(LOG_DEBUG, "RDI packet adjusted: old=%zu, new=%zu, delta=%d", orig_size, *new_size, total_delta);
    return 0;
}