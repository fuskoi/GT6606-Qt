#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>
#include "log.h"
#include "send_queue.h"
#include "zigbee_Data_proc.h"
#include "tcp_interface.h"
#include "CRC.h"
#include "SL651_2014.h"
#include "UartProcess.h"

// IP到设备ID的映射表
static const DeviceIPMapping g_device_ip_mapping[] = 
{
    {"192.168.1.232", SD_RTU_ID},    // RTU设备
    {"192.168.1.234", SD_DRIVE_ID},  // DRIVE设备
    {"192.168.1.233", SD_CAR_ID},    // CAR设备
    {"192.168.1.235", SD_FISH_ID},   // FISH设备
    {"", SD_RTU_ID},                 // 空项：用于结束遍历
    {"", 0}
};



// 配置参数
#define MAX_QUEUE_SIZE 200      // 减小队列大小,减少内存占用
#define MAX_SINGLE_PACKET_SIZE 2048
#define MAX_RETRY_SEND_COUNT 2       // 减少重试次数
#define RETRY_INTERVAL_US 500   // 重试间隔(微秒)
#define STATS_INTERVAL_SEC 5    // 统计信息打印间隔

// 全局发送队列
SendQueue g_sendQueue = {0};

// 内存池管理函数
static void MemoryPool_Init(void);
static SendTask* MemoryPool_AllocTask(void);
static void MemoryPool_FreeTask(SendTask *task);
static void MemoryPool_Destroy(void);
static void SendQueue_PrintStats(void);

// 通过IP获取设备ID
uint8_t GetDeviceIDByIP(const char* ip) {
    if (!ip || strlen(ip) == 0) return 0xFF;
    
    for (int i = 0; g_device_ip_mapping[i].ip[0] != '\0'; i++) {
        if (strcmp(ip, g_device_ip_mapping[i].ip) == 0) {
            return g_device_ip_mapping[i].device_id;
        }
    }
    return 0xFF;
}

// 通过设备ID获取IP
const char* GetIPByDeviceID(uint8_t device_id) 
{
    for (int i = 0; g_device_ip_mapping[i].ip[0] != '\0'; i++) 
    {
        if (g_device_ip_mapping[i].device_id == device_id) 
        {
            return g_device_ip_mapping[i].ip;
        }
    }
    return NULL;
}



/**
 * @brief 初始化发送队列（含内存池）
 */
int SendQueue_Init(void)
{
    int ret = SUCCESS;
    
    // 检查是否已初始化
    if (g_sendQueue.spinlock_initialized) {
        LOG(LOG_WARNING, "Send queue already initialized");
        return SUCCESS;
    }
    
    // 初始化队列结构
    memset(&g_sendQueue, 0, sizeof(g_sendQueue));
    g_sendQueue.head = NULL;
    g_sendQueue.tail = NULL;
    g_sendQueue.running = true;
    g_sendQueue.max_size = MAX_QUEUE_SIZE;
    g_sendQueue.current_size = 0;
    
    // 初始化统计
    g_sendQueue.total_enqueued = 0;
    g_sendQueue.total_dequeued = 0;
    g_sendQueue.total_dropped = 0;
    g_sendQueue.max_queue_depth = 0;
    g_sendQueue.contention_count = 0;
    
    // 初始化主自旋锁
    if (pthread_spin_init(&g_sendQueue.spinlock, PTHREAD_PROCESS_PRIVATE) != 0) {
        LOG(LOG_ERROR, "Failed to initialize send queue spinlock");
        return ERROR;
    }
    g_sendQueue.spinlock_initialized = true;
    
    // 初始化条件变量
    if (pthread_cond_init(&g_sendQueue.cond, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize send queue condition variable");
        pthread_spin_destroy(&g_sendQueue.spinlock);
        g_sendQueue.spinlock_initialized = false;
        return ERROR;
    }
    g_sendQueue.cond_initialized = true;
    
    // 初始化内存池
    MemoryPool_Init();
    
    // 创建发送工作线程
    pthread_t worker_thread;
    if (pthread_create(&worker_thread, NULL, SendQueue_WorkerThread, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to create send queue worker thread");
        pthread_spin_destroy(&g_sendQueue.spinlock);
        pthread_cond_destroy(&g_sendQueue.cond);
        g_sendQueue.spinlock_initialized = false;
        g_sendQueue.cond_initialized = false;
        MemoryPool_Destroy();
        return ERROR;
    }
    
    pthread_detach(worker_thread);
    
    LOG(LOG_INFO, "Send queue initialized successfully (spinlock + memory pool)");
    return ret;
}

/**
 * @brief 初始化内存池
 */
static void MemoryPool_Init(void)
{
    memset(g_sendQueue.free_tasks, 0, sizeof(g_sendQueue.free_tasks));
    g_sendQueue.free_task_count = 0;
    
    // 初始化内存池自旋锁
    if (pthread_spin_init(&g_sendQueue.pool_spinlock, PTHREAD_PROCESS_PRIVATE) != 0) {
        LOG(LOG_ERROR, "Failed to initialize memory pool spinlock");
        return;
    }
    g_sendQueue.pool_spinlock_initialized = true;
    
    LOG(LOG_DEBUG, "Memory pool initialized (size: %d)", MEMORY_POOL_SIZE);
}

/**
 * @brief 从内存池分配任务
 */
static SendTask* MemoryPool_AllocTask(void)
{
    SendTask *task = NULL;
    
    if (g_sendQueue.pool_spinlock_initialized) {
        pthread_spin_lock(&g_sendQueue.pool_spinlock);
        
        if (g_sendQueue.free_task_count > 0) {
            task = g_sendQueue.free_tasks[--g_sendQueue.free_task_count];
            g_sendQueue.free_tasks[g_sendQueue.free_task_count] = NULL;
        }
        
        pthread_spin_unlock(&g_sendQueue.pool_spinlock);
    }
    
    if (task == NULL) {
        // 池为空,分配新的
        task = (SendTask *)malloc(sizeof(SendTask));
        if (task != NULL) {
            memset(task, 0, sizeof(SendTask));
        }
    }
    
    return task;
}

/**
 * @brief 释放任务到内存池
 */
static void MemoryPool_FreeTask(SendTask *task)
{
    if (task == NULL) return;
    
    // 清空任务内容
    memset(task, 0, sizeof(SendTask));
    
    if (g_sendQueue.pool_spinlock_initialized) {
        pthread_spin_lock(&g_sendQueue.pool_spinlock);
        
        if (g_sendQueue.free_task_count < MEMORY_POOL_SIZE) {
            g_sendQueue.free_tasks[g_sendQueue.free_task_count++] = task;
            task = NULL; // 已被池接管
        }
        
        pthread_spin_unlock(&g_sendQueue.pool_spinlock);
    }
    
    // 如果池已满或未初始化,直接释放
    if (task != NULL) {
        free(task);
    }
}

/**
 * @brief 销毁内存池
 */
static void MemoryPool_Destroy(void)
{
    if (!g_sendQueue.pool_spinlock_initialized) {
        return;
    }
    
    pthread_spin_lock(&g_sendQueue.pool_spinlock);
    
    // 释放内存池中所有任务
    for (int i = 0; i < g_sendQueue.free_task_count; i++) {
        if (g_sendQueue.free_tasks[i] != NULL) {
            free(g_sendQueue.free_tasks[i]);
            g_sendQueue.free_tasks[i] = NULL;
        }
    }
    
    g_sendQueue.free_task_count = 0;
    
    pthread_spin_unlock(&g_sendQueue.pool_spinlock);
    pthread_spin_destroy(&g_sendQueue.pool_spinlock);
    g_sendQueue.pool_spinlock_initialized = false;
    
    LOG(LOG_DEBUG, "Memory pool destroyed");
}

/**
 * @brief 发送队列销毁
 */
void SendQueue_Destroy(void)
{
    static bool destroying = false;
    
    // 防止重复销毁
    if (destroying || !g_sendQueue.spinlock_initialized) {
        return;
    }
    destroying = true;
    
    LOG(LOG_INFO, "Destroying send queue...");
    
    // 设置停止标志
    g_sendQueue.running = false;
    
    // 唤醒所有可能等待的线程
    if (g_sendQueue.cond_initialized) {
        pthread_cond_broadcast(&g_sendQueue.cond);
    }
    
    // 清空队列
    SendTask *current = NULL;
    SendTask *next = NULL;
    
    if (g_sendQueue.spinlock_initialized) {
        pthread_spin_lock(&g_sendQueue.spinlock);
        
        current = g_sendQueue.head;
        g_sendQueue.head = NULL;
        g_sendQueue.tail = NULL;
        g_sendQueue.current_size = 0;
        
        pthread_spin_unlock(&g_sendQueue.spinlock);
    }
    
    // 清理队列中所有任务
    while (current != NULL) {
        next = current->next;
        
        // 释放数据
        if (current->pData != NULL) {
            free(current->pData);
            current->pData = NULL;
        }
        
        // 释放任务节点
        free(current);
        current = next;
    }
    
    // 打印最终统计信息
    LOG(LOG_INFO, "Send queue final stats: "
        "Enqueued=%lu, Dequeued=%lu, Dropped=%lu, MaxDepth=%u",
        g_sendQueue.total_enqueued,
        g_sendQueue.total_dequeued,
        g_sendQueue.total_dropped,
        g_sendQueue.max_queue_depth);
    
    // 安全销毁条件变量
    if (g_sendQueue.cond_initialized) {
        usleep(10000); // 等待10ms
        pthread_cond_destroy(&g_sendQueue.cond);
        g_sendQueue.cond_initialized = false;
    }
    
    // 安全销毁自旋锁
    if (g_sendQueue.spinlock_initialized) {
        pthread_spin_destroy(&g_sendQueue.spinlock);
        g_sendQueue.spinlock_initialized = false;
    }
    
    // 销毁内存池
    MemoryPool_Destroy();
    
    destroying = false;
    LOG(LOG_INFO, "Send queue destroyed");
}

/**
 * @brief 向发送队列添加任务（使用自旋锁+内存池）
 */
int SendDataToDes(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest)
{
    // 参数检查
    if (pData == NULL || u16datalen == 0 || u16datalen > MAX_INNER_FRAME_SIZE) {
        LOG(LOG_ERROR, "Invalid parameters for SendDataToDes");
        return ERROR;
    }
    
    // 快速检查：如果队列可能已满,直接丢弃
    if (g_sendQueue.current_size >= g_sendQueue.max_size) {
        g_sendQueue.total_dropped++;
        return ERROR;
    }
    
    int retry_count = 0;
    int lock_result = 0;
    
    // 使用自旋锁+重试机制
    while (retry_count < MAX_RETRY_SEND_COUNT) {
        lock_result = pthread_spin_trylock(&g_sendQueue.spinlock);
        
        if (lock_result == 0) {
            break;  // 成功获取锁
        } else if (lock_result == EBUSY) {
            retry_count++;
            g_sendQueue.contention_count++;
            
            // 指数退避
            usleep(RETRY_INTERVAL_US * (1 << (retry_count - 1)));
            
            if (retry_count == MAX_RETRY_SEND_COUNT) {
                // 最后一次尝试使用阻塞锁
                pthread_spin_lock(&g_sendQueue.spinlock);
                break;
            }
            continue;
        } else {
            LOG(LOG_ERROR, "Send queue spinlock trylock failed: %s", strerror(lock_result));
            g_sendQueue.total_dropped++;
            return ERROR;
        }
    }
    
    // 再次检查队列大小（在锁内）
    if (g_sendQueue.current_size >= g_sendQueue.max_size) {
        pthread_spin_unlock(&g_sendQueue.spinlock);
        g_sendQueue.total_dropped++;
        LOG(LOG_WARNING, "Send queue is full, dropping packet");
        return ERROR;
    }
    
    // 从内存池分配任务
    SendTask *new_task = MemoryPool_AllocTask();
    if (new_task == NULL) {
        pthread_spin_unlock(&g_sendQueue.spinlock);
        LOG(LOG_ERROR, "Failed to allocate memory for send task");
        g_sendQueue.total_dropped++;
        return ERROR;
    }
    
    // 复制数据
    new_task->pData = (uint8_t *)malloc(u16datalen);
    if (new_task->pData == NULL) {
        MemoryPool_FreeTask(new_task);
        pthread_spin_unlock(&g_sendQueue.spinlock);
        LOG(LOG_ERROR, "Failed to allocate memory for send data");
        g_sendQueue.total_dropped++;
        return ERROR;
    }
    
    memcpy(new_task->pData, pData, u16datalen);
    new_task->u16DataLen = u16datalen;
    new_task->u8Source = u8Source;
    new_task->u8Dest = u8Dest;
    new_task->next = NULL;
    
    // 将任务添加到队列尾部
    if (g_sendQueue.tail == NULL) {
        // 队列为空
        g_sendQueue.head = new_task;
        g_sendQueue.tail = new_task;
    } else {
        // 队列非空,添加到尾部
        g_sendQueue.tail->next = new_task;
        g_sendQueue.tail = new_task;
    }
    
    g_sendQueue.current_size++;
    g_sendQueue.total_enqueued++;
    
    // 更新最大队列深度
    if (g_sendQueue.current_size > g_sendQueue.max_queue_depth) {
        g_sendQueue.max_queue_depth = g_sendQueue.current_size;
    }
    
    pthread_spin_unlock(&g_sendQueue.spinlock);
    
    // 通知工作线程有新任务
    pthread_cond_signal(&g_sendQueue.cond);
    
    // 定期打印统计信息
    static time_t last_stat_time = 0;
    time_t current_time = time(NULL);
    if (current_time - last_stat_time >= STATS_INTERVAL_SEC) {
        SendQueue_PrintStats();
        last_stat_time = current_time;
    }
    
    //LOG(LOG_DEBUG, "SendDataToDes task added to send queue, current size: %u", g_sendQueue.current_size);
    return SUCCESS;
}

/**
 * @brief 从队列获取任务（使用自旋锁）
 */
static SendTask* SendQueue_GetTask(void)
{
    SendTask *task = NULL;
    
    // 安全检查
    if (!g_sendQueue.spinlock_initialized) {
        LOG(LOG_ERROR, "Send queue spinlock not initialized");
        return NULL;
    }
    
    int lock_result = pthread_spin_lock(&g_sendQueue.spinlock);
    if (lock_result != 0) {
        LOG(LOG_ERROR, "Failed to lock send queue spinlock: %s", strerror(lock_result));
        return NULL;
    }
    
    // 等待队列非空或停止运行
    while (g_sendQueue.head == NULL && g_sendQueue.running) {
        if (g_sendQueue.cond_initialized) {
            pthread_spin_unlock(&g_sendQueue.spinlock);
            // 使用条件变量等待（带超时避免永久阻塞）
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_nsec += 100000000; // 100ms超时
            
            pthread_mutex_t temp_mutex;
            pthread_mutex_init(&temp_mutex, NULL);
            pthread_mutex_lock(&temp_mutex);
            pthread_cond_timedwait(&g_sendQueue.cond, &temp_mutex, &ts);
            pthread_mutex_unlock(&temp_mutex);
            pthread_mutex_destroy(&temp_mutex);
            
            pthread_spin_lock(&g_sendQueue.spinlock);
        } else {
            // 如果没有条件变量,短暂等待后重试
            pthread_spin_unlock(&g_sendQueue.spinlock);
            usleep(10000); // 10ms
            pthread_spin_lock(&g_sendQueue.spinlock);
        }
    }
    
    if (g_sendQueue.head != NULL) {
        // 获取队首任务
        task = g_sendQueue.head;
        g_sendQueue.head = task->next;
        
        if (g_sendQueue.head == NULL) {
            g_sendQueue.tail = NULL; // 队列已空
        }
        
        g_sendQueue.current_size--;
        g_sendQueue.total_dequeued++;
    }
    
    pthread_spin_unlock(&g_sendQueue.spinlock);
    
    return task;
}

/**
 * @brief 打印统计信息
 */
static void SendQueue_PrintStats(void)
{
    if (!g_sendQueue.spinlock_initialized) {
        return;
    }
    
    pthread_spin_lock(&g_sendQueue.spinlock);
    
    LOG(LOG_INFO, "SendQueue Stats - "
        "Enqueued: %lu, Dequeued: %lu, Dropped: %lu, "
        "Current: %u/%u, MaxDepth: %u, Contention: %u, "
        "FreeTasks: %d/%d",
        g_sendQueue.total_enqueued,
        g_sendQueue.total_dequeued,
        g_sendQueue.total_dropped,
        g_sendQueue.current_size,
        g_sendQueue.max_size,
        g_sendQueue.max_queue_depth,
        g_sendQueue.contention_count,
        g_sendQueue.free_task_count,
        MEMORY_POOL_SIZE);
    
    pthread_spin_unlock(&g_sendQueue.spinlock);
}


/**
 * @brief 工作线程（使用内存池释放任务）
 */
void* SendQueue_WorkerThread(void* arg)
{
    (void)arg;
    
    LOG(LOG_INFO, "Send queue worker thread started");
    
    while (g_sendQueue.running) {
        SendTask *task = SendQueue_GetTask();
        
        if (task == NULL) {
            if (!g_sendQueue.running) {
                break;
            }
            continue;
        }
        
        // 记录任务信息（仅调试时开启）
        // LOG(LOG_DEBUG, "Processing task: len=%u, src=%u, dest=%u", 
        //     task->u16DataLen, task->u8Source, task->u8Dest);
        
        // 执行实际发送
        int send_result = SendDataToDes_Internal(task);
        
        if (send_result < 0) {
            LOG(LOG_WARNING, "Failed to send data, result: %d", send_result);
        } else if (send_result > 0) {
            // LOG(LOG_DEBUG, "Data sent successfully, bytes: %d", send_result);
        }
        
        // 安全清理任务资源
        if (task->pData != NULL) {
            free(task->pData);
            task->pData = NULL;
        }
        
        // 使用内存池释放任务
        MemoryPool_FreeTask(task);
    }
    
    LOG(LOG_INFO, "Send queue worker thread stopped");
    return NULL;
}

// SendDataToDes_Internal 函数保持不变...

/**
 * @brief 实际的发送函数（重构以避免死锁）
 * @param task 发送任务
 * @return 成功返回发送的字节数,失败返回ERROR
 */
// 修改 SendDataToDes_Internal 函数,添加安全检查和客户端重启检测
/**
 * @brief 链式通信发送函数（最终简化版）
 * 根据链式通信规则：RTU↔DRIVE↔CAR↔FISH
 * CAR作为TCP服务器,DRIVE和FISH作为TCP客户端
 */
// int SendDataToDes_Internal(SendTask *task)
// {
//     if (task == NULL || task->pData == NULL) {
//         LOG(LOG_ERROR, "SendDataToDes_Internal: invalid task");
//         return ERROR;
//     }
    
//     uint8_t *tempbuffer = NULL;
//     uint32_t u32tail = SeriverCommandtail;
//     int ret = ERROR;
    
//     // 计算帧总长度
//     size_t headSize = sizeof(INNER_COMMUNICATION_HEAD);
//     size_t tailSize = sizeof(INNER_COMMUNICATION_TAIL);
//     int frameLength = headSize + task->u16DataLen + sizeof(SeriverCommandTail) + tailSize;
    
//     // 帧长度检查
//     if (frameLength > 2048 || frameLength < (int)(headSize + tailSize + sizeof(SeriverCommandTail))) {
//         LOG(LOG_ERROR, "Invalid frame length: %d bytes", frameLength);
//         return ERROR;
//     }
    
//     // 分配内存
//     tempbuffer = (uint8_t *)malloc(frameLength);
//     if (tempbuffer == NULL) {
//         LOG(LOG_ERROR, "SendDataToDes_Internal: failed to allocate memory");
//         return ERROR;
//     }
    
//     // 初始化结构体
//     INNER_CONMUNICATION stInnerCommunication;
//     memset(&stInnerCommunication, 0, sizeof(stInnerCommunication));
    
//     // 填充头部信息
//     stInnerCommunication.stInnerHead.u16Head = (uint16_t)(INNER_HEAD1 << 8) | INNER_HEAD2;
//     stInnerCommunication.stInnerHead.u8Source = task->u8Source;
//     stInnerCommunication.stInnerHead.u8Dest = task->u8Dest;
//     stInnerCommunication.stInnerHead.u16DataLen = task->u16DataLen + sizeof(SeriverCommandTail);
//     get_bcd_time((uint8_t*)&stInnerCommunication.stInnerHead.stBcdTime);
    
//     // 拷贝数据到缓冲区
//     memcpy(tempbuffer, &stInnerCommunication.stInnerHead, headSize);
//     memcpy(tempbuffer + headSize, task->pData, task->u16DataLen);
    
//     size_t tail_offset = headSize + task->u16DataLen;
//     memcpy(tempbuffer + tail_offset, &u32tail, sizeof(SeriverCommandTail));
    
//     // 计算 CRC 校验值
//     stInnerCommunication.stInnerTail.u16CRC = CRC16_Modbus(tempbuffer + headSize, 
//                                                           stInnerCommunication.stInnerHead.u16DataLen);
//     stInnerCommunication.stInnerTail.u16tail = INNER_TAIL;
    
//     size_t final_tail_offset = tail_offset + sizeof(SeriverCommandTail);
//     memcpy(tempbuffer + final_tail_offset, &stInnerCommunication.stInnerTail, tailSize);
    
//     // 获取发送方向（根据源和目标确定是上行还是下行）
//     int SendDirection = task->u8Source > task->u8Dest ? g_stDevicelist.ZigBee_up : g_stDevicelist.ZigBee_down;
    
//     LOG(LOG_DEBUG,"Send data to %s data is :",SendDirection == g_stDevicelist.ZigBee_up ? "up" : "down");
//     LOG_ARRAY(LOG_DEBUG, tempbuffer, frameLength, "%02x");
//     // 根据设备类型选择发送方式
// #ifdef RTU_DEVICE
//     // RTU设备：只能通过串口与DRIVE通信
//     if (task->u8Dest >= SD_DRIVE_ID) 
//     {
//         LOG(LOG_DEBUG,"Rtu send data to  %d by serial port",task->u8Dest);
//         ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//     } 
//     else 
//     {
//         LOG(LOG_ERROR, "RTU can only send to by uart (dest: 0x%02X)", task->u8Dest);
//         ret = ERROR;
//     }
    
// #elif defined(DRIVE_DEVICE)
//     // DRIVE设备：可以通过串口与RTU通信,通过TCP与CAR通信
//     if (task->u8Dest <= SD_RTU_ID) 
//     {
//         // 发送给RTU（上行,串口）
//         ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
//     } 
//     else if (task->u8Dest == SD_CAR_ID || task->u8Dest == SD_FISH_ID) 
//     {
//         // 发送给CAR或FISH（上行,需要通过CAR中转）
//         if (g_stTcpConfig.mode == TCP_MODE_CLIENT && g_stTcpConfig.connected) 
//         {
//             ret = SafeTcpSendData(tempbuffer, frameLength);
//             if (ret <= 0) 
//             {
//                 LOG(LOG_WARNING, "TCP send failed, falling back to UART");
//                 ret = UartWrite(g_stDevicelist.UartList[g_stDevicelist.ZigBee_up].i32fd, tempbuffer, frameLength);
//             }
//         } 
//         else 
//         {
//             // TCP未连接,使用串口
//             ret = UartWrite(g_stDevicelist.UartList[g_stDevicelist.ZigBee_up].i32fd, tempbuffer, frameLength);
//         }
//     } 
//     else 
//     {
//         LOG(LOG_ERROR, "DRIVE cannot send to device 0x%02X", task->u8Dest);
//         ret = ERROR;
//     }
    
// #elif defined(CAR_DEVICE)
//     // CAR设备：作为TCP服务器,可以发送给连接的DRIVE或FISH客户端
//     if (task->u8Dest == SD_DRIVE_ID || task->u8Dest == SD_FISH_ID) 
//     {
//         // 获取目标设备的IP
//         const char* dest_ip = GetIPByDeviceID(task->u8Dest);
//         if (dest_ip == NULL) 
//         {
//             LOG(LOG_ERROR, "Unknown device ID: 0x%02X", task->u8Dest);
//             ret = ERROR;
//         } 
//         else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
//         {
//             // 根据IP查找对应的客户端socket
//             int client_sockfd = FindClientSocketByIP(dest_ip);
//             if (client_sockfd > 0) 
//             {
//                 // 发送到指定客户端
//                 ret = TcpSendData(tempbuffer, frameLength, client_sockfd);
//                 if (ret <= 0) 
//                 {
//                     LOG(LOG_WARNING, "TCP send to %s failed", dest_ip);
//                     ret = ERROR;
//                 }
//             } 
//             else 
//             {
//                 LOG(LOG_WARNING, "Device %s (0x%02X) not connected", dest_ip, task->u8Dest);
//                 ret = ERROR;
//             }
//         } 
//         else 
//         {
//             LOG(LOG_ERROR, "CAR is not in server mode");
//             ret = ERROR;
//         }
//     } 
//     else if (task->u8Dest == SD_RTU_ID) 
//     {
//         // CAR不能直接发送给RTU,需要通过DRIVE中转
//         LOG(LOG_ERROR, "CAR cannot send directly to RTU, need DRIVE as bridge");
//         ret = ERROR;
//     } else {
//         LOG(LOG_ERROR, "CAR cannot send to device 0x%02X", task->u8Dest);
//         ret = ERROR;
//     }
    
// #elif defined(FISH_DEVICE)
//     // FISH设备：只能通过TCP与CAR通信
//     if (task->u8Dest == SD_CAR_ID) 
//     {
//         if (g_stTcpConfig.mode == TCP_MODE_CLIENT && g_stTcpConfig.connected) 
//         {
//             ret = SafeTcpSendData(tempbuffer, frameLength);
//             if (ret <= 0) {
//                 LOG(LOG_WARNING, "TCP send to CAR failed");
//                 ret = ERROR;
//             }
//         } 
//         else 
//         {
//             LOG(LOG_WARNING, "TCP not connected");
//             ret = ERROR;
//         }
//     } 
//     else 
//     {
//         LOG(LOG_ERROR, "FISH can only send to CAR (dest: 0x%02X)", task->u8Dest);
//         ret = ERROR;
//     }
    
// #else
//     // 其他设备：默认使用串口
//     ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
// #endif
    
//     // 释放内存
//     free(tempbuffer);
//     return ret;
// }



// 在文件开头添加当前设备ID的定义（根据编译宏）
#if defined(RTU_DEVICE)
    #define CURRENT_DEVICE_ID SD_RTU_ID
#elif defined(DRIVE_DEVICE)
    #define CURRENT_DEVICE_ID SD_DRIVE_ID
#elif defined(CAR_DEVICE)
    #define CURRENT_DEVICE_ID SD_CAR_ID
#elif defined(FISH_DEVICE)
    #define CURRENT_DEVICE_ID SD_FISH_ID
#else
    #define CURRENT_DEVICE_ID 0xFF
    #warning "No device type defined, CURRENT_DEVICE_ID set to 0xFF"
#endif

/**
 * @brief 链式通信发送函数（支持多跳转发）
 * @param task 发送任务（含数据、源、目的）
 * @return 成功返回发送字节数,失败返回 ERROR
 */
int SendDataToDes_Internal(SendTask *task)
{
    if (task == NULL || task->pData == NULL) {
        LOG(LOG_ERROR, "SendDataToDes_Internal: invalid task");
        return ERROR;
    }

    uint8_t *tempbuffer = NULL;
    uint32_t u32tail = SeriverCommandtail;
    int ret = ERROR;

    // 计算帧总长度
    size_t headSize = sizeof(INNER_COMMUNICATION_HEAD);
    size_t tailSize = sizeof(INNER_COMMUNICATION_TAIL);
    int frameLength = headSize + task->u16DataLen + sizeof(SeriverCommandTail) + tailSize;

    if (frameLength > MAX_INNER_FRAME_SIZE  || frameLength < (int)(headSize + tailSize + sizeof(SeriverCommandTail))) {
        LOG(LOG_ERROR, "Invalid frame length: %d bytes", frameLength);
        return ERROR;
    }

    tempbuffer = (uint8_t *)malloc(frameLength);
    if (tempbuffer == NULL) {
        LOG(LOG_ERROR, "SendDataToDes_Internal: failed to allocate memory");
        return ERROR;
    }

    INNER_CONMUNICATION stInnerCommunication;
    memset(&stInnerCommunication, 0, sizeof(stInnerCommunication));

    // 填充头部
    stInnerCommunication.stInnerHead.u16Head = (uint16_t)(INNER_HEAD1 << 8) | INNER_HEAD2;
    stInnerCommunication.stInnerHead.u8Source = task->u8Source;
    stInnerCommunication.stInnerHead.u8Dest = task->u8Dest;
    stInnerCommunication.stInnerHead.u16DataLen = task->u16DataLen + sizeof(SeriverCommandTail);
    get_bcd_time((uint8_t*)&stInnerCommunication.stInnerHead.stBcdTime);

    memcpy(tempbuffer, &stInnerCommunication.stInnerHead, headSize);
    memcpy(tempbuffer + headSize, task->pData, task->u16DataLen);

    size_t tail_offset = headSize + task->u16DataLen;
    memcpy(tempbuffer + tail_offset, &u32tail, sizeof(SeriverCommandTail));

    // CRC 校验
    stInnerCommunication.stInnerTail.u16CRC = CRC16_Modbus(tempbuffer + headSize,
                                                          stInnerCommunication.stInnerHead.u16DataLen);
    stInnerCommunication.stInnerTail.u16tail = INNER_TAIL;

    size_t final_tail_offset = tail_offset + sizeof(SeriverCommandTail);
    memcpy(tempbuffer + final_tail_offset, &stInnerCommunication.stInnerTail, tailSize);

    // 获取发送方向（上行/下行串口,用于可能的回退）
    int SendDirection = (task->u8Source > task->u8Dest) ?
                        g_stDevicelist.ZigBee_up : g_stDevicelist.ZigBee_down;

    //LOG(LOG_DEBUG, "Send data to %s", SendDirection == g_stDevicelist.ZigBee_up ? "up" : "down");
    //LOG_ARRAY(LOG_DEBUG, tempbuffer, frameLength, "%02x");

    // ---------- 多跳路由逻辑开始 ----------
    uint8_t current_id = CURRENT_DEVICE_ID;
    uint8_t dest_id = task->u8Dest;

    // 如果目的就是本机,不应调用此函数（容错处理）
    if (dest_id == current_id) {
        LOG(LOG_ERROR, "Destination is local device, should not call SendDataToDes_Internal");
        free(tempbuffer);
        return ERROR;
    }

    // 确定下一跳设备
    uint8_t next_hop = 0xFF;
    switch (current_id) {
        case SD_RTU_ID:
            // RTU 只能与 DRIVE 直接通信,所有目的都先发给 DRIVE
            next_hop = SD_DRIVE_ID;
            break;

        case SD_DRIVE_ID:
            if (dest_id == SD_RTU_ID) 
            {
                next_hop = SD_RTU_ID;          // 直接发 RTU（串口）
            } 
            else if (dest_id == SD_CAR_ID || dest_id == SD_FISH_ID) 
            {
                next_hop = SD_CAR_ID;           // 经 CAR 转发
            } 
            else 
            {
                LOG(LOG_ERROR, "DRIVE: unknown destination 0x%02X", dest_id);
                free(tempbuffer);
                return ERROR;
            }
            break;

        case SD_CAR_ID:
            if (dest_id == SD_DRIVE_ID) 
            {
                next_hop = SD_DRIVE_ID;
            } 
            else if (dest_id == SD_FISH_ID) 
            {
                next_hop = SD_FISH_ID;
            } 
            else if (dest_id == SD_RTU_ID) 
            {
                next_hop = SD_DRIVE_ID;         // 经 DRIVE 转发到 RTU
            } 
            else 
            {
                LOG(LOG_ERROR, "CAR: unknown destination 0x%02X", dest_id);
                free(tempbuffer);
                return ERROR;
            }
            break;

        case SD_FISH_ID:
            if (dest_id == SD_CAR_ID || dest_id == SD_RTU_ID || dest_id == SD_DRIVE_ID) 
            {
                next_hop = SD_CAR_ID;
            } 
            else 
            {
                LOG(LOG_ERROR, "FISH: cannot send to 0x%02X", dest_id);
                free(tempbuffer);
                return ERROR;
            }
            break;

        default:
            LOG(LOG_ERROR, "Unknown current device ID: 0x%02X", current_id);
            free(tempbuffer);
            return ERROR;
    }

    // 根据下一跳决定通信方式（TCP 或 串口）
    bool use_tcp = false;
    int tcp_ret = ERROR;

    /* ===== RTU<->DRIVE 直连TCP通道优先（rtu_direct_tcp.c,独立socket/端口） ===== */
#ifdef RTU_DEVICE
    if (next_hop == SD_DRIVE_ID)
    {
        tcp_ret = rtu_client_send(tempbuffer, frameLength);
        if (tcp_ret > 0)
        {
            free(tempbuffer);
            return tcp_ret;
        }
        LOG(LOG_WARNING, "RTU->DRIVE direct TCP not connected, falling back to UART");
    }
#elif defined(DRIVE_DEVICE)
    if (next_hop == SD_RTU_ID)
    {
        tcp_ret = rtu_direct_send(tempbuffer, frameLength);
        if (tcp_ret > 0)
        {
            free(tempbuffer);
            return tcp_ret;
        }
        LOG(LOG_WARNING, "DRIVE->RTU direct TCP failed, falling back to UART");
    }
#endif

    // 判断是否使用 TCP：下一跳非 RTU 且本机支持 TCP 连接至下一跳
    if (next_hop != SD_RTU_ID) {
#ifdef DRIVE_DEVICE
        if (next_hop == SD_CAR_ID) use_tcp = true;
#endif
#ifdef CAR_DEVICE
        if (next_hop == SD_DRIVE_ID || next_hop == SD_FISH_ID) use_tcp = true;
#endif
#ifdef FISH_DEVICE
        if (next_hop == SD_CAR_ID) use_tcp = true;
#endif
    }

    if (use_tcp) 
    {
        // TCP 发送
        if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
        {
            // 客户端模式：DRIVE 或 FISH 作为客户端,唯一连接是 CAR
            tcp_ret = SafeTcpSendData(tempbuffer, frameLength);
        } 
        else if (g_stTcpConfig.mode == TCP_MODE_SERVER) 
        {
            // 服务端模式：CAR 作为服务器,根据下一跳 IP 查找对应客户端 socket
            const char* dest_ip = GetIPByDeviceID(next_hop);
            if (dest_ip != NULL) 
            {
                int client_sockfd = FindClientSocketByIP(dest_ip);
                if (client_sockfd > 0) 
                {
                    tcp_ret = TcpSendData(tempbuffer, frameLength, client_sockfd);
                } 
                else 
                {
                    LOG(LOG_WARNING, "Device %s (0x%02X) not connected via TCP", dest_ip, next_hop);
                    tcp_ret = ERROR;
                }
            } 
            else 
            {
                LOG(LOG_ERROR, "Unknown device ID for next hop: 0x%02X", next_hop);
                tcp_ret = ERROR;
            }
        } 
        else 
        {
            LOG(LOG_WARNING, "TCP mode not set, cannot send via TCP");
            tcp_ret = ERROR;
        }

        if (tcp_ret > 0) 
        {
            ret = tcp_ret;
            free(tempbuffer);
            return ret;
        } 
        else 
        {
            LOG(LOG_WARNING, "TCP send failed (ret=%d), falling back to UART", tcp_ret);
            // 继续尝试串口（仅当本机有串口连接至下一跳时有效）
        }
    }

    // 串口发送（用于直连 RTU 或 TCP 失败后的回退）
    if (SendDirection >= 0 && SendDirection < MAX_UART_NUM &&
        g_stDevicelist.UartList[SendDirection].i32fd > 0) 
    {
        ret = UartWrite(g_stDevicelist.UartList[SendDirection].i32fd, tempbuffer, frameLength);
        if (ret <= 0) 
        {
            LOG(LOG_ERROR, "UART write failed, direction=%d, fd=%d",
                SendDirection, g_stDevicelist.UartList[SendDirection].i32fd);
        }
    } 
    else 
    {
        LOG(LOG_ERROR, "Invalid UART direction %d or not opened", SendDirection);
        ret = ERROR;
    }

    free(tempbuffer);
    return ret;
}