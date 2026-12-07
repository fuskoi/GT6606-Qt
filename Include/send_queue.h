#ifndef _SEND_QUEUE_H
#define _SEND_QUEUE_H

#include "Common.h"
#include "WebSeriver.h"

// 发送任务结构体
typedef struct _SendTask {
    uint8_t *pData;             // 数据指针
    uint16_t u16DataLen;        // 数据长度
    uint8_t u8Source;           // 源地址
    uint8_t u8Dest;             // 目标地址
    struct _SendTask *next;     // 下一个任务指针
} SendTask;

typedef struct {
    char ip[16];      // IP地址
    uint8_t device_id; // 设备ID
} DeviceIPMapping;

// 内存池配置
#define MEMORY_POOL_SIZE 100    // 内存池大小

// 发送队列结构体
typedef struct _SendQueue {
    SendTask *head;             // 队列头
    SendTask *tail;             // 队列尾
    pthread_spinlock_t spinlock; // 自旋锁（单核环境更高效）
    pthread_cond_t cond;        // 条件变量
    bool spinlock_initialized;  // 自旋锁初始化状态
    bool cond_initialized;      // 条件变量初始化状态
    volatile bool running;      // 运行标志
    uint32_t max_size;          // 最大队列大小
    uint32_t current_size;      // 当前队列大小
    
    // 内存池管理
    SendTask *free_tasks[MEMORY_POOL_SIZE]; // 空闲任务池
    int free_task_count;        // 空闲任务数量
    pthread_spinlock_t pool_spinlock; // 内存池自旋锁
    bool pool_spinlock_initialized; // 内存池锁初始化状态
    
    // 性能统计
    uint64_t total_enqueued;    // 总入队数
    uint64_t total_dequeued;    // 总出队数
    uint64_t total_dropped;     // 总丢弃数
    uint32_t max_queue_depth;   // 最大队列深度
    uint32_t contention_count;  // 锁竞争计数
} SendQueue;

// 函数声明
int SendDataToDes(uint8_t *pData, uint16_t u16datalen, uint8_t u8Source, uint8_t u8Dest);
uint8_t GetDeviceIDByIP(const char *ip);
const char *GetIPByDeviceID(uint8_t device_id);
int SendQueue_Init(void);
void SendQueue_Destroy(void);
void* SendQueue_WorkerThread(void* arg);

int SendDataToDes_Internal(SendTask *task);

/* ===== RTU<->DRIVE 独立TCP通道（rtu_direct_tcp.c） ===== */
int init_rtu_direct_tcp_server(void);   /* RTU侧：起5002服务端+接收线程 */
int init_drive_rtu_direct_tcp(void);    /* DRIVE侧：连RTU 5002+接收/保活线程 */
int get_rtu_client_fd(void);            /* RTU侧：当前DRIVE连接fd,无连接返回-1 */
int rtu_client_send(const uint8_t *data, int len);  /* RTU侧：向DRIVE发一帧(带长度前缀) */
int rtu_direct_send(const uint8_t *data, int len);  /* DRIVE侧：向RTU发一帧(带长度前缀) */

// 全局队列声明
extern SendQueue g_sendQueue;

#endif