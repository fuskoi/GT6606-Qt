#ifndef _TIMER_MANAGER_H
#define _TIMER_MANAGER_H

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <pthread.h>
#include <sys/timerfd.h>
#include <sys/epoll.h>
#include <unistd.h>
#include <time.h>
#include <errno.h>
#include <stdbool.h>

#define MAX_EVENTS 10
#define NS_PER_MS 1000000
#define US_PER_MS 1000
#define INITIAL_CAPACITY 128

typedef enum {
    TIMER_ONCE,
    TIMER_REPEAT,
    TIMER_MULTI_SHOT
} TimerType;

/* 执行通道：定时器线程只负责"到期派发"，业务回调在对应通道的工作线程里执行。
   同一通道内串行（保留回调之间不并发的既有假设），不同通道之间互不阻塞。 */
typedef enum {
    TIMER_LANE_FAST = 0,   /* 轻量、必须准时：状态帧、水位、限位/错误判断等 */
    TIMER_LANE_MOTOR,      /* 电机、编码器、测流状态机：可能阻塞，和 FAST 隔离 */
    TIMER_LANE_NET,        /* 网络/串口发送类 */
    TIMER_LANE_MAX
} TimerLane;

typedef struct Timer {
    int id;
    int fd;
    TimerType type;
    uint64_t interval;
    int remaining;
    void (*callback)(void*);
    void* arg;
    uint64_t expire;
    bool active;
    int task_id;  // 关联的任务ID
    bool paused;  // 定时器是否暂停
    uint64_t remaining_pause; // 暂停时剩余的毫秒数
    uint64_t pause_start;     // 暂停开始时间
    int lane;        // 所属执行通道
    int in_flight;   // 该定时器的回调正在 lane 线程里执行（用于防重入）
    int refcount;    // 引用计数：堆/哈希持有 1，派发出的 job 各持有 1
} Timer;

/* 一次派发 */
typedef struct TimerJob {
    struct TimerJob* next;
    void (*cb)(void*);
    void* arg;
    struct Timer* owner;     // 持有引用的定时器
} TimerJob;

/* 每个通道的运行环境 */
typedef struct {
    pthread_mutex_t lock;
    pthread_cond_t  cond;
    TimerJob*       head;
    TimerJob*       tail;
    pthread_t       thread;
    bool            running;
    unsigned long   executed;   // 已执行回调数
    unsigned long   skipped;    // 上一拍还没跑完而跳过
} TimerLaneRuntime;

typedef struct HashEntry {
    int key;
    int value;
    struct HashEntry* next;
} HashEntry;

typedef struct {
    Timer** heap;
    int capacity;
    int size;
    pthread_mutex_t lock;
    int epoll_fd;
    pthread_t thread;
    int next_id;
    HashEntry* hash_table[128];
    TimerLaneRuntime lanes[TIMER_LANE_MAX];
    unsigned long dispatch_failed;   // job 分配失败次数
} TimerManager;
extern TimerManager manager;

/* 定时器线程每完成一轮 epoll 处理就自增，供独立看门狗线程判断 timer 线程是否卡死 */
extern volatile unsigned long g_timer_tick_count;


#include <stdbool.h>

// 定义内存屏障宏（可移植版本）
#if defined(__GNUC__) && (__GNUC__ > 4 || (__GNUC__ == 4 && __GNUC_MINOR__ >= 1))
    #define MEMORY_BARRIER() __sync_synchronize()
#elif defined(__x86_64__) || defined(__i386__)
    #define MEMORY_BARRIER() asm volatile("mfence" ::: "memory")
#else
    #define MEMORY_BARRIER() asm volatile("" ::: "memory")
#endif


typedef struct {
    int timer_id;
    uint64_t start_time;    // 定时器启动时间
    uint64_t timeout_ms;    // 超时时间（毫秒）
    volatile bool expired;  // 过期标志
} TimeoutTimer;

TimeoutTimer start_timeout_timer(uint64_t timeout_ms);
bool timeout_expired(TimeoutTimer* timer);
void cancel_timeout_timer(TimeoutTimer* timer);





void timer_init();
int  add_timer(uint64_t delay, uint64_t interval, TimerType type, int count, 
             void (*cb)(void*), void* arg, int task_id);
/* 指定执行通道；add_timer 等价于 TIMER_LANE_FAST */
int  add_timer_lane(uint64_t delay, uint64_t interval, TimerType type, int count,
             void (*cb)(void*), void* arg, int task_id, TimerLane lane);
bool remove_timer(int timer_id);
void remove_all_timers_for_task(int task_id);
void timer_cleanup();
bool pause_timer(int timer_id);
bool resume_timer(int timer_id);
bool pause_timeout_timer(TimeoutTimer* timer);
bool resume_timeout_timer(TimeoutTimer* timer);

#endif