#ifndef _TASK_QUEUE_H
#define _TASK_QUEUE_H

#include <stdio.h>
#include <stdlib.h>
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#include <sys/time.h>
#include <stdbool.h>
#include <errno.h>
#include <signal.h>

// 超时信号定义
#define TIMEOUT_SIGNAL SIGUSR1

// 任务状态枚举
typedef enum {
    TASK_PENDING,
    TASK_RUNNING,
    TASK_TIMEOUT,
    TASK_CANCELLED,
    TASK_COMPLETED
} TaskStatus;

// 任务结构体
typedef struct Task {
    void (*func)(void*);      // 任务函数指针
    void* arg;                // 任务参数
    long delay_ms;            // 延时时间（毫秒）
    long timeout_ms;          // 超时时间（毫秒）
    long exec_time;           // 计划执行时间（绝对时间）
    long start_time;          // 任务开始时间
    TaskStatus status;        // 任务状态
    pthread_mutex_t status_mutex;    // 任务状态锁
    pthread_t thread_id;      // 任务线程ID
    struct Task* next;        // 链表指针
    int ref_count;            // 引用计数（新增）
    pthread_mutex_t ref_mutex;// 引用计数锁（新增）
} Task;

// 任务队列结构体
#define TASK_QUEUE_MAX_DEPTH   64   /* 队列最大积压深度：超过则丢弃新任务并告警 */
#define TASK_MAX_CONCURRENT    16   /* 同时执行的任务线程上限（每个任务 1~2 个线程） */

typedef struct {
    Task* head;               // 任务链表头
    pthread_mutex_t mutex;    // 队列锁
    pthread_cond_t cond;      // 条件变量
    bool paused;              // 队列暂停标志
    bool cancelled;           // 队列取消标志
    pthread_t scheduler_thread; // 调度线程
    long pause_time;          // 暂停开始时间
    long pause_duration;      // 已暂停时间
    int count;                // 当前排队任务数（用于限流）
} TaskQueue;

// 函数声明
long get_current_time_ms(void);
Task* task_create(void (*func)(void*), void* arg, long delay_ms, long timeout_ms);
void task_ref(Task* task);        // 新增：增加引用计数
void task_unref(Task* task);      // 新增：减少引用计数
void task_destroy(Task *task);
void *task_thread(void *arg);
void *scheduler_thread(void *arg);
void task_queue_init(TaskQueue *queue);
/* 入队：返回 0 成功；-1 表示被丢弃（队列满/已取消/线程创建失败），此时 arg 由调用者负责释放 */
int  task_queue_add(TaskQueue* queue, void (*func)(void*), void* arg, long delay_ms, long timeout_ms);
/* 入队：失败时用 arg_free 释放 arg，避免"丢弃即泄漏"（复审 N5） */
int  task_queue_add_ex(TaskQueue* queue, void (*func)(void*), void* arg,
                       long delay_ms, long timeout_ms, void (*arg_free)(void*));
void task_queue_pause(TaskQueue *queue);
void task_queue_resume(TaskQueue *queue);
void task_queue_cancel(TaskQueue *queue);
void task_queue_destroy(TaskQueue *queue);
void cleanup_task_queue(TaskQueue *queue);

#endif