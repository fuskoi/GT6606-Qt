#include <unistd.h>
#include "task_queue.h"
#include "log.h"
#include "time.h"
#include "sys/time.h"
#include <string.h>

/* 同时执行的任务数（每个任务还会再起 1 个超时监控线程），用于限制并发线程总量 */
static pthread_mutex_t g_run_lock = PTHREAD_MUTEX_INITIALIZER;
static int g_run_count = 0;

// 获取当前时间（毫秒）
long get_current_time_ms() {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

// 增加任务引用计数
void task_ref(Task* task) {
    if (!task) return;
    pthread_mutex_lock(&task->ref_mutex);
    task->ref_count++;
    pthread_mutex_unlock(&task->ref_mutex);
}

// 减少任务引用计数,如果为0则销毁
void task_unref(Task* task) {
    if (!task) return;
    
    int should_destroy = 0;
    pthread_mutex_lock(&task->ref_mutex);
    task->ref_count--;
    if (task->ref_count <= 0) {
        should_destroy = 1;
    }
    pthread_mutex_unlock(&task->ref_mutex);
    
    if (should_destroy) {
        task_destroy(task);
    }
}

// 超时检测线程函数
void* timeout_monitor_thread(void* arg) {
    Task* task = (Task*)arg;
    if (!task) return NULL;
    
    // 增加引用计数,防止任务在执行期间被释放
    task_ref(task);
    
    long start_time = task->start_time;
    long timeout = task->timeout_ms;
    struct timespec ts;
    ts.tv_sec = 0;
    ts.tv_nsec = 10 * 1000 * 1000;  // 10ms
    
    // 等待超时或任务完成
    while (1) {  
        nanosleep(&ts, NULL);
        
        pthread_mutex_lock(&task->status_mutex);
        TaskStatus status = task->status;
        pthread_mutex_unlock(&task->status_mutex);
        
        // 如果任务已完成或取消,退出
        if (status == TASK_COMPLETED || status == TASK_CANCELLED) {
            break;
        }
        
        // 检查是否超时
        long current_time = get_current_time_ms();
        if (current_time - start_time > timeout) {
            pthread_mutex_lock(&task->status_mutex);
            if (task->status == TASK_RUNNING) {
                task->status = TASK_TIMEOUT;
                
                // 发送超时信号给任务线程
                if (task->thread_id != 0) {
                    pthread_kill(task->thread_id, TIMEOUT_SIGNAL);
                }
            }
            pthread_mutex_unlock(&task->status_mutex);
            break;
        }
    }
    
    // 减少引用计数
    task_unref(task);
    return NULL;
}

// 创建新任务
Task* task_create(void (*func)(void*), void* arg, long delay_ms, long timeout_ms) {
    Task* task = malloc(sizeof(Task));
    if (!task) return NULL;
    
    memset(task, 0, sizeof(Task));
    task->func = func;
    task->arg = arg;
    task->delay_ms = delay_ms;
    task->timeout_ms = timeout_ms;
    task->exec_time = get_current_time_ms() + delay_ms;
    task->status = TASK_PENDING;
    task->next = NULL;
    task->thread_id = 0;
    task->start_time = 0;
    task->ref_count = 1;  // 初始引用计数为1
    
    pthread_mutex_init(&task->status_mutex, NULL);
    pthread_mutex_init(&task->ref_mutex, NULL);
    
    return task;
}

// 销毁任务
void task_destroy(Task* task) {
    if (!task) return;
    
    // 等待线程结束（如果还在运行）
    if (task->thread_id != 0) {
        // 不要在这里调用pthread_cancel,让线程自然结束
        // 或者使用更优雅的方式通知线程退出
    }
    
    pthread_mutex_destroy(&task->status_mutex);
    pthread_mutex_destroy(&task->ref_mutex);
    
    // 注意：这里不释放arg,因为arg由调用者管理
    free(task);
}

// 任务执行函数（运行在独立线程）
void* task_thread(void* arg) {
    Task* task = (Task*)arg;
    if (!task) return NULL;
    
    // 记录开始时间
    task->start_time = get_current_time_ms();
    
    // 启动超时监控线程
    pthread_t timeout_thread = 0;
    if (task->timeout_ms > 0) {
        if (pthread_create(&timeout_thread, NULL, timeout_monitor_thread, task) != 0) {
            timeout_thread = 0;
        }
    }
    
    // 执行任务函数
    if (task->func && task->arg) {
        task->func(task->arg);
    }
    
    // 更新任务状态
    pthread_mutex_lock(&task->status_mutex);
    if (task->status == TASK_RUNNING) {
        task->status = TASK_COMPLETED;
    }
    pthread_mutex_unlock(&task->status_mutex);
    
    // 等待超时线程结束（如果存在）
    if (timeout_thread != 0) {
        pthread_join(timeout_thread, NULL);
    }
    
    // 线程结束前减少引用计数
    task_unref(task);

    pthread_mutex_lock(&g_run_lock);
    if (g_run_count > 0) g_run_count--;
    pthread_mutex_unlock(&g_run_lock);

    return NULL;
}

// 调度线程函数 - 关键修复
void* scheduler_thread(void* arg) {
    TaskQueue* queue = (TaskQueue*)arg;
    if (!queue) return NULL;
    
    while (1) {
        pthread_mutex_lock(&queue->mutex);
        
        // 等待条件：有可执行任务且队列未暂停/取消
        while ((!queue->head || queue->head->exec_time > get_current_time_ms() || 
               queue->paused) && !queue->cancelled) {
            if (queue->head && !queue->paused) {
                // 计算等待时间
                long wait_ms = queue->head->exec_time - get_current_time_ms();
                if (wait_ms > 0) {
                    struct timespec ts;
                    clock_gettime(CLOCK_REALTIME, &ts);
                    ts.tv_sec += wait_ms / 1000;
                    ts.tv_nsec += (wait_ms % 1000) * 1000000;
                    if (ts.tv_nsec >= 1000000000) {
                        ts.tv_sec++;
                        ts.tv_nsec -= 1000000000;
                    }
                    pthread_cond_timedwait(&queue->cond, &queue->mutex, &ts);
                } else {
                    // 任务已过期,立即执行
                    break;
                }
            } else {
                pthread_cond_wait(&queue->cond, &queue->mutex);
            }
        }
        
        // 检查取消状态
        if (queue->cancelled) {
            pthread_mutex_unlock(&queue->mutex);
            pthread_exit(NULL);
        }
        
        // 检查暂停状态
        if (queue->paused) {
            pthread_cond_wait(&queue->cond, &queue->mutex);
            pthread_mutex_unlock(&queue->mutex);
            continue;
        }
        
        // 取出任务
        Task* task = queue->head;
        if (!task) {
            pthread_mutex_unlock(&queue->mutex);
            continue;
        }
        
        // 检查任务状态
        pthread_mutex_lock(&task->status_mutex);
        if (task->status != TASK_PENDING) {
            pthread_mutex_unlock(&task->status_mutex);
            queue->head = task->next;
            if (queue->count > 0) queue->count--;
            pthread_mutex_unlock(&queue->mutex);
            
            // 减少引用计数（从队列中移除）
            task_unref(task);
            continue;
        }
        
        // 更新状态并移动链表
        task->status = TASK_RUNNING;
        queue->head = task->next;
        if (queue->count > 0) queue->count--;
        pthread_mutex_unlock(&task->status_mutex);
        
        // 增加引用计数,因为线程将使用它
        task_ref(task);
        
        pthread_mutex_unlock(&queue->mutex);  // 提前释放队列锁
        
        // 创建独立线程执行任务（先等并发数降下来，避免瞬间几十上百个线程同时压总线）
        pthread_mutex_lock(&g_run_lock);
        while (g_run_count >= TASK_MAX_CONCURRENT)
        {
            pthread_mutex_unlock(&g_run_lock);
            usleep(2000);
            pthread_mutex_lock(&g_run_lock);
        }
        g_run_count++;
        pthread_mutex_unlock(&g_run_lock);

        pthread_t thread_id;
        int ret = pthread_create(&thread_id, NULL, task_thread, task);
        if (ret == 0) {
            task->thread_id = thread_id;
            // 分离线程（自动回收资源）
            pthread_detach(thread_id);
        } else {
            // 创建线程失败,标记任务为取消
            pthread_mutex_lock(&g_run_lock);
            g_run_count--;
            pthread_mutex_unlock(&g_run_lock);

            pthread_mutex_lock(&task->status_mutex);
            task->status = TASK_CANCELLED;
            pthread_mutex_unlock(&task->status_mutex);
            
            // 创建失败,减少引用计数
            task_unref(task);
        }
        
        // 减少原始引用计数（任务已从队列移除）
        task_unref(task);
    }
    
    return NULL;
}

// 初始化任务队列
void task_queue_init(TaskQueue* queue) {
    if (!queue) return;
    
    memset(queue, 0, sizeof(TaskQueue));
    queue->head = NULL;
    queue->paused = false;
    queue->cancelled = false;
    queue->pause_time = 0;
    queue->pause_duration = 0;
    pthread_mutex_init(&queue->mutex, NULL);
    pthread_cond_init(&queue->cond, NULL);
    
    // 创建调度线程
    pthread_create(&queue->scheduler_thread, NULL, scheduler_thread, queue);
}

/* 同时执行的任务数（每个任务还会再起 1 个超时监控线程），
   用于限制并发线程总量，避免大量任务同时压 485 总线 */

// 添加任务到队列
int task_queue_add(TaskQueue* queue, void (*func)(void*), void* arg, long delay_ms, long timeout_ms) {
    if (!queue || !func) return -1;
    
    Task* new_task = task_create(func, arg, delay_ms, timeout_ms);
    if (!new_task) return -1;
    
    pthread_mutex_lock(&queue->mutex);
    
    // 如果队列已取消,直接销毁任务
    if (queue->cancelled) {
        pthread_mutex_unlock(&queue->mutex);
        task_destroy(new_task);      /* 只释放 Task 壳，arg 归调用者 */
        return -1;
    }
    
    /* 限流：队列积压过深时丢弃新任务，避免某个调用点每拍投递任务把系统打爆 */
    if (queue->count >= TASK_QUEUE_MAX_DEPTH) {
        pthread_mutex_unlock(&queue->mutex);
        LOG(LOG_WARNING, "task queue full (depth %d), drop task", queue->count);
        task_destroy(new_task);      /* 只释放 Task 壳，arg 归调用者 */
        return -1;
    }

    // 根据队列暂停状态调整任务执行时间
    if (queue->paused) {
        new_task->exec_time += queue->pause_duration;
    } else {
        new_task->exec_time = get_current_time_ms() + delay_ms;
    }
    
    // 按执行时间排序插入链表
    Task** ptr = &queue->head;
    while (*ptr && (*ptr)->exec_time <= new_task->exec_time) {
        ptr = &(*ptr)->next;
    }
    new_task->next = *ptr;
    *ptr = new_task;
    queue->count++;
    
    // 增加引用计数（任务在队列中）
    task_ref(new_task);
    
    // 通知等待的工作线程有新任务加入
    pthread_cond_signal(&queue->cond);
    pthread_mutex_unlock(&queue->mutex);
    
    LOG(LOG_DEBUG, "Add task to queue");
    return 0;
}

/* 入队失败时用 arg_free 释放参数，避免丢弃即泄漏（复审 N5） */
int task_queue_add_ex(TaskQueue* queue, void (*func)(void*), void* arg,
                      long delay_ms, long timeout_ms, void (*arg_free)(void*))
{
    int ret = task_queue_add(queue, func, arg, delay_ms, timeout_ms);
    if (ret != 0 && arg_free != NULL && arg != NULL)
    {
        arg_free(arg);
    }
    return ret;
}

// 暂停任务队列
void task_queue_pause(TaskQueue* queue) {
    if (!queue) return;
    
    pthread_mutex_lock(&queue->mutex);
    if (!queue->paused) {
        queue->paused = true;
        queue->pause_time = get_current_time_ms();
    }
    pthread_mutex_unlock(&queue->mutex);
}

// 恢复任务队列
void task_queue_resume(TaskQueue* queue) {
    if (!queue) return;
    
    pthread_mutex_lock(&queue->mutex);
    if (queue->paused) {
        // 计算暂停持续时间并更新所有任务的执行时间
        long pause_end = get_current_time_ms();
        queue->pause_duration += pause_end - queue->pause_time;
        
        Task* task = queue->head;
        while (task) {
            task->exec_time += pause_end - queue->pause_time;
            task = task->next;
        }
        
        queue->paused = false;
        pthread_cond_broadcast(&queue->cond); // 唤醒所有等待线程
    }
    pthread_mutex_unlock(&queue->mutex);
}

// 取消所有任务
void task_queue_cancel(TaskQueue* queue) {
    if (!queue) return;
    
    pthread_mutex_lock(&queue->mutex);
    queue->cancelled = true;
    
    // 标记所有任务为取消状态
    Task* task = queue->head;
    while (task) {
        pthread_mutex_lock(&task->status_mutex);
        task->status = TASK_CANCELLED;
        pthread_mutex_unlock(&task->status_mutex);
        
        task = task->next;
    }
    
    // 清空任务链表,减少引用计数
    while (queue->head) {
        Task* temp = queue->head;
        queue->head = queue->head->next;
        task_unref(temp);
    }
    queue->count = 0;      /* 计数必须同步清零，否则后续入队会"假满" */
    
    pthread_cond_broadcast(&queue->cond); // 唤醒所有线程
    pthread_mutex_unlock(&queue->mutex);
}

// 销毁任务队列
void task_queue_destroy(TaskQueue* queue) {
    if (!queue) return;
    
    task_queue_cancel(queue);
    
    // 等待调度线程退出
    pthread_join(queue->scheduler_thread, NULL);
    
    pthread_mutex_destroy(&queue->mutex);
    pthread_cond_destroy(&queue->cond);
}

// 定期清理已完成或超时的任务
void cleanup_task_queue(TaskQueue* queue) {
    if (!queue) return;
    
    pthread_mutex_lock(&queue->mutex);
    
    Task** ptr = &queue->head;
    while (*ptr) {
        pthread_mutex_lock(&(*ptr)->status_mutex);
        TaskStatus status = (*ptr)->status;
        pthread_mutex_unlock(&(*ptr)->status_mutex);
        
        if (status == TASK_COMPLETED || status == TASK_TIMEOUT || status == TASK_CANCELLED) {
            Task* temp = *ptr;
            *ptr = (*ptr)->next;
            task_unref(temp);
            if (queue->count > 0) queue->count--;
        } else {
            ptr = &(*ptr)->next;
        }
    }
    
    pthread_mutex_unlock(&queue->mutex);
}