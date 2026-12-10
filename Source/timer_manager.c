#include "timer_manager.h"
#include "Common.h"
#include "log.h"
#include "task_queue.h"
TimerManager manager;

static inline uint64_t get_current_time() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec * 1000 + ts.tv_nsec / NS_PER_MS;
}

/* 哈希表操作 */
static void hash_insert(int key, int value) {
    int slot = key % 128;
    HashEntry* entry = malloc(sizeof(HashEntry));
    entry->key = key;
    entry->value = value;
    entry->next = manager.hash_table[slot];
    manager.hash_table[slot] = entry;
}

static int hash_get(int key) {
    int slot = key % 128;
    HashEntry* entry = manager.hash_table[slot];
    while (entry) {
        if (entry->key == key) return entry->value;
        entry = entry->next;
    }
    return -1;
}

static void hash_delete(int key) {
    int slot = key % 128;
    HashEntry** pp = &manager.hash_table[slot];
    while (*pp) {
        if ((*pp)->key == key) {
            HashEntry* to_free = *pp;
            *pp = to_free->next;
            free(to_free);
            return;
        }
        pp = &(*pp)->next;
    }
}

static void heap_swap(int a, int b) {
    // 先删除旧的哈希表条目
    hash_delete(manager.heap[a]->id);
    hash_delete(manager.heap[b]->id);
    
    // 交换堆中的定时器
    Timer* tmp = manager.heap[a];
    manager.heap[a] = manager.heap[b];
    manager.heap[b] = tmp;
    
    // 插入新的哈希表条目
    hash_insert(manager.heap[a]->id, a);
    hash_insert(manager.heap[b]->id, b);
}

static void heap_up(int index) {
    while (index > 0) {
        int parent = (index - 1) / 2;
        if (manager.heap[index]->expire >= manager.heap[parent]->expire)
            break;
        heap_swap(index, parent);
        index = parent;
    }
}

static void heap_down(int index) {
    int smallest = index;
    while (1) {
        int left = 2 * index + 1;
        int right = 2 * index + 2;

        if (left < manager.size && 
            manager.heap[left]->expire < manager.heap[smallest]->expire)
            smallest = left;
        
        if (right < manager.size && 
            manager.heap[right]->expire < manager.heap[smallest]->expire)
            smallest = right;
        
        if (smallest == index) break;
        
        heap_swap(index, smallest);
        index = smallest;
    }
}

/* 每轮定时器循环自增；独立喂狗线程用它判断调度线程是否卡死 */
volatile unsigned long g_timer_tick_count = 0;

/* ================== 执行通道（lane）：调度线程只派发 ==================
 * 定时器线程只做"到期判定 + 堆重排 + 把任务丢进通道队列"，绝不执行回调；
 * 业务回调在各自通道的工作线程里串行执行，因此：
 *   - 某个回调阻塞只会拖住它自己的通道，不影响其它定时器；
 *   - 调度线程和 manager.lock 不会被业务耗时占用，add/remove/pause 不再排队。
 */

static void free_timer_locked(Timer* timer)
{
    if (timer == NULL) return;
    if (timer->fd >= 0)
    {
        close(timer->fd);
        timer->fd = -1;
    }
    free(timer);
}

/* 归还一次引用（调用者必须持有 manager.lock）
 * 引用来源：堆/哈希 1 个；每次派发出的 job 再 +1，回调执行完归还。 */
static void timer_put_locked(Timer* timer)
{
    if (timer == NULL) return;
    timer->refcount--;
    if (timer->refcount <= 0)
    {
        free_timer_locked(timer);
    }
}

/* 把到期任务投递给所属通道（调用者必须持有 manager.lock） */
static bool lane_dispatch_locked(Timer* timer)
{
    TimerLaneRuntime* lane = &manager.lanes[timer->lane];
    TimerJob* job = malloc(sizeof(TimerJob));
    if (job == NULL)
    {
        manager.dispatch_failed++;
        return false;
    }

    job->cb    = timer->callback;
    job->arg   = timer->arg;
    job->owner = timer;
    job->next  = NULL;

    timer->in_flight = 1;
    timer->refcount++;   /* job 持有一份引用，防止回调执行期间 timer 被释放 */

    pthread_mutex_lock(&lane->lock);
    if (lane->tail) lane->tail->next = job;
    else            lane->head = job;
    lane->tail = job;
    pthread_cond_signal(&lane->cond);
    pthread_mutex_unlock(&lane->lock);
    return true;
}

/* 通道工作线程：串行执行本通道的回调 */
static void* lane_thread(void* arg)
{
    TimerLaneRuntime* lane = (TimerLaneRuntime*)arg;

    for (;;)
    {
        pthread_mutex_lock(&lane->lock);
        while (lane->head == NULL && lane->running)
        {
            pthread_cond_wait(&lane->cond, &lane->lock);
        }
        if (lane->head == NULL)
        {
            pthread_mutex_unlock(&lane->lock);
            break;
        }

        TimerJob* job = lane->head;
        lane->head = job->next;
        if (lane->head == NULL) lane->tail = NULL;
        pthread_mutex_unlock(&lane->lock);

        struct timespec t0, t1;
        clock_gettime(CLOCK_MONOTONIC, &t0);

        job->cb(job->arg);

        clock_gettime(CLOCK_MONOTONIC, &t1);
        long cb_ms = (long)(t1.tv_sec - t0.tv_sec) * 1000L +
                     (long)(t1.tv_nsec - t0.tv_nsec) / 1000000L;
        if (cb_ms >= 500)
        {
            LOG(LOG_WARNING, "timer callback lane=%d blocked %ld ms (only this lane is delayed)",
                (int)(lane - manager.lanes), cb_ms);
        }

        pthread_mutex_lock(&manager.lock);
        Timer* owner = job->owner;
        if (owner)
        {
            owner->in_flight = 0;
            timer_put_locked(owner);
        }
        pthread_mutex_unlock(&manager.lock);

        lane->executed++;
        free(job);
    }

    return NULL;
}

/* 摘除 index 处的定时器（先摘哈希再交换）。
 * 不能沿用 heap_swap()：它会把刚 hash_delete 掉的 id 又 hash_insert 回来，
 * 造成哈希表里残留指向已释放 Timer 的悬挂索引。 */
static void heap_remove_at(int index)
{
    if (index < 0 || index >= manager.size) return;

    Timer* removed = manager.heap[index];
    hash_delete(removed->id);

    int last = manager.size - 1;
    if (index != last)
    {
        Timer* moved = manager.heap[last];
        hash_delete(moved->id);              /* 先摘掉它指向旧下标 last 的条目 */
        manager.heap[index] = moved;
        hash_insert(moved->id, index);
    }
    manager.heap[last] = NULL;
    manager.size--;

    if (index < manager.size)
    {
        heap_down(index);
        heap_up(index);
    }
}

/* 暂停单个定时器 */
bool pause_timer(int timer_id) {
    pthread_mutex_lock(&manager.lock);
    
    int index = hash_get(timer_id);
    if (index == -1 || index >= manager.size) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "Pause failed: Timer %d not found", timer_id);
        return false;
    }

    Timer* timer = manager.heap[index];
    if (!timer->active || timer->id != timer_id) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "Pause failed: Timer %d not active or ID mismatch", timer_id);
        return false;
    }
    
    if (timer->paused) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_DEBUG, "Timer %d already paused", timer_id);
        return true;
    }
    
    // 停止定时器
    struct itimerspec its;
    memset(&its, 0, sizeof(struct itimerspec));
    timerfd_settime(timer->fd, 0, &its, NULL);
    
    // 计算剩余时间
    uint64_t current = get_current_time();
    if (current < timer->expire) {
        timer->remaining_pause = timer->expire - current;
    } else {
        timer->remaining_pause = 0; // 已经过期
    }
    
    timer->pause_start = current;
    timer->paused = true;
    
    LOG(LOG_DEBUG, "Timer %d paused with %lu ms remaining", 
        timer_id, timer->remaining_pause);
    
    pthread_mutex_unlock(&manager.lock);
    return true;
}

/* 恢复单个定时器 */
bool resume_timer(int timer_id) {
    pthread_mutex_lock(&manager.lock);
    
    int index = hash_get(timer_id);
    if (index == -1 || index >= manager.size) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "Resume failed: Timer %d not found", timer_id);
        return false;
    }

    Timer* timer = manager.heap[index];
    if (!timer->active || timer->id != timer_id) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "Resume failed: Timer %d not active or ID mismatch", timer_id);
        return false;
    }
    
    if (!timer->paused) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_DEBUG, "Timer %d not paused", timer_id);
        return true;
    }
    
    uint64_t current = get_current_time();
    uint64_t pause_duration = current - timer->pause_start;
    
    LOG(LOG_DEBUG, "Resuming timer %d (paused for %lu ms)", timer_id, pause_duration);
    
    if (timer->remaining_pause > 0) {
        // 设置新的到期时间
        timer->expire = current + timer->remaining_pause;
        
        // 重新设置定时器
        struct itimerspec its;
        memset(&its, 0, sizeof(struct itimerspec));
        uint64_t remaining = timer->remaining_pause;
        
        its.it_value.tv_sec = remaining / 1000;
        its.it_value.tv_nsec = (remaining % 1000) * NS_PER_MS;
        
        // 如果是重复定时器,设置间隔
        if (timer->type != TIMER_ONCE) {
            its.it_interval.tv_sec = timer->interval / 1000;
            its.it_interval.tv_nsec = (timer->interval % 1000) * NS_PER_MS;
        }
        
        timerfd_settime(timer->fd, 0, &its, NULL);
        
        LOG(LOG_DEBUG, "Timer %d resumed with %lu ms remaining", 
            timer_id, timer->remaining_pause);
    } else if (timer->remaining_pause == 0) {
        // 已经过期的定时器,立即触发
        timer->expire = current;
        
        struct itimerspec its;
        memset(&its, 0, sizeof(struct itimerspec));
        its.it_value.tv_sec = 0;
        its.it_value.tv_nsec = 1; // 1纳秒,尽可能立即触发
        timerfd_settime(timer->fd, 0, &its, NULL);
        
        LOG(LOG_DEBUG, "Timer %d expired during pause, triggering immediately", timer_id);
    }
    
    /* 到期时间变了：按它当前的真实下标原地重排即可。
       原来的"救出堆尾再插回"会留下重复的哈希条目、并破坏堆结构（复审 C6）。 */
    if (index >= 0 && index < manager.size && manager.heap[index] == timer)
    {
        heap_up(index);
        heap_down(index);
    }
    
    timer->paused = false;
    timer->remaining_pause = 0;
    timer->pause_start = 0;
    
    pthread_mutex_unlock(&manager.lock);
    return true;
}

/* 定时器核心逻辑：index 为该 timer 在堆中的下标（重启时用真实下标重排，
   原实现固定用 manager.size-1，定时器不在堆尾时排序会错） */
static bool timer_reschedule(Timer* timer, int index) {
    bool need_remove = false;

    if (index < 0 || index >= manager.size || manager.heap[index] != timer)
    {
        int idx = hash_get(timer->id);
        index = (idx >= 0 && idx < manager.size) ? idx : -1;
    }

    if (timer->type == TIMER_REPEAT) {
        timer->expire += timer->interval;
        if (index >= 0) { heap_up(index); heap_down(index); }
    } else if (timer->type == TIMER_MULTI_SHOT) {
        if (--timer->remaining > 0) {
            timer->expire += timer->interval;
            if (index >= 0) { heap_up(index); heap_down(index); }
        } else {
            need_remove = true;
        }
    }
    return need_remove;
}

static void* timer_thread(void* arg) {
    struct epoll_event events[MAX_EVENTS];
    
    while (1) {
        /* 1 秒超时：即使当前没有任何定时器，调度循环也会醒来一次，
           让 g_timer_tick_count 持续增长；否则启动阶段（还没注册定时器）
           会被独立喂狗线程误判为"timer 线程卡死" */
        int n = epoll_wait(manager.epoll_fd, events, MAX_EVENTS, 1000);
        if (n < 0) {
            if (errno == EINTR) continue;
            perror("epoll_wait");
            break;
        }

        /* 心跳计数：独立喂狗线程据此判断本线程是否被某个回调卡住 */
        g_timer_tick_count++;
        
        int i = 0;
        for (i = 0; i < n; i++) {
            /* epoll 事件里只保存 id，不保存裸指针：Timer 可能已被其他线程 remove_timer
               释放，用 id 在锁内重新查表，查不到说明已摘除，直接跳过（消除 data.ptr UAF）。 */
            int event_timer_id = (int)events[i].data.u64;
            uint64_t exp;

            pthread_mutex_lock(&manager.lock);

            int event_index = hash_get(event_timer_id);
            if (event_index < 0 || event_index >= manager.size)
            {
                pthread_mutex_unlock(&manager.lock);
                continue;
            }

            Timer* timer = manager.heap[event_index];
            if (timer == NULL || timer->id != event_timer_id)
            {
                pthread_mutex_unlock(&manager.lock);
                continue;
            }

            if (timer->fd >= 0)
            {
                IGNORE_RESULT(read(timer->fd, &exp, sizeof(exp)));   /* 清空到期计数，失败不影响状态判断 */
            }

            // 检查定时器是否暂停
            if (timer->paused) {
                pthread_mutex_unlock(&manager.lock);
                continue;
            }
            
            if (!timer->active) {
                pthread_mutex_unlock(&manager.lock);
                continue;
            }

            /* === 只派发，不执行 === */
            if (timer->in_flight)
            {
                /* 上一拍的回调还没跑完：跳过本拍，避免同类任务堆积 */
                manager.lanes[timer->lane].skipped++;
            }
            else if (!lane_dispatch_locked(timer))
            {
                /* job 分配失败：本拍不重排、不摘除，下一拍重试。
                   否则一次性定时器的回调会被永久丢弃（见复审 C6）。 */
                manager.lanes[timer->lane].skipped++;
                pthread_mutex_unlock(&manager.lock);
                continue;
            }

            bool need_remove = false;
            struct itimerspec its;
            memset(&its, 0, sizeof(struct itimerspec));
            
            if (timer->type != TIMER_ONCE) {
                need_remove = timer_reschedule(timer, event_index);
                if (!need_remove && timer->type == TIMER_MULTI_SHOT) {
                    uint64_t interval_ms = timer->interval;
                    its.it_value.tv_sec = interval_ms / 1000;
                    its.it_value.tv_nsec = (interval_ms % 1000) * NS_PER_MS;
                    timerfd_settime(timer->fd, 0, &its, NULL);
                }
            } else {
                need_remove = true;
            }

            if (need_remove) {
                epoll_ctl(manager.epoll_fd, EPOLL_CTL_DEL, timer->fd, NULL);
                close(timer->fd);
                timer->fd = -1;

                /* 先按 id 求 index 再摘除：原实现先 hash_delete 再 hash_get 恒得 -1，
                   导致已释放的 Timer 永久留在堆里（堆 UAF 且 size 永不减小）。 */
                int index = hash_get(timer->id);
                if (index >= 0 && index < manager.size && manager.heap[index] == timer) {
                    heap_remove_at(index);
                } else {
                    hash_delete(timer->id);
                }
                /* 归还"堆"这一份引用；若回调正在执行，job 还持有一份，最后由 job 释放 */
                timer_put_locked(timer);
            }
            pthread_mutex_unlock(&manager.lock);
        }
    }
    return NULL;
}

/* 公共接口 */
void timer_init() {
    manager.capacity = INITIAL_CAPACITY;
    manager.size = 0;
    manager.next_id = 1;
    manager.dispatch_failed = 0;
    manager.heap = malloc(manager.capacity * sizeof(Timer*));
    memset(manager.hash_table, 0, sizeof(manager.hash_table));
    pthread_mutex_init(&manager.lock, NULL);
    manager.epoll_fd = epoll_create1(0);

    /* 每个执行通道一个工作线程：同通道串行、跨通道互不阻塞 */
    for (int i = 0; i < TIMER_LANE_MAX; i++)
    {
        TimerLaneRuntime* lane = &manager.lanes[i];
        memset(lane, 0, sizeof(*lane));
        pthread_mutex_init(&lane->lock, NULL);
        pthread_cond_init(&lane->cond, NULL);
        lane->running = true;
        if (pthread_create(&lane->thread, NULL, lane_thread, lane) != 0)
        {
            /* 该通道没有工作线程：标记不可用，add 时回退到 FAST */
            LOG(LOG_ERROR, "timer lane %d thread create failed", i);
            lane->running = false;
        }
    }

    pthread_create(&manager.thread, NULL, timer_thread, NULL);
    LOG(LOG_DEBUG, "timer_init SUCCESS (%d lanes)", (int)TIMER_LANE_MAX);
}

int add_timer(uint64_t delay, uint64_t interval, TimerType type, int count, void (*cb)(void*), void* arg, int task_id) {
    /* 兼容老调用：默认走 FAST 通道 */
    return add_timer_lane(delay, interval, type, count, cb, arg, task_id, TIMER_LANE_FAST);
}

int add_timer_lane(uint64_t delay, uint64_t interval, TimerType type, int count,
                   void (*cb)(void*), void* arg, int task_id, TimerLane lane) {
    if (lane < 0 || lane >= TIMER_LANE_MAX)
    {
        lane = TIMER_LANE_FAST;
    }

    /* 目标通道线程创建失败时回退到 FAST；都没有工作线程就别假装创建成功 */
    if (!manager.lanes[lane].running)
    {
        if (manager.lanes[TIMER_LANE_FAST].running)
        {
            LOG(LOG_WARNING, "add_timer: lane %d unavailable, fallback to FAST", (int)lane);
            lane = TIMER_LANE_FAST;
        }
        else
        {
            LOG(LOG_ERROR, "add_timer: no usable timer lane, refuse");
            return -1;
        }
    }

    struct itimerspec its;
    int fd = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK);
    
    if (fd == -1) {
        LOG(LOG_DEBUG, "timerfd_create failed");
        return -1;
    }
    Timer* timer = malloc(sizeof(Timer));
    if (timer == NULL) {
        LOG(LOG_ERROR, "add_timer: malloc failed");
        close(fd);
        return -1;
    }
    timer->fd = fd;
    timer->type = type;
    timer->interval = interval;
    timer->remaining = count;
    timer->callback = cb;
    timer->arg = arg;
    timer->active = true;
    timer->task_id = task_id;
    timer->paused = false;
    timer->remaining_pause = 0;
    timer->pause_start = 0;
    timer->lane = (int)lane;
    timer->in_flight = 0;
    timer->refcount = 1;      /* 堆/哈希持有的一份引用 */
    
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    timer->expire = ts.tv_sec * 1000 + ts.tv_nsec / NS_PER_MS + delay;

    // 设置定时器
    uint64_t initial = delay;
    its.it_value.tv_sec = initial / 1000;
    its.it_value.tv_nsec = (initial % 1000) * NS_PER_MS;
    its.it_interval.tv_sec = interval / 1000;
    its.it_interval.tv_nsec = (interval % 1000) * NS_PER_MS;
    timerfd_settime(fd, 0, &its, NULL);

    /* id 分配与 epoll 注册必须放在锁内：
       并发 add 时 next_id++ 会竞争拿到重复 id，且 event.data 里的 id
       必须与堆/哈希里的对象一致，否则 remove 会摘错定时器（复审 C6）。 */
    pthread_mutex_lock(&manager.lock);
    timer->id = manager.next_id++;

    struct epoll_event ev;
    ev.events = EPOLLIN;
    ev.data.u64 = (uint64_t)timer->id;      /* 只存 id，不存裸指针，避免 remove 并发释放后 UAF */
    if (epoll_ctl(manager.epoll_fd, EPOLL_CTL_ADD, fd, &ev) != 0)
    {
        LOG(LOG_ERROR, "add_timer: epoll_ctl(ADD) failed (fd=%d)", fd);
        pthread_mutex_unlock(&manager.lock);
        close(fd);
        free(timer);
        return -1;
    }

    // 添加到堆
    if (manager.size >= manager.capacity) {
        manager.capacity *= 2;
        manager.heap = realloc(manager.heap, manager.capacity * sizeof(Timer*));
    }
    manager.heap[manager.size] = timer;
    hash_insert(timer->id, manager.size);
    manager.size++;
    heap_up(manager.size - 1);
    pthread_mutex_unlock(&manager.lock);
    LOG(LOG_DEBUG, "timer %d add SUCCESS (Task: %d)", timer->id, task_id);
    return timer->id;
}

bool remove_timer(int timer_id) {
    pthread_mutex_lock(&manager.lock);
    
    // 获取当前索引（需确保哈希表最新）
    int index = hash_get(timer_id);
    if (index == -1 || index >= manager.size) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "timer %d remove FAILED, index ERROR", timer_id);
        return false;
    }

    Timer* timer = manager.heap[index];
    if (!timer->active || timer->id != timer_id) {
        pthread_mutex_unlock(&manager.lock);
        LOG(LOG_ERROR, "timer %d remove FAILED, timer id ERROR", timer_id);
        return false;
    }

    // 标记并清理定时器
    timer->active = false;
    epoll_ctl(manager.epoll_fd, EPOLL_CTL_DEL, timer->fd, NULL);
    close(timer->fd);
    timer->fd = -1;

    /* 先摘哈希再交换：heap_swap 会把刚删掉的 id 重新 hash_insert 回来，
       留下指向已释放 Timer 的悬挂索引。 */
    heap_remove_at(index);
    
    /* 归还堆引用；若回调正在 lane 里执行，job 还持有一份，等它跑完再释放 */
    timer_put_locked(timer);
    pthread_mutex_unlock(&manager.lock);
    LOG(LOG_DEBUG, "timer %d remove SUCCESS", timer_id);
    return true;
}

void remove_all_timers_for_task(int task_id) {
    pthread_mutex_lock(&manager.lock);
    LOG(LOG_DEBUG, "Removing all timers for task: %d", task_id);
    
    // 遍历堆中的所有定时器
    int i = 0;
    for (i = manager.size - 1; i >= 0; i--) {
        Timer* timer = manager.heap[i];
        if (timer->task_id == task_id) {
            int removed_id = timer->id;      /* 释放之后不能再读 timer->id */

            // 标记并清理定时器
            timer->active = false;
            epoll_ctl(manager.epoll_fd, EPOLL_CTL_DEL, timer->fd, NULL);
            close(timer->fd);
            timer->fd = -1;

            heap_remove_at(i);
            
            timer_put_locked(timer);
            LOG(LOG_DEBUG, "Removed timer %d for task %d", removed_id, task_id);
            i = manager.size; // 重新开始遍历,因为堆结构已改变
        }
    }
    
    pthread_mutex_unlock(&manager.lock);
}

void timer_cleanup() {
    pthread_mutex_lock(&manager.lock);
    int i = 0;
    for (i = 0; i < manager.size; i++) {
        close(manager.heap[i]->fd);
        free(manager.heap[i]);
    }
    free(manager.heap);
    for (i = 0; i < 128; i++) {
        HashEntry* entry = manager.hash_table[i];
        while (entry) {
            HashEntry* next = entry->next;
            free(entry);
            entry = next;
        }
    }
    pthread_mutex_unlock(&manager.lock);
}



// 检查超时定时器是否已过期
bool timeout_expired(TimeoutTimer* timer) {
    if (timer == NULL) {
        LOG(LOG_ERROR, "Invalid timeout timer pointer");
        return false;
    }
    
    // 如果已经标记为过期,直接返回
    MEMORY_BARRIER();
    if (timer->expired) {
        return true;
    }
    
    // 检查是否超时
    uint64_t current_time = get_current_time_ms();
    uint64_t elapsed = current_time - timer->start_time;
    
    if (elapsed >= timer->timeout_ms) {
        MEMORY_BARRIER();
        timer->expired = true;
        MEMORY_BARRIER();
        LOG(LOG_DEBUG, "Timeout timer expired after %lu ms", elapsed);
        return true;
    }
    
    return false;
}



// 启动超时定时器
TimeoutTimer start_timeout_timer(uint64_t timeout_ms) {
    TimeoutTimer timer;
    timer.timer_id = -1; // 不再使用内部定时器
    timer.start_time = get_current_time_ms();
    timer.timeout_ms = timeout_ms;
    MEMORY_BARRIER();
    timer.expired = false;
    MEMORY_BARRIER();
    
    LOG(LOG_DEBUG, "Started timeout timer with %lu ms timeout", timeout_ms);
    return timer;
}



// 取消超时定时器
void cancel_timeout_timer(TimeoutTimer* timer) {
    if (timer == NULL) {
        LOG(LOG_ERROR, "Invalid timeout timer pointer");
        return;
    }
    
    MEMORY_BARRIER();
    timer->expired = true;
    MEMORY_BARRIER();
    LOG(LOG_DEBUG, "Cancelled timeout timer");
}


bool pause_timeout_timer(TimeoutTimer* timer) {
    if (timer == NULL) {
        LOG(LOG_ERROR, "Invalid timer pointer for pause");
        return false;
    }
    
    if (timer->expired) {
        LOG(LOG_WARNING, "Cannot pause expired timer");
        return false;
    }
    
    return pause_timer(timer->timer_id);
}

bool resume_timeout_timer(TimeoutTimer* timer) {
    if (timer == NULL) {
        LOG(LOG_ERROR, "Invalid timer pointer for resume");
        return false;
    }
    
    if (timer->expired) {
        LOG(LOG_WARNING, "Cannot resume expired timer");
        return false;
    }
    
    return resume_timer(timer->timer_id);
}