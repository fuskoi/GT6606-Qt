#include "Delta_Motor.h"
#include "CRC.h"
#include "log.h"
#include "UartProcess.h"
#include "SL651_2014.h"
#include "WebSeriver.h"
#include "Relay.h"
#include "timer_manager.h"
#include "task_queue.h"
#include "Encoder.h"
#include "UM982.h"
#include "dacai.h"
DETLA_DATA_FLAG g_stDeltaDataFlag;
DETLA_DI_STATUS g_stDetlaDiStatus_car;
DETLA_DI_STATUS g_stDetlaDiStatus_fish;
int32_t g_i32PUU_Value = 0;
MOTOR_READ_MANAGER g_stMotorReadManager = {
    .s_lastReadTime = 0,
    .s_requestSendTime = 0,
    .s_retryCount = 0,
    .s_SendCount = 0,
    .stMotorReadState = STATE_MOTOR_READ_IDLE
};
MOTOR_ERROR_CODE g_stMotorErrorCode = {0,0};

// 垂直电机转速（正：下降,负：上升）
static int32_t g_i32FishMotorRpm = 0;
pthread_mutex_t g_fishMotorRpmMutex = PTHREAD_MUTEX_INITIALIZER;

// 水平电机转速（正：前进,负：后退,0：静止）
static int32_t g_i32CarMotorRpm = 0;
pthread_mutex_t g_carMotorRpmMutex = PTHREAD_MUTEX_INITIALIZER;

/* ==================== 电机 RS485 发送队列 ====================
 * 台达驱动器发送队列（car / fish）。
 * 可同口（靠从站地址区分）或分口（tyls.conf_drive 配 DC_MOTOR + DC_MOTOR_FISH）。
 * 分口后按串口各自做帧间隔，两路互不拖慢；同口仍串行保证 485 半双工安全。
 * 解决原实现直接 write() 的问题：
 *   1) 多线程同时写同一串口导致帧交错/粘连；
 *   2) 半双工缺帧间隔丢应答；
 *   3) 高频调速中间帧占满总线饿死状态轮询。
 */

#define MOTOR_TX_QUEUE_LEN      32      /* 队列深度 */
#define MOTOR_TX_FRAME_MAX      16      /* 单帧最大字节（写寄存器帧 15，读帧 8） */
#define MOTOR_TX_GAP_MS         10      /* 帧间隔：485 转向 + 从站处理 */
#define MOTOR_TX_READ_BACKLOG   4       /* 读命令最多积压条数，超过直接丢（下个周期会再发） */
/* 读请求最长等待：超过这个时间就强制插队，防止走航时控制帧把状态读取饿死
   （水平位置/限位就靠这些读命令更新） */
#define MOTOR_TX_LOW_MAX_WAIT_MS 150
/* 完全相同的速度帧在这个时间内不重复占用总线；超过则重发一次，
   避免偶发丢帧导致速度没生效 */
#define MOTOR_TX_SPEED_RESEND_MS 1000

#define MOTOR_TX_PRIO_HIGH      0       /* 使能/速度/停止/参数写入 */
#define MOTOR_TX_PRIO_LOW       1       /* 状态读取 */

typedef struct {
    uint8_t  data[MOTOR_TX_FRAME_MAX];
    uint16_t len;
    uint8_t  prio;
    uint8_t  coalesce;      /* 1: 同从站+同寄存器的待发帧直接覆盖 */
    uint32_t enqueue_ms;    /* 入队时刻，用于低优先级防饿死 */
    int      uart_index;    /* 发往哪路 485（分口后水平/铅鱼可不同） */
} MOTOR_TX_ITEM;

/* 按从站地址选串口：配置了 DC_MOTOR_FISH 时铅鱼走独立口 */
static int MotorUartIndexBySlave(uint8_t slave)
{
    if (g_stDevicelist.DC_Motor_fish >= 0
        && g_stDevicelist.DC_Motor_fish < MAX_UART_NUM
        && g_stDevicelist.UartList[g_stDevicelist.DC_Motor_fish].staticUartType == DC_MOTOR_TYPE
        && slave == g_stDeviceAddr.u8Motor_Drive_fish) {
        return g_stDevicelist.DC_Motor_fish;
    }
    if (g_stDevicelist.DC_Motor >= 0 && g_stDevicelist.DC_Motor < MAX_UART_NUM)
        return g_stDevicelist.DC_Motor;
    return -1;
}

static int MotorUartIndexBySeri(int MotorSeri)
{
    uint8_t slave = (MotorSeri == MOTOR_FISH)
                        ? g_stDeviceAddr.u8Motor_Drive_fish
                        : g_stDeviceAddr.u8Motor_Drive_car;
    return MotorUartIndexBySlave(slave);
}

/* 最近一次成功发出的速度帧，用于抑制"同一个速度反复下发" */
#define MOTOR_TX_LAST_MAX       6
typedef struct {
    uint8_t  used;
    uint8_t  slave;
    uint16_t reg;
    uint16_t len;
    uint8_t  frame[MOTOR_TX_FRAME_MAX];
    uint32_t sent_ms;
} MOTOR_TX_LAST_SENT;

static MOTOR_TX_ITEM   s_txq[MOTOR_TX_QUEUE_LEN];
static int             s_txq_count     = 0;
static int             s_txq_low_count = 0;
static MOTOR_TX_LAST_SENT s_last_sent[MOTOR_TX_LAST_MAX];
static pthread_mutex_t s_txq_lock      = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  s_txq_cond      = PTHREAD_COND_INITIALIZER;
static pthread_t       s_txq_tid;
static bool            s_txq_started   = false;

static volatile unsigned long s_tx_queued    = 0;   /* 入队帧数 */
static volatile unsigned long s_tx_coalesced = 0;   /* 被合并掉的旧速度帧 */
static volatile unsigned long s_tx_suppressed= 0;   /* 与上次相同而抑制的速度帧 */
static volatile unsigned long s_tx_dropped   = 0;   /* 队列满/读积压被丢弃 */
static volatile unsigned long s_tx_failed    = 0;   /* 串口写失败 */

/* 是否为"可合并/可抑制"的控制帧：只针对速度寄存器（功能码 0x10）。
   注意：不能把"使能/失能"也算进来——使能切换是安全相关动作，每次都必须真的发出去
   并等待应答，否则会出现"失能应答超时"的误报。 */
static bool MotorTx_FrameIsSpeedWrite(const uint8_t *d, uint16_t len)
{
    if (len != sizeof(DETLA_MODBUS_FRAME) || d[1] != WRITE_MUL_REG_CODE) return false;
    uint16_t reg = (uint16_t)((d[2] << 8) | d[3]);   /* 帧里寄存器是高字节在前 */
    return (reg == SET_SPEED_1 || reg == SET_SPEED_2 || reg == SET_SPEED_3);
}

/* 记录最近成功发出的速度帧（调用者不需持锁） */
static void MotorTx_RecordSent(const MOTOR_TX_ITEM *it)
{
    if (!MotorTx_FrameIsSpeedWrite(it->data, it->len)) return;

    uint16_t reg = (uint16_t)((it->data[2] << 8) | it->data[3]);

    pthread_mutex_lock(&s_txq_lock);
    int slot = -1, free_slot = -1;
    for (int i = 0; i < MOTOR_TX_LAST_MAX; i++)
    {
        if (!s_last_sent[i].used) { if (free_slot < 0) free_slot = i; continue; }
        if (s_last_sent[i].slave == it->data[0] && s_last_sent[i].reg == reg) { slot = i; break; }
    }
    if (slot < 0) slot = (free_slot >= 0) ? free_slot : 0;

    s_last_sent[slot].used    = 1;
    s_last_sent[slot].slave   = it->data[0];
    s_last_sent[slot].reg     = reg;
    s_last_sent[slot].len     = it->len;
    s_last_sent[slot].sent_ms = getCurrentTimeMs();
    memcpy(s_last_sent[slot].frame, it->data, it->len);
    pthread_mutex_unlock(&s_txq_lock);
}

static void *MotorTx_Thread(void *arg);

static bool s_txq_ok = false;   /* 发送线程是否可用（失败时退化为直写） */

static void MotorTx_EnsureStarted(void)
{
    static pthread_mutex_t start_lock = PTHREAD_MUTEX_INITIALIZER;

    if (s_txq_started) return;

    pthread_mutex_lock(&start_lock);
    if (!s_txq_started)
    {
        if (pthread_create(&s_txq_tid, NULL, MotorTx_Thread, NULL) == 0)
        {
            pthread_detach(s_txq_tid);
            s_txq_started = true;
            s_txq_ok      = true;
            LOG(LOG_DEBUG, "motor tx queue thread started");
        }
        else
        {
            LOG(LOG_ERROR, "motor tx queue thread create failed");
        }
    }
    pthread_mutex_unlock(&start_lock);
}

static void MotorTx_Enqueue(const uint8_t *data, uint16_t len, uint8_t prio, uint8_t coalesce)
{
    if (data == NULL || len == 0 || len > MOTOR_TX_FRAME_MAX) return;

    MotorTx_EnsureStarted();

    int uartIndex = MotorUartIndexBySlave(data[0]);
    if (!s_txq_ok)
    {
        /* 发送线程创建失败：退化为直写，保证使能/停止这类控制帧还能出去 */
        int fd = (uartIndex >= 0) ? g_stDevicelist.UartList[uartIndex].i32fd : -1;
        if (fd > 0 && write(fd, data, len) == (ssize_t)len)
        {
            s_tx_queued++;
        }
        else
        {
            s_tx_failed++;
            LOG(LOG_WARNING, "motor tx direct write failed (thread unavailable)");
        }
        usleep(MOTOR_TX_GAP_MS * 1000);
        return;
    }

    pthread_mutex_lock(&s_txq_lock);

    /* 速度帧合并：同一从站、同一功能码/寄存器，只保留最新一帧 */
    if (coalesce)
    {
        for (int i = 0; i < s_txq_count; i++)
        {
            if (s_txq[i].coalesce &&
                s_txq[i].len == len &&
                s_txq[i].data[0] == data[0] &&      /* 从站地址 */
                s_txq[i].data[1] == data[1] &&      /* 功能码   */
                s_txq[i].data[2] == data[2] &&      /* 寄存器高 */
                s_txq[i].data[3] == data[3])        /* 寄存器低 */
            {
                memcpy(s_txq[i].data, data, len);
                s_txq[i].uart_index = uartIndex;
                s_tx_coalesced++;
                pthread_mutex_unlock(&s_txq_lock);
                return;
            }
        }

        /* 队列里没有待发的同寄存器帧时，再和"最近一次已发出的帧"比：
           完全相同则 1 秒内不再重复占用总线。走航状态机每 20ms 调一次速度，
           速度不变时这些帧全是冗余，抑制掉才能把总线让给状态读取。 */
        uint16_t reg = (uint16_t)((data[2] << 8) | data[3]);
        for (int i = 0; i < MOTOR_TX_LAST_MAX; i++)
        {
            if (s_last_sent[i].used &&
                s_last_sent[i].slave == data[0] &&
                s_last_sent[i].reg == reg &&
                s_last_sent[i].len == len &&
                memcmp(s_last_sent[i].frame, data, len) == 0 &&
                (uint32_t)(getCurrentTimeMs() - s_last_sent[i].sent_ms) < MOTOR_TX_SPEED_RESEND_MS)
            {
                s_tx_suppressed++;
                pthread_mutex_unlock(&s_txq_lock);
                return;
            }
        }
    }
    else if (prio == MOTOR_TX_PRIO_LOW && s_txq_low_count >= MOTOR_TX_READ_BACKLOG)
    {
        /* 读命令积压过多：本轮丢弃，下个轮询周期会再发，避免把控制帧挤掉 */
        s_tx_dropped++;
        pthread_mutex_unlock(&s_txq_lock);
        return;
    }

    if (s_txq_count >= MOTOR_TX_QUEUE_LEN)
    {
        /* 队列满：高优先级控制帧（使能/停止/参数）不能被低优先级的读帧挤掉，
           先淘汰一条待发的读帧；没有读帧可淘汰才丢弃本帧。 */
        int victim = -1;
        if (prio == MOTOR_TX_PRIO_HIGH)
        {
            for (int i = 0; i < s_txq_count; i++)
            {
                if (s_txq[i].prio == MOTOR_TX_PRIO_LOW) { victim = i; break; }
            }
        }

        if (victim < 0)
        {
            s_tx_dropped++;
            pthread_mutex_unlock(&s_txq_lock);
            LOG(LOG_WARNING, "motor tx queue full, drop frame (slave=%u prio=%u)",
                data[0], prio);
            return;
        }

        /* 淘汰读帧后腾出位置，后面按正常流程追加 */
        for (int i = victim; i < s_txq_count - 1; i++) s_txq[i] = s_txq[i + 1];
        s_txq_count--;
        s_txq_low_count--;
        s_tx_dropped++;
    }

    memcpy(s_txq[s_txq_count].data, data, len);
    s_txq[s_txq_count].len      = len;
    s_txq[s_txq_count].prio     = prio;
    s_txq[s_txq_count].coalesce = coalesce;
    s_txq[s_txq_count].enqueue_ms = getCurrentTimeMs();
    s_txq[s_txq_count].uart_index = uartIndex;
    s_txq_count++;
    if (prio == MOTOR_TX_PRIO_LOW) s_txq_low_count++;
    s_tx_queued++;

    pthread_cond_signal(&s_txq_cond);
    pthread_mutex_unlock(&s_txq_lock);
}

/* 取一帧：低优先级读请求等太久就强制插队（防饿死），否则高优先级先出、同级 FIFO */
static void MotorTx_Pop(MOTOR_TX_ITEM *out)
{
    pthread_mutex_lock(&s_txq_lock);
    while (s_txq_count == 0)
    {
        pthread_cond_wait(&s_txq_cond, &s_txq_lock);
    }

    uint32_t now = getCurrentTimeMs();
    int idx = -1;

    /* 1) 读请求已等待超时 → 本次必须发它，保证水平位置/限位能持续更新 */
    for (int i = 0; i < s_txq_count; i++)
    {
        if (s_txq[i].prio == MOTOR_TX_PRIO_LOW &&
            (uint32_t)(now - s_txq[i].enqueue_ms) >= MOTOR_TX_LOW_MAX_WAIT_MS)
        {
            idx = i;
            break;
        }
    }

    /* 2) 否则按优先级：高优先级先出，同级 FIFO */
    if (idx < 0)
    {
        idx = 0;
        for (int i = 1; i < s_txq_count; i++)
        {
            if (s_txq[i].prio < s_txq[idx].prio) idx = i;
        }
    }

    *out = s_txq[idx];
    for (int i = idx; i < s_txq_count - 1; i++)
    {
        s_txq[i] = s_txq[i + 1];
    }
    s_txq_count--;
    if (out->prio == MOTOR_TX_PRIO_LOW) s_txq_low_count--;

    pthread_mutex_unlock(&s_txq_lock);
}

static void *MotorTx_Thread(void *arg)
{
    (void)arg;
    MOTOR_TX_ITEM item;
    /* 分口后每路 485 独立间隔；同口仍串行 */
    static uint64_t s_last_tx_ms[MAX_UART_NUM];

    LOG(LOG_DEBUG, "motor tx thread running (gap=%dms, depth=%d)", MOTOR_TX_GAP_MS, MOTOR_TX_QUEUE_LEN);

    for (;;)
    {
        MotorTx_Pop(&item);

        int uidx = item.uart_index;
        if (uidx < 0 || uidx >= MAX_UART_NUM)
            uidx = g_stDevicelist.DC_Motor;
        if (uidx >= 0 && uidx < MAX_UART_NUM && s_last_tx_ms[uidx] != 0) {
            uint64_t elapsed = getCurrentTimeMs() - s_last_tx_ms[uidx];
            if (elapsed < MOTOR_TX_GAP_MS)
                usleep((MOTOR_TX_GAP_MS - (uint32_t)elapsed) * 1000);
        }
        int fd = (uidx >= 0 && uidx < MAX_UART_NUM)
                     ? g_stDevicelist.UartList[uidx].i32fd
                     : -1;
        if (fd > 0)
        {
            ssize_t ret = write(fd, item.data, item.len);
            if (ret != (ssize_t)item.len)
            {
                s_tx_failed++;
                LOG(LOG_WARNING, "motor tx write failed: ret=%d len=%u errno=%d",
                    (int)ret, item.len, errno);
            }
            else
            {
                MotorTx_RecordSent(&item);
            }
            if (uidx >= 0 && uidx < MAX_UART_NUM)
                s_last_tx_ms[uidx] = getCurrentTimeMs();
        }

        /* 每 60 秒输出一次"本周期"统计（差值，不是累计值），便于判断总线负载 */
        {
            static uint64_t s_tx_last_stat = 0;
            static unsigned long s_last_queued = 0, s_last_coalesced = 0;
            static unsigned long s_last_suppressed = 0, s_last_dropped = 0, s_last_failed = 0;

            uint64_t now = getCurrentTimeMs();
            if (s_tx_last_stat == 0) s_tx_last_stat = now;

            if (now - s_tx_last_stat >= 60000)
            {
                /* 只在本周期有流量或有异常时打印，空闲时不再刷日志 */
                if (s_tx_queued != s_last_queued || s_tx_dropped != s_last_dropped ||
                    s_tx_failed != s_last_failed)
                {
                    LOG(LOG_DEBUG,
                        "motor tx stats(60s): queued=%lu coalesced=%lu suppressed=%lu dropped=%lu failed=%lu pending=%d total=%lu",
                        s_tx_queued    - s_last_queued,
                        s_tx_coalesced - s_last_coalesced,
                        s_tx_suppressed- s_last_suppressed,
                        s_tx_dropped   - s_last_dropped,
                        s_tx_failed    - s_last_failed,
                        s_txq_count,
                        s_tx_queued);
                }

                s_last_queued     = s_tx_queued;
                s_last_coalesced  = s_tx_coalesced;
                s_last_suppressed = s_tx_suppressed;
                s_last_dropped    = s_tx_dropped;
                s_last_failed     = s_tx_failed;
                s_tx_last_stat    = now;
            }
        }
    }

    return NULL;
}



/**
 * @brief 获取数据更新时间
 */
void GetMotorDataUpdateTime(uint32_t *di_time, uint32_t *position_time)
{
    pthread_mutex_lock(&g_stMotorReadManager.data_buffer.buffer_mutex);
    if (di_time) *di_time = g_stMotorReadManager.data_buffer.di_update_time;
    if (position_time) *position_time = g_stMotorReadManager.data_buffer.position_update_time;
    pthread_mutex_unlock(&g_stMotorReadManager.data_buffer.buffer_mutex);
}






void SendDataToDetlaMotor_Prio(uint8_t *pdata, uint16_t datalen, uint8_t prio, uint8_t coalesce)
{
    MotorTx_Enqueue(pdata, datalen, prio, coalesce);
}

void SendDataToDetlaMotor(uint8_t * pdata,uint16_t datalen)
{
    /* 兼容老接口：默认高优先级、不合并 */
    MotorTx_Enqueue(pdata, datalen, MOTOR_TX_PRIO_HIGH, 0);
}
void Detla_write_mulReg(uint8_t MotorSeri,uint16_t u16StartRegAddr ,int16_t reg1Data,int16_t reg2Data)
{
    uint8_t motorAddr = 0;
    motorAddr = (MotorSeri == MOTOR_CAR)?g_stDeviceAddr.u8Motor_Drive_car:g_stDeviceAddr.u8Motor_Drive_fish;
    DETLA_MODBUS_FRAME stFrame;
    memset(&stFrame,0,sizeof(DETLA_MODBUS_FRAME));
    stFrame.u8Addr = motorAddr;
    stFrame.u8Funccode = WRITE_MUL_REG_CODE;
    stFrame.u16RegAddr =u16StartRegAddr;
    stFrame.u16RegAddr = swap_u16(stFrame.u16RegAddr);
    stFrame.u16RegCount = 2;
    stFrame.u16RegCount = swap_u16(stFrame.u16RegCount);
    stFrame.u8DataByte = 4;
    stFrame.i16Reg1Data = swap_i16( reg1Data);
    //LOG(LOG_DEBUG,"reg1Data is %04x",( reg1Data));
    stFrame.i16Reg2Data = swap_i16( reg2Data);  
    stFrame.u16CRC = CRC16_Modbus((uint8_t *)&stFrame,sizeof(DETLA_MODBUS_FRAME) - 2);
    stFrame.u16CRC = swap_u16(stFrame.u16CRC);
    //LOG(LOG_DEBUG,"Detla_write_mulReg,StartRegAddr is %04x, data is:",stFrame.u16RegAddr);
    //LOG_ARRAY(LOG_DEBUG,(uint8_t *)&stFrame,sizeof(DETLA_MODBUS_FRAME),"%02x");

    /* 只对速度帧做合并/抑制；使能帧每次都真实下发（安全动作不能丢） */
    uint8_t is_speed = (u16StartRegAddr == SET_SPEED_1 ||
                        u16StartRegAddr == SET_SPEED_2 ||
                        u16StartRegAddr == SET_SPEED_3) ? 1 : 0;

    MotorTx_Enqueue((const uint8_t *)&stFrame, sizeof(DETLA_MODBUS_FRAME),
                    MOTOR_TX_PRIO_HIGH, is_speed);
}


/**
 * @brief 设置指定序号电机的启用或禁用状态
 *        根据传入的电机序号获取对应的电机地址,依据启用状态设置寄存器数据,
 *        构建 Modbus 帧并计算 CRC 校验值,最后将数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param enableState 电机的启用或禁用状态,根据该参数设置电机的寄存器数据。
 */
void SetMotorEnable(uint8_t MotorSeri ,  bool enableState)
{
    uint16_t reg1Data = enableState;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,SET_MOTOR_ENABLE,reg1Data,reg2Data); 
}

/**
 * @brief 设置指定电机的速度
 *        根据传入的电机序号获取对应的电机地址,依据速度序号选择对应的寄存器地址,
 *        构建 Modbus 帧并计算 CRC 校验值,最后将速度数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param spdSeri 速度序号,用于从预定义的寄存器地址数组中选择对应的寄存器地址。
 * @param speed 要设置的电机速度,该值将被写入选定的寄存器。
 */
void SetMotorSpeed(uint8_t MotorSeri , uint8_t spdSeri,int32_t speed)
{
    //02  10  01  12  00  02  04  D8  F0  FF  FF  4A  8D  -10000
    //02  10  01  12  00  02  04  d8  f0  ff  ff  4a  8d
    static uint16_t aSpeedSeri[] = {SET_SPEED_1,SET_SPEED_2,SET_SPEED_3}; 
    LOG(LOG_INFO,"SetMotorSpeed,SPEED IS %08x",speed);
    //ffffec78
    int16_t reg1Data = speed & 0xffff ;
    int16_t reg2Data = (speed >> 16) & 0xffff;
    Detla_write_mulReg(MotorSeri,aSpeedSeri[spdSeri],reg1Data,reg2Data); 

}

/**
 * @brief 设置指定电机的加速时间
 *        根据传入的电机序号获取对应的电机地址,构建 Modbus 帧,将加速时间数据写入指定寄存器,
 *        计算 CRC 校验值后将数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param time_ms 要设置的加速时间,单位为毫秒,该值将被写入电机的加速时间寄存器。
 */
void SetSpeedUpTime(uint8_t MotorSeri , uint16_t time_ms)
{ 
    uint16_t reg1Data = time_ms;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,SET_SPEEDUP_TIME,reg1Data,reg2Data); 
}

/**
 * @brief 设置指定电机的减速时间
 *        根据传入的电机序号获取对应的电机地址,构建 Modbus 帧,将减速时间数据写入指定寄存器,
 *        计算 CRC 校验值后将数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param time_ms 要设置的减速时间,单位为毫秒,该值将被写入电机的减速时间寄存器。
 */
void SetSpeedDownTime(uint8_t MotorSeri, uint16_t time_ms)
{
    uint16_t reg1Data = time_ms;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,SET_SPEEDDOWN_TIME,reg1Data,reg2Data);
}


/**
 * @brief 设置指定电机的回生电阻值
 *        根据传入的电机序号获取对应的电机地址,构建 Modbus 帧,将电阻值数据写入指定寄存器,
 *        计算 CRC 校验值后将数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param resistor 要设置的电阻值,单位为欧姆,该值将被写入电机的电阻寄存器。
 */
void SetMotorResistor(uint8_t MotorSeri, uint16_t resistor)
{
    uint16_t reg1Data = resistor;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,SET_RESISTOR_VALUE,reg1Data,reg2Data);
}

void SetMotorStatus1_function(uint8_t MotorSeri, uint16_t function)
{ 
    uint16_t reg1Data = function;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,STATUS_1_FUNCTION,reg1Data,reg2Data);
}


void SetThripleCheckOff(uint8_t MotorSeri)
{
    uint16_t reg1Data =THRIPLE_CHECK_OFF;
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,SET_THRIPLE_CHECK_OFF,reg1Data,reg2Data);
}   


// 修改 GetMotorDIStatusCmd 函数
void GetMotorDIStatusCmd(uint8_t MotorSeri)
{
    uint8_t motorAddr = (MotorSeri == MOTOR_CAR) ? g_stDeviceAddr.u8Motor_Drive_car : g_stDeviceAddr.u8Motor_Drive_fish;
    
    MODBUS_FRAME stFrame;
    stFrame.u8SlaveAddr = motorAddr;
    stFrame.u8FunctionCode = MODBUS_READ_CODE;
    stFrame.u16StartAddr = STATUS_1_FUNCTION;
    stFrame.u16StartAddr = swap_u16(stFrame.u16StartAddr);
    stFrame.u16data = 0x0002;
    stFrame.u16data = swap_u16(stFrame.u16data);
    stFrame.u16CRC = CRC16_Modbus((uint8_t *)&stFrame, sizeof(MODBUS_FRAME) - 2);
    stFrame.u16CRC = swap_u16(stFrame.u16CRC);
    
    /* 不要清空接收 FIFO：它可能正在收上一条请求（小车/铅鱼交替轮询）的应答，
       清空会把有效应答一起丢掉。发送统一由发送队列按帧间隔发出。 */
    
    SendDataToDetlaMotor_Prio((uint8_t *)&stFrame, sizeof(MODBUS_FRAME), 1, 0);
    
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
    g_stDeltaDataFlag.u8ReadDIFlag = 1;
    g_stMotorReadManager.s_lastRequestReg = STATUS_1_FUNCTION;
    g_stMotorReadManager.s_requestSendTime = getCurrentTimeMs();
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
}

// 修改 GetMotorPositionCmd 函数  
void GetMotorPositionCmd(uint8_t MotorSeri)
{
    uint8_t motorAddr = (MotorSeri == MOTOR_CAR) ? g_stDeviceAddr.u8Motor_Drive_car : g_stDeviceAddr.u8Motor_Drive_fish;
    
    MODBUS_FRAME stFrame;
    stFrame.u8SlaveAddr = motorAddr;
    stFrame.u8FunctionCode = MODBUS_READ_CODE;
    stFrame.u16StartAddr = READ_POSITION;
    stFrame.u16StartAddr = swap_u16(stFrame.u16StartAddr);
    stFrame.u16data = 0x0002;
    stFrame.u16data = swap_u16(stFrame.u16data);
    stFrame.u16CRC = CRC16_Modbus((uint8_t *)&stFrame, sizeof(MODBUS_FRAME) - 2);
    stFrame.u16CRC = swap_u16(stFrame.u16CRC);
    
    /* 不要清空接收 FIFO：它可能正在收上一条请求（小车/铅鱼交替轮询）的应答，
       清空会把有效应答一起丢掉。发送统一由发送队列按帧间隔发出。 */
    
    SendDataToDetlaMotor_Prio((uint8_t *)&stFrame, sizeof(MODBUS_FRAME), 1, 0);
    
    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
    g_stDeltaDataFlag.u8ReadPUUFlag = 1;
    g_stMotorReadManager.s_lastRequestReg = READ_POSITION;
    g_stMotorReadManager.s_requestSendTime = getCurrentTimeMs();
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
}

/**
 * @brief 设置指定电机的速度值使能状态
 *        根据传入的电机序号获取对应的电机地址,构建 Modbus 帧,将电阻值数据写入指定寄存器,
 *        计算 CRC 校验值后将数据发送给 Delta 电机。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param spdSeri 速度值寄存器序号。
 * @param enableState 速度值使能状态,true 表示使能,false 表示失能。
 */
void SetSpd_enable(uint8_t MotorSeri, uint8_t spdSeri, bool enableState)
{

    uint16_t reg1Data = 0;
    if(spdSeri == 0)
    {
        reg1Data = enableState ? SPD0_ON : SPD0_OFF;
    }
    else if(spdSeri == 1)
    {
        reg1Data = enableState? SPD1_ON : SPD1_OFF;
    }
    
    uint16_t reg2Data = 0;
    Detla_write_mulReg(MotorSeri,STATUS_1_FUNCTION,reg1Data,reg2Data);

}

/**
 * @brief 重置电机编码器
 * @param MotorSeri 电机序列号,用于标识特定的电机
 * @return 无返回值
 * 
 * 该函数通过写入特定寄存器来重置电机编码器,包括：
 * 1. 释放写保护
 * 2. 设置编码器类型为绝对编码器
 * 3. 清零编码器计数
 */
void ResetMotorEncoder(uint8_t MotorSeri)
{
    uint16_t reg1Data = 0;
    uint16_t reg2Data = 0;
    
    // 释放写保护,允许对寄存器进行写操作
    reg1Data = RELEASE_WRITE_PROTECT;
    Detla_write_mulReg(MotorSeri,SPECIAL_PARAM,reg1Data,reg2Data);
    mSleep(50);
    
    // 设置编码器类型为绝对编码器
    reg1Data = INCREMENTAL_ENCODER;
    Detla_write_mulReg(MotorSeri,ENCODER_TYPE_SET,reg1Data,reg2Data);
    mSleep(50);
    
    // 清零编码器计数
    reg1Data = 1;
    Detla_write_mulReg(MotorSeri,CLEAR_ENCODER_COUNT,reg1Data,reg2Data);
}



/**
 * @brief 选择指定电机的内部速度
 *        根据传入的电机序号和速度序号,调用 SetSpd_enable 函数设置电机的速度值使能状态,
 *        实现选择不同的内部速度。
 * 
 * @param MotorSeri 电机序号,用于区分不同的电机,通过该参数选择对应的电机地址。
 * @param spdSeri 速度序号,用于选择不同的内部速度。
 */
void ChooseSPD(uint8_t MotorSeri, uint8_t spdSeri)
{
    switch (spdSeri)
    {
    case SPEED_1:       //选择内部速度1
        SetSpd_enable(MotorSeri,0,true);
        SetSpd_enable(MotorSeri,1,false);
        break;
    case SPEED_2:       //选择内部速度2
        SetSpd_enable(MotorSeri,0,false);
        SetSpd_enable(MotorSeri,1,true);
        break;
    case SPEED_3:       //选择内部速度3 
        SetSpd_enable(MotorSeri,0,true);
        SetSpd_enable(MotorSeri,1,true);
        break;
    
    default:            //其他情况选择内部速度1
        SetSpd_enable(MotorSeri,0,true);
        SetSpd_enable(MotorSeri,1,false);
        break;
    } 
}




/**
 * @brief 初始化电机
 *        调用 SetMotorSpeed 函数设置电机的默认速度,
 *        调用 SetSpeedUpTime 和 SetSpeedDownTime 函数设置电机的速度上升和下降时间,
 *        调用 SetMotorResistor 函数设置电机的回生电阻值,
 *        调用 ChooseSPD 函数选择电机的内部速度。
 */
void Motor_Init(void)
{ 
    //SetMotorSpeed(g_stDeviceAddr.u8Motor_Drive_car,SPEED_1,DEFAULT_SPEED_1);    //默认电机速度1,1000转
    //SetMotorSpeed(g_stDeviceAddr.u8Motor_Drive_fish,SPEED_1,DEFAULT_SPEED_1);   //默认电机速度1,1000转

    SetSpeedUpTime(MOTOR_CAR,DEFAULT_SPEED_UP_TIME);
    SetSpeedUpTime(MOTOR_FISH,DEFAULT_SPEED_DOWN_TIME);
    SetSpeedDownTime(MOTOR_CAR,DEFAULT_SPEED_UP_TIME);
    SetSpeedDownTime(MOTOR_FISH,DEFAULT_SPEED_DOWN_TIME);


    SetMotorResistor(MOTOR_CAR,DEFAULT_RESISTOR_VALUE);
    SetMotorResistor(MOTOR_FISH,DEFAULT_RESISTOR_VALUE);

    SetMotorStatus1_function (MOTOR_CAR,FUNCTION_DI_STATUS);     //设置小车状态1缓冲器的功能为读取DI状态

    ChooseSPD(MOTOR_CAR,SPEED_1);
    ChooseSPD(MOTOR_FISH,SPEED_1);
    //SetThripleCheckOff(MOTOR_FISH);


}

/**
 * @brief 控制指定 Delta 电机进行移动操作
 *        先设置电机的速度,随后等待 50 毫秒,最后启用该电机。
 * 
 * @param MotorSeri 电机序号,用于指定要操作的电机。
 * @param speedSeri 速度序号,用于选择速度设置对应的寄存器。
 * @param speedValue 速度值,实际设置的速度大小。
 * @param Direction 运动方向,用于与速度值相乘确定最终的速度参数。
 */
void Detla_motor_Move(uint8_t MotorSeri,uint8_t speedSeri,int16_t speedValue,int8_t Direction)
{
    if(g_workmode == FIND_ORIGINAL_MODE) 
    {
        speedValue = (int16_t)speedValue  / 2;
    }
    else if(g_workmode == MEASURE_MODE)
    {
        speedValue = (int16_t)speedValue;
    }
    int sendCount = 0;
    /* 应答标志按电机区分：两台驱动器共用一条总线 */
    g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] = 0;
    g_stDeltaDataFlag.u8SetSpeedFlag[MotorSeri]  = 0;
    SetMotorSpeed(MotorSeri,speedSeri,speedValue * Direction);

    mSleep(50);
    SetMotorEnable(MotorSeri,ENABLE);
    mSleep(100);
    while(sendCount < 3)
    {
        if(g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] == 1 &&
           g_stDeltaDataFlag.u8SetSpeedFlag[MotorSeri]  == 1)
        {
            g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] = 0;
            g_stDeltaDataFlag.u8SetSpeedFlag[MotorSeri]  = 0;
            break;
        }
        mSleep(20);
        SetMotorSpeed(MotorSeri,speedSeri,speedValue * Direction);
        mSleep(20);
        SetMotorEnable(MotorSeri,ENABLE);
        mSleep(20);
        sendCount ++;

    }

    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
    
    // if(MotorSeri == MOTOR_CAR)
    // {
    //     //g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_RUNNING_STATE;
    //     g_stUpCommandGroup.stBasicState.u16HoriCarSpeed = (uint16_t)( CAR_RPM_SPEED * abs(speedValue)   / 10);
        
    // }  
    // else if(MotorSeri == MOTOR_FISH)
    // {
    //     //g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_RUNNING_STATE;
    //     g_stUpCommandGroup.stBasicState.u16VeriUpSpeed = (uint16_t)(FISH_RPM_SPEED * abs(speedValue)  /10);

    //}
    g_stDeltaDataFlag.u8SendCmdFlag = 1;
    g_stDeltaDataFlag.u64LastSendTime = getCurrentTimeMs();
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
}

void Detla_motor_SetSpeed(uint8_t MotorSeri,uint8_t speedSeri,int16_t speedValue,int8_t Direction)
{
    if(g_workmode == FIND_ORIGINAL_MODE) 
    {
        speedValue = (int16_t)speedValue  / 2;
    }
    else if(g_workmode == MEASURE_MODE)
    {
        speedValue = (int16_t)speedValue;
    }
    
    // 只发送速度指令，不发送使能指令
    SetMotorSpeed(MotorSeri, speedSeri, speedValue * Direction);
}



/**
 * @brief 停止指定 Delta 电机的运动
 *        先设置电机的速度为 0,随后等待 50 毫秒,最后禁用该电机。
 * 
 * @param MotorSeri 电机序号,用于指定要操作的电机。
 */
/* 停止流程参数：靠驱动器回传转速判断是否停稳，不再无条件等满 2 秒 */
#define MOTOR_STOP_RPM_EPS        50      /* 转速低于该值认为已停稳 */
#define MOTOR_STOP_CONFIRM_MS     500     /* 失能应答确认超时（上电初期驱动器应答偏慢） */
#define MOTOR_STOP_MAX_RETRY      2       /* 失能最多重发次数 */

void Detla_motor_Stop(uint8_t MotorSeri,uint8_t speedSeri)
{
    const uint32_t t_start = getCurrentTimeMs();
    int      attempt;
    int32_t  rpm = 0;

    g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] = 0;
    g_stDeltaDataFlag.u8SetSpeedFlag[MotorSeri]  = 0;

    /* 1) 先下发 0 速（经发送队列，高优先级、可合并） */
    SetMotorSpeed(MotorSeri, speedSeri, 0);

    /* 2) 等减速：用驱动器回传的实时转速判断，停稳立即继续；
          转速反馈没更新（读状态被挤掉）时最多等 DEFAULT_SPEED_DOWN_TIME 兜底。 */
    while ((uint32_t)(getCurrentTimeMs() - t_start) < (uint32_t)DEFAULT_SPEED_DOWN_TIME)
    {
        rpm = (MotorSeri == MOTOR_CAR) ? GetCarMotorRpm() : GetFishMotorRpm();
        if (abs((int)rpm) <= MOTOR_STOP_RPM_EPS)
        {
            break;
        }
        mSleep(20);
    }

    /* 3) 失能：按应答确认，最多重发 MOTOR_STOP_MAX_RETRY 次。
          上电初期驱动器可能还没准备好接收，第一次没应答属于正常，
          重发一次即可；只有全部重发都失败才告警。 */
    bool acked = false;

    for (attempt = 0; attempt < MOTOR_STOP_MAX_RETRY; attempt++)
    {
        uint32_t t_send = getCurrentTimeMs();

        g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] = 0;
        SetMotorEnable(MotorSeri, DISABLE);

        while ((uint32_t)(getCurrentTimeMs() - t_send) < MOTOR_STOP_CONFIRM_MS)
        {
            if (g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] == 1) break;
            mSleep(10);
        }

        if (g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] == 1)
        {
            acked = true;
            break;
        }

        LOG(LOG_DEBUG, "Detla_motor_Stop: motor %d disable ack timeout, retry %d/%d",
            MotorSeri, attempt + 1, MOTOR_STOP_MAX_RETRY);
    }

    if (!acked)
    {
        LOG(LOG_WARNING, "Detla_motor_Stop: motor %d 失能未收到应答(已重发 %d 次)",
            MotorSeri, MOTOR_STOP_MAX_RETRY);
    }

    pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);
    if(MotorSeri == MOTOR_CAR)
    {
        g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_STOP_STATE;
        g_stUpCommandGroup.stBasicState.u16HoriCarSpeed  = 0;
    }  
    else if(MotorSeri == MOTOR_FISH)
    {
        g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_STOP_STATE;
        g_stUpCommandGroup.stBasicState.u16VeriUpSpeed = 0;

    }
    g_stDeltaDataFlag.u8SendCmdFlag = 1;
    g_stDeltaDataFlag.u64LastSendTime = getCurrentTimeMs();
    pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex);

    LOG(LOG_DEBUG, "Detla_motor_Stop: motor %d done in %lu ms (rpm=%d)",
        MotorSeri, (unsigned long)(getCurrentTimeMs() - t_start), rpm);
}
void Delta_motor_Stop_task(void * arg)
{ 
    if (arg == NULL) 
    {
        return;
    }
    
    DETLA_MOTOR_TASK_ARG * pstArg = (DETLA_MOTOR_TASK_ARG *)arg;
    Detla_motor_Stop(pstArg->MotorSeri, pstArg->speedSeri);
    int16_t breakSeri;
    breakSeri = pstArg->MotorSeri;
    Relay_MotorBreak(breakSeri);
    free(pstArg);
}

/**
 * @brief 异步停止电机
 *
 * Detla_motor_Stop() 内部有 mSleep(DEFAULT_SPEED_DOWN_TIME=2000) 以及最多 3 轮重发，
 * 单个电机最坏要 2~9 秒。如果从 20ms 状态机的定时器回调里直接调用，会把整个 timer 线程
 * （以及喂狗定时器）一起卡住，超过 14 秒看门狗超时就会整机复位。
 * 这里改成把"减速等待 + 断电 + 抱闸"丢给任务队列线程执行，回调立即返回。
 */
void Detla_motor_Stop_Async(uint8_t MotorSeri, uint8_t speedSeri)
{
    DETLA_MOTOR_TASK_ARG *pArg = (DETLA_MOTOR_TASK_ARG *)malloc(sizeof(DETLA_MOTOR_TASK_ARG));
    if (pArg == NULL)
    {
        Detla_motor_Stop(MotorSeri, speedSeri);   /* 兜底：内存不足时同步停，保证能停住 */
        return;
    }

    memset(pArg, 0, sizeof(DETLA_MOTOR_TASK_ARG));
    pArg->MotorSeri = MotorSeri;
    pArg->speedSeri = speedSeri;

    if (task_queue_add(&g_stUartDataTool[g_stDevicelist.DC_Motor].taskQueue,
                       Delta_motor_Stop_task, pArg, 0, 60 * 1000) != 0)
    {
        /* 入队失败（队列满/已取消）：不能把停机任务丢掉 —— 直接同步执行。
           Delta_motor_Stop_task 内部会 free(pArg)，这里不再重复释放。 */
        LOG(LOG_WARNING, "motor stop task queue rejected, stop synchronously (motor=%u)", MotorSeri);
        Delta_motor_Stop_task(pArg);
    }
}


DETLA_DI_STATUS Detla_DI_statusProc(uint8_t StatusData)
{
	DETLA_DI_STATUS stStatus;
    memset(&stStatus,0,sizeof(DETLA_DI_STATUS));
    memcpy(&stStatus,&StatusData,sizeof(DETLA_DI_STATUS));
    //LOG(LOG_DEBUG, "DI _1 status is %d",stStatus.u8DI_1_STATUS);
    return  stStatus;
}


int MotorRecDataProc(KFIFO_ID pData)
{

    const uint8_t diffRpm = 50;
    uint8_t tempbuff[2048] = {0};
    uint32_t u32fifolen = kfifo_len(pData);

    if (u32fifolen >= 512) {
        LOG(LOG_ERROR, "fifo len %d is out of range (max is %d)", u32fifolen, 512);
        kfifo_clear(pData);
        return ERROR; 
    }

    if (u32fifolen < 5) {
        return ERROR; 
    }

    // uint8_t DeviceType = uartFindDeviceType(pData, g_stDeviceAddr.u8Motor_Drive_car, MODBUS_READ_CODE, 
    //                                        g_stDeviceAddr.u8Motor_Drive_fish, MODBUS_READ_CODE);
    kfifo_head stHead;
    stHead.u8Head1_1 = g_stDeviceAddr.u8Motor_Drive_car;
    stHead.u8Head1_2 = MODBUS_READ_CODE;
    stHead.u8Head2_1 = g_stDeviceAddr.u8Motor_Drive_fish;
    stHead.u8Head2_2 = MODBUS_READ_CODE;
    stHead.u8Head3_1 = g_stDeviceAddr.u8Motor_Drive_car;
    stHead.u8Head3_2 = WRITE_MUL_REG_CODE;
    stHead.u8Head4_1 = g_stDeviceAddr.u8Motor_Drive_fish;
    stHead.u8Head4_2 = WRITE_MUL_REG_CODE;
    uint8_t DeviceType = uartFindMultiDevice(pData,stHead);

    if (DeviceType == 0) 
    {
        return ERROR;
    }

    switch (DeviceType)    
    {
        case 1: //  处理读取水平电机数据
        {
            if (kfifo_preview(pData, tempbuff, 4) == 0) 
            {
                LOG(LOG_ERROR, "Failed to preview data from FIFO");
                return ERROR;
            }
           
            uint8_t recframelen = tempbuff[2] + 5;
            if (recframelen > u32fifolen) 
            {
                /* 帧还没收全：直接返回等下一次，不能 clear，否则会把下一条应答丢掉。
                   真正的异常（长度字节乱码导致 >512）由入口的 512 上限兜底。 */
                return ERROR;
            }

            kfifo_get(pData, tempbuff, recframelen);
            //LOG_ARRAY(LOG_DEBUG, tempbuff,recframelen, "%02x");
            uint16_t crc = CRC16_Modbus(tempbuff, recframelen - 2);
            crc = swap_u16(crc);
            uint16_t crc_rec;
            memcpy(&crc_rec, tempbuff + recframelen - 2, 2);
            //LOG(LOG_INFO, "CRC GENERARE %04x, REC%04x", crc, crc_rec);
            if (crc != crc_rec) 
            {
                //LOG(LOG_ERROR, "detla motor CRC error");
                return ERROR;
            }
            g_stDetlaDiStatus_car = Detla_DI_statusProc(tempbuff[4]);
            g_stDIStatusFlag.u8Original_flag = g_stDetlaDiStatus_car.u8DI_7_STATUS;
            g_stDIStatusFlag.u8Car_Emergency_flag = g_stDetlaDiStatus_car.u8DI_8_STATUS;    //获取驱动器返回的紧急停止信号
           //LOG(LOG_DEBUG, "g_stDIStatusFlag.u8Original_flag is %d",g_stDIStatusFlag.u8Original_flag);
            g_i32PUU_Value = (int32_t)((uint32_t)tempbuff[9] << 24 | (uint32_t)tempbuff[10] << 16 | (uint32_t)tempbuff[7] << 8 | (uint32_t)tempbuff[8]);
            float fCircleNum = (float)g_i32PUU_Value / PER_CIRCLE_PUU / 20;//20是减速比
            //float fCircleNum = (float)g_i32PUU_Value / PER_CIRCLE_PUU ;//20是减速比
            // 计算小车编码器圈数和总行程
            int32_t i32MotorRpm = (int32_t)((uint32_t)tempbuff[13] << 24 | (uint32_t)tempbuff[14] << 16 | (uint32_t)tempbuff[11] << 8 | (uint32_t)tempbuff[12]);
            //LOG(LOG_DEBUG, "MotorRpm:%d,PUU :%ld,CircleNum IS %f", i32MotorRpm,g_i32PUU_Value,fCircleNum);
            if(abs(i32MotorRpm) > diffRpm)
            {
                g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_RUNNING_STATE;
                g_stUpCommandGroup.stBasicState.u16HoriCarSpeed = (uint16_t)( CAR_RPM_SPEED * abs(i32MotorRpm)   / 10);
            }
            else
            {
                g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_STOP_STATE;
                g_stUpCommandGroup.stBasicState.u16HoriCarSpeed = 0;
            }
            // 保存水平电机转速（四川规约行进报告用：>0前进 <0后退 =0静止）
            pthread_mutex_lock(&g_carMotorRpmMutex);
            g_i32CarMotorRpm = i32MotorRpm;
            pthread_mutex_unlock(&g_carMotorRpmMutex);
            memcpy(&g_stMotorErrorCode.u16CarErrorCode, tempbuff + 17, 2);
            g_stMotorErrorCode.u16CarErrorCode = swap_u16(g_stMotorErrorCode.u16CarErrorCode);
            //LOG(LOG_DEBUG,"CAR ERROR CODE IS %04x,rpm is %d",g_stMotorErrorCode.u16CarErrorCode,i32MotorRpm);
            
            if(g_LocationType == ENCODER_LOCATION_MODE)         //编码器（驱动器内置编码器）定位模式行车位置计算模式
            {
                if(/* g_stDIStatusFlag.u8Original_flag == 1 || */ is_Motor_OriginalLimited())
                {
                    g_stDIStatusFlag.u8OriginalFlagCount ++;
                    if(g_stDIStatusFlag.u8OriginalFlagCount > 5)
                    {
                        g_stDIStatusFlag.u8OriginalFlagCount = 0;
                        g_stEncoderPara.fZeroPointSpace = g_fCarCircumference * fCircleNum;//更新零点位置
                        g_stEncoderPara.fCarLastPointSpace = 0;
                        LOG(LOG_DEBUG,"ZERO POINT SPACE IS %f,Car last position is %f",g_stEncoderPara.fZeroPointSpace,g_stEncoderPara.fCarLastPointSpace);
                        
                    }
                    
                }
                g_stEncoderPara.fCarTotalSpace = (fCircleNum * g_fCarCircumference) - g_stEncoderPara.fZeroPointSpace + g_stEncoderPara.fCarLastPointSpace;  //当前位置为编码器返回位置减掉找零的零点位置
            }
            
            //LOG(LOG_DEBUG,"PUU is %d,CAR TOTAL SPACE IS %f",g_i32PUU_Value,g_stEncoderPara.fCarTotalSpace);
            break;
        }
            
        case 2://处理读取垂直电机
            if (kfifo_preview(pData, tempbuff, 4) == 0) 
            {
                LOG(LOG_ERROR, "Failed to preview data from FIFO");
                return ERROR;
            }

            uint8_t recframelen = tempbuff[2] + 5;
            if (recframelen > u32fifolen) 
            {
                /* 帧还没收全：直接返回等下一次，不能 clear，否则会把下一条应答丢掉。
                   真正的异常（长度字节乱码导致 >512）由入口的 512 上限兜底。 */
                return ERROR;
            }

            kfifo_get(pData, tempbuff, recframelen);
            uint16_t crc = CRC16_Modbus(tempbuff, recframelen - 2);
            crc = swap_u16(crc);
            uint16_t crc_rec;
            memcpy(&crc_rec, tempbuff + recframelen - 2, 2);
            //LOG(LOG_INFO, "CRC GENERARE %04x, REC%04x", crc, crc_rec);
            if (crc != crc_rec) 
            {
                //LOG(LOG_ERROR, "detla motor CRC error");
                return ERROR;
            }


            //LOG(LOG_DEBUG, "Fish motor REC DATA");
            //LOG_ARRAY(LOG_DEBUG, tempbuff,recframelen, "%02x");
            g_stDetlaDiStatus_fish = Detla_DI_statusProc(tempbuff[4]);
            g_stDIStatusFlag.u8Top_limit_flag_drive = g_stDetlaDiStatus_fish.u8DI_6_STATUS; //获取驱动器返回的到顶限位
            g_stDIStatusFlag.u8Fish_Emergency_flag = g_stDetlaDiStatus_fish.u8DI_8_STATUS;  //获取驱动器返回的紧急限位
            int32_t i32MotorRpm = (int32_t)((uint32_t)tempbuff[13] << 24 | (uint32_t)tempbuff[14] << 16 | (uint32_t)tempbuff[11] << 8 | (uint32_t)tempbuff[12]);
            if(abs(i32MotorRpm) > diffRpm)
            {
                g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_RUNNING_STATE;
                g_stUpCommandGroup.stBasicState.u16VeriUpSpeed = (uint16_t)(FISH_RPM_SPEED * abs(i32MotorRpm)  /10);
            }
            else
            {
                g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_STOP_STATE;
                g_stUpCommandGroup.stBasicState.u16VeriUpSpeed = 0;
            }
             // 新增：保存垂直电机转速
            pthread_mutex_lock(&g_fishMotorRpmMutex);
            g_i32FishMotorRpm = i32MotorRpm;
            pthread_mutex_unlock(&g_fishMotorRpmMutex);
            memcpy(&g_stMotorErrorCode.u16FishErrorCode, tempbuff + 17, 2);
            g_stMotorErrorCode.u16FishErrorCode = swap_u16(g_stMotorErrorCode.u16FishErrorCode);
            
            //LOG(LOG_DEBUG,"FISH ERROR CODE IS %04x,rpm is %d",g_stMotorErrorCode.u16FishErrorCode,u32MotorRpm);
            
        break;

        case 3: //处理写入水平电机
        case 4://处理写入水平电机  02  10  01  12  00  02  crch crcl
        {
            
            kfifo_get(pData, tempbuff, 8);
            uint16_t regaddr = ((uint16_t)tempbuff[2] << 8 ) + tempbuff[3];
            /* DeviceType 3=水平电机写应答，4=垂直电机写应答：按电机分别置应答标志 */
            DetlaMultiWriteRecDeal(regaddr, (DeviceType == 3) ? MOTOR_CAR : MOTOR_FISH);

        }
        break;
        default:
            break;
    }

    
    
    //LOG(LOG_DEBUG, "Original_flag is:%d,Position PUU is : %d,Car total space is %.4f", g_stDIStatusFlag.u8Original_flag,g_i32PUU_Value,g_stEncoderPara.fCarTotalSpace);
    //LOG_ARRAY(LOG_DEBUG, tempbuff, recframelen, "%02x");
    return SUCCESS;
    
    // pthread_mutex_t *pMutex = &g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex;
    // if (pMutex == NULL) {
    //     LOG(LOG_ERROR, "Mutex pointer is NULL");
    //     return ERROR;
    // }
    
    // LOG(LOG_DEBUG,"Processing response for last requested register: 0x%04x", g_stMotorReadManager.s_lastRequestReg);
    
    // pthread_mutex_lock(pMutex);
    
    // // 根据最后一次请求的寄存器地址处理响应,确保数据不混乱
    // switch (g_stMotorReadManager.s_lastRequestReg) 
    // {
    //     case STATUS_1_FUNCTION:
    //         if (g_stDeltaDataFlag.u8ReadDIFlag == 1)
    //          {
    //             g_stDeltaDataFlag.u8ReadDIFlag = 0;  // 清除标志位
                
    //             // 解析DI状态数据
    //             g_stDetlaDiStatus_car = Detla_DI_statusProc(tempbuff[4]);
    //             g_stDIStatusFlag.u8Original_flag = g_stDetlaDiStatus_car.u8DI_7_STATUS;
                
    //             // 更新数据缓冲区
    //             pthread_mutex_lock(&g_stMotorReadManager.data_buffer.buffer_mutex);
    //             g_stMotorReadManager.data_buffer.di_status = g_stDetlaDiStatus_car;
    //             g_stMotorReadManager.data_buffer.di_update_time = getCurrentTimeMs();
    //             pthread_mutex_unlock(&g_stMotorReadManager.data_buffer.buffer_mutex);
                
    //             LOG(LOG_DEBUG, "DI status updated, Original_flag is:%d,data is ", g_stDIStatusFlag.u8Original_flag);
    //             LOG_ARRAY(LOG_DEBUG, tempbuff, recframelen, "%02x");
    //         }
    //         else 
    //         {
    //             LOG(LOG_WARNING, "Received DI status response but no request flag set");
    //         }
    //         break;
            
    //     case READ_POSITION:
    //         if (g_stDeltaDataFlag.u8ReadPUUFlag == 1) 
    //         {
    //             g_stDeltaDataFlag.u8ReadPUUFlag = 0;  // 清除标志位
                
    //             // 解析位置数据
    //             uint8_t puuBytes[4];
                
    //             // 按照正确顺序重新排列字节
    //             puuBytes[0] = tempbuff[5];  // 低位
    //             puuBytes[1] = tempbuff[6];   
    //             puuBytes[2] = tempbuff[3];  // 高位
    //             puuBytes[3] = tempbuff[4];  
                
    //             // 将重新排列的字节转换为32位整数
    //             memcpy(&g_i32PUU_Value, puuBytes, sizeof(g_i32PUU_Value));
                
    //             // 更新数据缓冲区
    //             pthread_mutex_lock(&g_stMotorReadManager.data_buffer.buffer_mutex);
    //             g_stMotorReadManager.data_buffer.position = g_i32PUU_Value;
    //             g_stMotorReadManager.data_buffer.position_update_time = getCurrentTimeMs();
    //             pthread_mutex_unlock(&g_stMotorReadManager.data_buffer.buffer_mutex);
                
    //             LOG(LOG_DEBUG, "Position updated: %d", g_i32PUU_Value);
    //             LOG_ARRAY(LOG_DEBUG, tempbuff, recframelen, "%02x");
    //         } 
    //         else 
    //         {
    //             LOG(LOG_WARNING, "Received position response but no request flag set");
    //         }
    //         break;
            
    //     default:
    //         LOG(LOG_WARNING, "Unknown request register: 0x%04x, ignoring response", g_stMotorReadManager.s_lastRequestReg);
    //         break;
    // }
    
    // pthread_mutex_unlock(pMutex);
    // return SUCCESS;
}

void DetlaMultiWriteRecDeal(uint16_t regaddr, uint8_t MotorSeri)
{
    switch (regaddr)
    {
        case SET_SPEED_1:           //设置速度1
        case SET_SPEED_2:           //设置速度2
        case  SET_SPEED_3:          //设置速度3
            g_stDeltaDataFlag.u8SetSpeedFlag[MotorSeri] = 1;
            break;
        case SET_SPEEDUP_TIME:     //设置加速时间
        break;
        case SET_SPEEDDOWN_TIME:    //设置减速时间
        break;
        case SET_RESISTOR_VALUE:    //设置回生电阻值
        break;
        case SET_SPD0:              //设置spd1值
        break;
        case SET_SPD1:              //设置spd2值
        break;
        case DI7_FUNCTION_SET:
        break;
        case DI8_FUNCTION_SET:
        break;
        case SET_THRIPLE_CHECK_OFF: //三相检测关闭
        break;
        case SET_MOTOR_ENABLE:      //使能电机
            g_stDeltaDataFlag.u8SetEnableFlag[MotorSeri] = 1;
            break;
        default:
        break;
    }
}

void ReadMotorDIStatusTask(void * arg)
{
    uint32_t currentTime = getCurrentTimeMs();
    uint32_t timeSinceLastRead = currentTime - g_stMotorReadManager.s_lastReadTime;
    
    // 检查是否达到读取间隔
    if (timeSinceLastRead < READ_INTERVAL_MS) {
        return;
    }
    
    // 只在电机运行时读取
    if (g_stUpCommandGroup.stBasicState.u8HoriCtrlState != IS_RUNNING_STATE) {
        g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_IDLE;
        return;
    }
    
    uint32_t timeSinceRequest = currentTime - g_stMotorReadManager.s_requestSendTime;
    
    LOG(LOG_DEBUG, "Motor read state: %d, timeSinceRequest: %dms", 
        g_stMotorReadManager.stMotorReadState, timeSinceRequest);
    
    switch (g_stMotorReadManager.stMotorReadState) {
        case STATE_MOTOR_READ_IDLE:
            // 初始状态,开始读取DI状态
            GetMotorDIStatusCmd(MOTOR_CAR);
            g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_DI_STATUS;
            g_stMotorReadManager.s_lastReadTime = currentTime;
            g_stMotorReadManager.s_retryCount = 0;
            LOG(LOG_DEBUG, "Starting DI status read");
            break;
            
        case STATE_MOTOR_READ_DI_STATUS_WAIT:
            // 等待状态,准备读取DI状态
            GetMotorDIStatusCmd(MOTOR_CAR);
            g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_DI_STATUS;
            g_stMotorReadManager.s_lastReadTime = currentTime;
            LOG(LOG_DEBUG, "Retrying DI status read, retry count: %d", g_stMotorReadManager.s_retryCount);
            break;
            
        case STATE_MOTOR_READ_DI_STATUS:
            // 检查DI状态读取是否超时
            if (timeSinceRequest > MOTOR_RESPONSE_TIMEOUT_MS) 
            {
                LOG(LOG_DEBUG, "Motor DI status read timeout");
                g_stMotorReadManager.s_retryCount++;
                
                if (g_stMotorReadManager.s_retryCount >= MOTOR_MAX_READ_RETRY_COUNT) 
                {
                    // 重试次数超过限制,切换到读取位置
                    LOG(LOG_WARNING, "DI status read failed after %d retries, switching to position read", 
                        MOTOR_MAX_READ_RETRY_COUNT);
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_POSITION_WAIT;
                    g_stMotorReadManager.s_retryCount = 0;
                } 
                else 
                {
                    // 重试读取DI状态
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_DI_STATUS_WAIT;
                }
                g_stMotorReadManager.s_lastReadTime = currentTime;
            } 
            else {
                // 检查是否收到DI状态响应
                pthread_mutex_t *pMutex = &g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex;
                pthread_mutex_lock(pMutex);
                if (g_stDeltaDataFlag.u8ReadDIFlag == 0) 
                {
                    // 已收到响应,切换到读取位置
                    LOG(LOG_DEBUG, "DI status response received, switching to position read");
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_POSITION_WAIT;
                    g_stMotorReadManager.s_retryCount = 0;
                }
                pthread_mutex_unlock(pMutex);
            }
            break;
            
        case STATE_MOTOR_READ_POSITION_WAIT:
            // 等待状态,准备读取位置
            GetMotorPositionCmd(MOTOR_CAR);
            g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_POSITION;
            g_stMotorReadManager.s_lastReadTime = currentTime;
            LOG(LOG_DEBUG, "Starting position read");
            break;
            
        case STATE_MOTOR_READ_POSITION:
            // 检查位置读取是否超时
            if (timeSinceRequest > MOTOR_RESPONSE_TIMEOUT_MS) 
            {
                LOG(LOG_DEBUG, "Motor position read timeout");
                g_stMotorReadManager.s_retryCount++;
                
                if (g_stMotorReadManager.s_retryCount >= MOTOR_MAX_READ_RETRY_COUNT) 
                {
                    // 重试次数超过限制,切换到读取DI状态
                    LOG(LOG_WARNING, "Position read failed after %d retries, switching to DI status read", 
                        MOTOR_MAX_READ_RETRY_COUNT);
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_DI_STATUS_WAIT;
                    g_stMotorReadManager.s_retryCount = 0;
                } 
                else 
                {
                    // 重试读取位置
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_POSITION_WAIT;
                }
                g_stMotorReadManager.s_lastReadTime = currentTime;
            } 
            else {
                // 检查是否收到位置响应
                pthread_mutex_t *pMutex = &g_stUartDataTool[g_stDevicelist.DC_Motor].logic_mutex;
                pthread_mutex_lock(pMutex);
                if (g_stDeltaDataFlag.u8ReadPUUFlag == 0) 
                {
                    // 已收到响应,切换到读取DI状态
                    LOG(LOG_DEBUG, "Position response received, switching to DI status read");
                    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_DI_STATUS_WAIT;
                    g_stMotorReadManager.s_retryCount = 0;
                }
                pthread_mutex_unlock(pMutex);
            }
            break;
            
        default:
            LOG(LOG_WARNING, "Unknown motor read state: %d", g_stMotorReadManager.stMotorReadState);
            g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_IDLE;
            break;
    }
}

uint8_t g_u8SendSeri = 0;
void MotorTimerCallback(void *arg)
{
    
    //uint64_t currentTime = getCurrentTimeMs();
    //bool timesup = currentTime - g_stDeltaDataFlag.u64LastSendTime  > 10 ;
    /* if(g_stDeltaDataFlag.u8SendCmdFlag ==1 && !timesup)
    {
        return;
    }
    if(timesup)
    {
        g_stDeltaDataFlag.u8SendCmdFlag = 0;
    } */
    if(g_u8SendSeri == 0)
    {
        GetDI_and_DATA_Cmd(MOTOR_CAR);
        g_u8SendSeri ++;
    }
    else if(g_u8SendSeri == 1)
    {
        GetDI_and_DATA_Cmd(MOTOR_FISH);
        g_u8SendSeri = 0;
    }
    
        
}

void MotorReadingInit(void)
{
    g_stMotorReadManager.stMotorReadState = STATE_MOTOR_READ_IDLE;
    g_stMotorReadManager.s_lastReadTime = getCurrentTimeMs();
    g_stMotorReadManager.s_retryCount = 0;
    g_stMotorReadManager.s_requestSendTime = 0;
    g_stMotorReadManager.s_lastRequestReg = 0;
    g_stMotorReadManager.s_lastRequestTime = 0;
    g_stMotorReadManager.s_SendCount = 0;
    
    // 初始化数据缓冲区
    memset(&g_stMotorReadManager.data_buffer, 0, sizeof(MOTOR_DATA_BUFFER));
    pthread_mutex_init(&g_stMotorReadManager.data_buffer.buffer_mutex, NULL);
    
    // 初始化数据标志
    g_stDeltaDataFlag.u8ReadDIFlag = 0;
    g_stDeltaDataFlag.u8ReadPUUFlag = 0;

    add_timer_lane(100, 50,TIMER_REPEAT, 0,MotorTimerCallback, NULL,-1, TIMER_LANE_MOTOR);
}

/**
 * @brief 获取电机数字输入和数据的Modbus命令发送函数,同时获取DI状态、PUU回授、错误码
 * 
 * 该函数根据电机系列号构建Modbus读取命令帧,用于获取电机的状态信息
 * 
 * @param MotorSeri 电机系列号,用于区分小车电机(MOTOR_CAR)或鱼形电机
 * 
 * @return 无返回值
 */
void GetDI_and_DATA_Cmd(uint8_t MotorSeri)
{
    // 根据电机系列号选择对应的设备地址
    uint8_t motorAddr = (MotorSeri == MOTOR_CAR) ? g_stDeviceAddr.u8Motor_Drive_car : g_stDeviceAddr.u8Motor_Drive_fish;
    
    MODBUS_FRAME stFrame;
    stFrame.u8SlaveAddr = motorAddr;
    stFrame.u8FunctionCode = MODBUS_READ_CODE;
    stFrame.u16StartAddr = STATUS_1_FUNCTION;
    stFrame.u16StartAddr = swap_u16(stFrame.u16StartAddr);
    stFrame.u16data = 0x0008;
    stFrame.u16data = swap_u16(stFrame.u16data);
    stFrame.u16CRC = CRC16_Modbus((uint8_t *)&stFrame, sizeof(MODBUS_FRAME) - 2);
    stFrame.u16CRC = swap_u16(stFrame.u16CRC);
    //LOG(LOG_DEBUG, "GetDI_and_DATA_Cmd Send data is :");
    //LOG_ARRAY(LOG_DEBUG, (uint8_t *)&stFrame, sizeof(MODBUS_FRAME), "0x%02x ");
    /* 状态轮询：低优先级，控制帧忙时让路；不清空接收 FIFO */
    SendDataToDetlaMotor_Prio((uint8_t *)&stFrame, sizeof(MODBUS_FRAME), 1, 0);
    
}



void MotorErrorCheckTask(void * arg)
{
    if(g_stMotorErrorCode.u16FishErrorCode != 0)
    {
        if(g_stMotorErrorCode.u16FishErrorCode != 0x0014 
                                    && g_stMotorErrorCode.u16FishErrorCode !=0x0015 
                                    && g_stMotorErrorCode.u16FishErrorCode !=0x0013
                                    && g_stMotorErrorCode.u16FishErrorCode != 0x0011)
        {
            LOG(LOG_DEBUG, "Fish Error Code:0x%04x,RESTART Fish motor", g_stMotorErrorCode.u16FishErrorCode);
            Relay_MotorBreak(RELAY_COM1_ADDR);
            usleep(SLEEP_TIME_50_MS);
            Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
            sleep(2);
            Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
            usleep(SLEEP_TIME_50_MS);
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
        }
    }
    if(g_stMotorErrorCode.u16CarErrorCode != 0)
    {
        if(g_stMotorErrorCode.u16CarErrorCode != 0x0014 && g_stMotorErrorCode.u16CarErrorCode !=0x0015 &&  g_stMotorErrorCode.u16CarErrorCode !=0x0013)
        {
            LOG(LOG_DEBUG, "CAR Error Code:0x%04x,RESTART Car motor", g_stMotorErrorCode.u16FishErrorCode);
            g_stEncoderPara.fCarLastPointSpace = g_stEncoderPara.fCarTotalSpace;
            Relay_MotorBreak(RELAY_COM0_ADDR);
            usleep(SLEEP_TIME_50_MS);
            Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
            sleep(2);
            Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
            usleep(SLEEP_TIME_50_MS);
            Relay_MotorUnbreak(RELAY_COM0_ADDR);
        }
    }
    
}

bool is_Motor_UpLimited()
{
    bool ret = g_stMotorErrorCode.u16FishErrorCode == 0x15 ? true : false;
   // LOG(LOG_DEBUG,"motor  revrive up limited ? %s",ret == true ? "true" : "false");

   
    return ret;
}

bool is_Motor_DownLimited()
{
    bool ret = g_stMotorErrorCode.u16FishErrorCode == 0x14 ? true : false;
   // LOG(LOG_DEBUG,"motor  revrive up limited ? %s",ret == true ? "true" : "false");
    return ret;
}

bool is_Motor_OriginalLimited()
{
    bool ret = g_stMotorErrorCode.u16CarErrorCode == 0x14 ? true : false;
    //LOG(LOG_DEBUG,"motor  revrive original limited ? %s",ret == true ? "true" : "false");
    return ret;
}

/**
 * @brief 获取垂直电机转速
 * @return 正数表示下降,负数表示上升,0表示静止
 */
int32_t GetFishMotorRpm(void)
{
    int32_t rpm;
    pthread_mutex_lock(&g_fishMotorRpmMutex);
    rpm = g_i32FishMotorRpm;
    pthread_mutex_unlock(&g_fishMotorRpmMutex);
    return rpm;
}

/**
 * @brief 获取水平电机转速
 * @return 正数表示前进,负数表示后退,0表示静止
 */
int32_t GetCarMotorRpm(void)
{
    int32_t rpm;
    pthread_mutex_lock(&g_carMotorRpmMutex);
    rpm = g_i32CarMotorRpm;
    pthread_mutex_unlock(&g_carMotorRpmMutex);
    return rpm;
}