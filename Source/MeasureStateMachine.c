#include "MeasureStateMachine.h"
#include "Delta_Motor.h"
#include "timer_manager.h"
#include "Encoder.h"
#include "log.h"
#include "SL651_2014.h"
#include "Relay.h"
#include "LinkList.h"
#include "CRC.h"
#include "WaterLevel.h"
#include "MeasurementDataStore.h"
#include "zigbee_Data_proc.h"
#include "dacai.h"
#include "Radar_Speed.h"
#include "dma_5213.h"
#include "simple_measure.h"
DataReceivedFlag g_dataReceivedFlag = {
    .adcpDataReceived = false,
    .bTemperatureDataReceived = false,
    .mudsDataReceived = false,
    .ncsDataReceived = false,
    .rotatorDataReceived = false,
    .veAdcpDataReceived = false
};
// 全局测量上下文
MeasurementContext g_measureCtx;
// 全局悬链线参数
CatenaryParams g_catenary = {
    .S = 100.0f,
    .d = 5.0f,
    .a = NAN,
    .ref_temp = 25.0f,
    .base_weight = 12.5f
};




/**
 * @brief 检查指定电机是否已到达目标位置
 * 
 * 该函数根据motorseri参数检查小车电机、垂直电机或两者是否已到达目标位置
 * 
 * @param target 指向位置目标结构体的指针,包含目标位置和容差值
 * @param motorseri 电机系列参数,用于指定检查哪个电机（MOTOR_CAR、MOTOR_FISH或MOTOR_ALL）
 * MOTOR_CAR - 只关注水平位置, MOTOR_FISH - 只关注垂直位置, ALL - 两者都关注
 * @return bool 返回true表示已到达目标位置,false表示未到达或参数无效
 */
bool position_reached(const PositionTarget* target, int motorseri) 
{
    bool car_reached = true;
    bool fish_reached = true;
    
    // 根据motorseri参数决定需要检查哪些位置
    if (motorseri == MOTOR_CAR || motorseri == MOTOR_ALL) 
    {
        float arc_len =target->targetCarSpace;// startDistanceToCableLength(&g_stSection_new,target->targetCarSpace); // 计算起点距对应的缆绳长度
        float currentpos = g_stEncoderPara.fCarTotalSpace ;  //实时位置
        if (fabsf(currentpos - arc_len) < target->tolerance )       //  判断是否达到目标位置
        {
            car_reached = true;
        }
        else
        {
            car_reached = false;

        }
    }
    
    if (motorseri == MOTOR_FISH || motorseri == MOTOR_ALL) 
    {
        if (fabsf(g_i16CarReportEncoderFishHigh - target->targetFishSpace) < target->tolerance ) 
        {
            fish_reached = true ;
        }
        else
        {
            fish_reached = false;
        }
    }
    
    // 根据motorseri参数返回相应的结果
    switch (motorseri) 
    {
        case MOTOR_CAR:
            return car_reached;
        case MOTOR_FISH:
            return fish_reached;
        case MOTOR_ALL:
            return car_reached && fish_reached;
        default:
            LOG(LOG_WARNING, "Invalid motor series parameter: %d", motorseri);
            return false;
    }
}

// 获取深度设备测量超时时间（毫秒）
uint32_t get_depth_measurement_timeout(uint32_t devices, const MEASURETIME* measure_time) 
{
    uint32_t max_time = 0;  // 最大测量时间
    
    // 检查每种深度设备是否激活,并获取其测量时间
    if (devices & ROTATOR) 
    {
        if (measure_time->u16Rotator > max_time) 
        {
            max_time = measure_time->u16Rotator;
        }
    }
    if (devices & MUDS) 
    {
        if (measure_time->u16Muds > max_time) 
        {
            max_time = measure_time->u16Muds;
        }
    }
    if (devices & ADCP) 
    {
        if (measure_time->u16Adcp > max_time) 
        {
            max_time = measure_time->u16Adcp;
        }
    }
    if (devices & TEMPRATURE) 
    {
        if (measure_time->u16temperature > max_time) 
        {
            max_time = measure_time->u16temperature;
        }
    }
    if (devices & NCS) 
    {
        if (measure_time->u16Ncs > max_time) 
        {
            max_time = measure_time->u16Ncs;
        }
    }
    
    // 如果没有任何深度设备,返回0（不会发生这种情况,但安全处理）
    if (max_time == 0) {
        LOG(LOG_WARNING, "No depth devices active, using default timeout");
        return DEFAULT_DEPTH_TIMEOUT;  // 默认超时时间（例如5分钟）
    }
    
    // 添加安全余量（20%）
    uint32_t timeout = max_time * 2000;  // 转换为毫秒并增加50%
    
    LOG(LOG_DEBUG, "Depth timeout calculated: %u ms (max time: %u s, devices: 0x%04X)",
        timeout, max_time, devices);
    
    return timeout;
}
bool AllDataReceived(uint32_t devices, const DataReceivedFlag* flags)
{
    // 检查传入的设备掩码和标志指针是否有效
    if (flags == NULL) {
        LOG(LOG_ERROR, "Invalid flags pointer in AllDataReceived");
        return false;
    }
    
    // 逐个检查每个设备的接收状态
    bool allReceived = true;
    
    // 检查非接触式测流(NCS)
    if (devices & NCS) {
        if (!flags->ncsDataReceived) {
            LOG(LOG_INFO, "NCS data not received yet");
            allReceived = false;
        }
    }
    
    // 检查单波束ADCP
    if (devices & ADCP) {
        if (!flags->adcpDataReceived) {
            LOG(LOG_INFO, "ADCP data not received yet");
            allReceived = false;
        }
    }
    
    // 检查走航ADCP(VE_ADCP)
    if (devices & VE_ADCP) {
        if (!flags->veAdcpDataReceived) {
            LOG(LOG_INFO, "VE_ADCP data not received yet");
            allReceived = false;
        }
    }
    
    // 检查泥沙(MUDS)
    if (devices & MUDS) {
        if (!flags->mudsDataReceived) {
            LOG(LOG_INFO, "MUDS data not received yet");
            allReceived = false;
        }
    }
    
    // 检查转子(ROTATOR)
    if (devices & ROTATOR) {
        if (!flags->rotatorDataReceived) {
            LOG(LOG_INFO, "Rotator data not received yet");
            allReceived = false;
        }
    }
    
    // 检查温度(TEMPRATURE)
    if (devices & TEMPRATURE) {
        if (!flags->bTemperatureDataReceived) {
            LOG(LOG_INFO, "Temperature data not received yet");
            allReceived = false;
        }
    }
    
    // 如果所有选择的设备数据都已接收,记录日志
    if (allReceived) {
        LOG(LOG_DEBUG, "All data received for devices: 0x%04X", devices);
    }
    
    return allReceived;
}



/**
 * 计算悬链线参数a
 * 该函数通过牛顿迭代法求解悬链线方程 a*(cosh(S/(2a)) - 1) = d
 * 其中S为弦长,d为垂度
 * 
 * @param S 悬链线的水平弦长
 * @param d 悬链线的垂度(最低点到端点的垂直距离)
 * @return 悬链线参数a,该参数决定了悬链线的形状
 */
/**
 * 计算悬链线参数a - 优化版本
 */
float calculate_catenary_parameter(float S, float d) {
    // 对于大跨度小垂度的情况,使用更精确的初始估计
    float a0 = S * S / (8.0f * d);  // 抛物线近似
    
    // 对于大跨度小垂度的情况,参数a会很大,需要特殊处理
    if (S/d > 100.0f) {
        // 使用改进的初始估计
        a0 = S * S / (8.0f * d) * (1.0f - 4.0f * d / (3.0f * S));
    }
    
    float a = a0;
    float tolerance = 0.01f;  // 放宽容差
    int max_iterations = 200; // 增加迭代次数
    
    LOG(LOG_DEBUG, "Catenary calc: S=%.1f, d=%.1f, a0=%.3f", S, d, a0);
    
    for (int i = 0; i < max_iterations; i++) {
        float S_2a = S / (2.0f * a);
        
        // 防止数值溢出
        if (S_2a > 10.0f) {
            // 对于大参数,使用近似公式
            float approx = S * S / (8.0f * d) * (1.0f - 4.0f * d / (3.0f * S));
            LOG(LOG_DEBUG, "Using approximation for large S/2a=%.3f, a=%.3f", S_2a, approx);
            return approx;
        }
        
        float cosh_val = coshf(S_2a);
        float sinh_val = sinhf(S_2a);
        
        // 函数值 f(a) = a*(cosh(S/(2a)) - 1) - d
        float f = a * (cosh_val - 1.0f) - d;
        
        // 导数值 f'(a) = (cosh(S/(2a)) - 1) - (S/(2a))*sinh(S/(2a))
        float df = (cosh_val - 1.0f) - S_2a * sinh_val;
        
        // 防止除零
        if (fabsf(df) < 1e-10f) {
            LOG(LOG_WARNING, "Derivative too small, using current estimate");
            break;
        }
        
        // 牛顿迭代: a_{n+1} = a_n - f(a_n)/f'(a_n)
        float a_new = a - f / df;
        
        // 防止负值
        if (a_new <= 0) {
            a_new = a * 0.5f;
        }
        
        // 检查收敛
        if (fabsf(a_new - a) < tolerance) {
            LOG(LOG_DEBUG, "Catenary converged after %d iterations: a=%.3f", i+1, a_new);
            return a_new;
        }
        
        a = a_new;
        
        // 每20次迭代输出一次进度
        if ((i+1) % 20 == 0) {
            LOG(LOG_DEBUG, "Iteration %d: a=%.3f, error=%.6f", i+1, a, fabsf(a_new - a));
        }
    }
    
    LOG(LOG_WARNING, "Catenary calculation did not converge after %d iterations. Using last estimate: %.3f", 
        max_iterations, a);
    return a;
}


// 初始化悬链线参数
void init_catenary_params(void) 
{
    if (isnan(g_catenary.a)) 
    {
        g_catenary.S = g_stTyls_config.u32CableSpan;    //缆道跨度
        g_catenary.d = g_stTyls_config.u32CableSag;     //缆道垂度
        g_catenary.a = calculate_catenary_parameter(g_catenary.S, g_catenary.d);
        LOG(LOG_DEBUG, "Catenary initialized: a=%.3f (S=%.1fm, d=%.1fm)",g_catenary.a, g_catenary.S, g_catenary.d);
    }
}

// 温度补偿
float temperature_compensation(float base_a, float temp) {
    // 温度变化系数 (材料相关)
    const float alpha = 0.000012f;  // 钢的热膨胀系数
    
    // 参考温度 (安装时的温度)
    const float ref_temp = 20.0f; 
    
    // 温度变化
    float delta_temp = temp - ref_temp;
    
    // 参数a随温度变化
    return base_a * (1 + alpha * delta_temp);
}

// 负载补偿
float load_compensation(float base_a, float load) {
    // 等效重量增加
    float delta_w = (load *DEFAULT_G)/ g_measureCtx.currentTarget.targetCarSpace;
    
    // 更新参数a
    float tension = DEFAULT_TENSION;
    return tension / (g_stTyls_config.u16CableWeight_per_m + delta_w);
}



/**
 * @brief 计算悬链线在指定水平位置处相对于最高点的垂直下降深度（△h）
 * 
 * 该函数根据当前缆道参数和水平移动距离,计算出悬链线上任意一点相对于
 * 缆道两端最高点的垂向偏移量。支持负载补偿调整悬链线形状参数 a。
 *
 * @param horizontalMovement 当前位置的水平移动距离（相对于起点）,单位：米
 * @return 返回当前位置相对缆道最高点的垂直下降深度 △h,单位：米
 */
float calculate_catenary_depth(float horizontalMovement) {
    // 确保悬链线参数a已初始化
    init_catenary_params();
    horizontalMovement = horizontalMovement / 100.f;
    float a = g_catenary.a;
    float S = g_catenary.S;  // 缆道长度（水平弦长）
    
    /* // 温度补偿：若当前温度与参考温度差异超过1℃,调整参数a
    float current_temp = read_temperature();
    if (fabsf(current_temp - g_catenary.ref_temp) > 1.0f) {
        a = temperature_compensation(a, current_temp);
        LOG(LOG_DEBUG, "Temperature compensated a: %.3f", a);
    } */
    
    /* // 负载补偿：根据当前负载调整参数a
    float current_load = g_stTyls_config.u16FishWeight;
    if (current_load > 0.1f) {
        a = load_compensation(a, current_load);
        LOG(LOG_DEBUG, "Load compensated a: %.3f", a);
    } */
    
   /*  // 实时张力补偿（若有张力传感器）
    if (has_tension_sensor()) {
        float current_tension = get_current_tension();
        a = current_tension / g_catenary.base_weight;
        LOG(LOG_DEBUG, "Tension compensated a: %.3f", a);
    } */
    
    // 计算△h：当前位置相对缆道最高位置（端点）的垂直下降距离
    // 悬链线方程推导：△h = a * [cosh(S/(2a)) - cosh((x - S/2)/a)]
    float midpoint = S / 2.0f;               // 缆道中点水平位置
    float arg_mid = midpoint / a;            // 中点对应的双曲余弦参数
    float arg_current = (horizontalMovement - midpoint) / a;  // 当前位置参数
    float delta_h = a * (coshf(arg_mid) - coshf(arg_current));
    
    //LOG(LOG_DEBUG, "Catenary detla h: %.3f cm (x=%.2f cm, S=%.2f cm, a=%.3f)", -delta_h* 100, horizontalMovement, S, a);
    
    return -delta_h* 100;
}








// 暂停命令处理
void handle_pause_command() 
{

    Start_stop_signal_inner stStart_stopSig;
    memset(&stStart_stopSig, 0, sizeof(stStart_stopSig));   /* 只填要素/启停位，其余必须清零 */
    pthread_mutex_lock(&g_measureCtx.lock);
    
    if (g_measureCtx.paused) 
    {
        LOG(LOG_INFO, "System already paused");
        pthread_mutex_unlock(&g_measureCtx.lock);
        return;
    }
    
    // 1. 保存当前状态
    g_measureCtx.prePauseState = g_measureCtx.state;
    g_measureCtx.pausePosition = g_measureCtx.currentTarget;
    g_measureCtx.preCarMotorState = g_stUpCommandGroup.stBasicState.u8HoriCtrlState;
    g_measureCtx.preFishMotorState = g_stUpCommandGroup.stBasicState.u8VeriCtrlState;
    pthread_mutex_unlock(&g_measureCtx.lock);
    
    // 2. 停止所有运动
    stop_all_movements();
    //设置电机状态为暂停
    g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_PAUSE_STATE;
    g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_PAUSE_STATE;
    
    // 3. 暂停所有定时器
    if (g_measureCtx.timeoutTimer.timer_id != -1) 
    {
        pause_timeout_timer(&g_measureCtx.timeoutTimer);
        g_measureCtx.prePauseTimer = g_measureCtx.timeoutTimer;
    }
    
    // 4. 设置暂停状态
    g_measureCtx.paused = true;
    g_measureCtx.pauseStartTime = get_current_time_ms();
    pthread_mutex_lock(&g_measureCtx.lock);
    g_measureCtx.state =  STATE_PAUSED;
    pthread_mutex_unlock(&g_measureCtx.lock);
    
    // 5. 通知主机B
    stStart_stopSig.u32Element = g_measureCtx.currentElement;
    stStart_stopSig.u8Start_stop_signal= PAUSE_SIGNAL;
    send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID, stStart_stopSig);  //给小车主机发送暂停信号 
    
    LOG(LOG_DEBUG, "System PAUSED from state: %d", g_measureCtx.prePauseState);
    
}



// 继续命令处理
void handle_resume_command(void) {
    LOG(LOG_DEBUG, "System RESUMING from state: %d", g_measureCtx.state);
    pthread_mutex_lock(&g_measureCtx.lock);
    
    if (!g_measureCtx.paused) 
    {
        LOG(LOG_INFO, "System not paused, cannot resume");
        pthread_mutex_unlock(&g_measureCtx.lock);
        return;
    }
    pthread_mutex_unlock(&g_measureCtx.lock);
    // 1. 恢复状态
    pthread_mutex_lock(&g_measureCtx.lock);
    g_measureCtx.state =  g_measureCtx.prePauseState;
    g_stUpCommandGroup.stBasicState.u8HoriCtrlState = g_measureCtx.preCarMotorState ;
    g_stUpCommandGroup.stBasicState.u8VeriCtrlState = g_measureCtx.preFishMotorState ;
    pthread_mutex_unlock(&g_measureCtx.lock);
    
    // 2. 恢复运动
    switch (g_measureCtx.state) {
        case STATE_START:
        case STATE_FISH_UP:
        case STATE_WAIT_FISH_UP:
        {
            Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,DETLA_UP);
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
        }
        break;

        case STATE_CAR_GOHOME:
        case STATE_WAIT_CAR_GOHOME:
        {
            Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,DETLA_BACKWARD);
            Relay_MotorUnbreak(RELAY_COM0_ADDR);
        }
        break;

        case STATE_MOVE_TO_START_DIST:
        case STATE_WAIT_CAR_MOVE_COMPLETE:
        case STATE_DESCEND_TO_DEPTH:
        case STATE_ASCEND_TO_SURFACE:
        case STATE_MOVE_WITH_VE_ADCP:
            if(g_measureCtx.preCarMotorState == IS_RUNNING_STATE)
            {
                int8_t direction = g_measureCtx.pausePosition.targetCarSpace > g_stEncoderPara.fCarTotalSpace ? DETLA_FORWARD : DETLA_BACKWARD;
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,direction);
                Relay_MotorUnbreak(RELAY_COM0_ADDR);
            }
            if(g_measureCtx.preFishMotorState == IS_RUNNING_STATE)
            {
                int8_t direction = g_measureCtx.pausePosition.targetFishSpace > g_i16CarReportEncoderFishHigh ? DETLA_DOWN : DETLA_UP;
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);
                Relay_MotorUnbreak(RELAY_COM1_ADDR);
            }
            
            // 重新设置目标位置
            g_measureCtx.currentTarget.targetCarSpace = g_measureCtx.pausePosition.targetCarSpace;
            g_measureCtx.currentTarget.targetFishSpace = g_measureCtx.pausePosition.targetFishSpace;
            break;
            
        default:
            // 不需要运动的状态
            break;
    }
    
    // 3. 恢复定时器
    if (g_measureCtx.prePauseTimer.timer_id != -1) {
        resume_timeout_timer(&g_measureCtx.prePauseTimer);
        g_measureCtx.timeoutTimer = g_measureCtx.prePauseTimer;
    }
    
    // 4. 清除暂停状态
    g_measureCtx.paused = false;
    
    // 5. 通知主机B
    Start_stop_signal_inner stStart_stopSig;
    memset(&stStart_stopSig, 0, sizeof(stStart_stopSig));
    stStart_stopSig.u32Element = g_measureCtx.currentElement;
    stStart_stopSig.u8Start_stop_signal= RESUME_SIGNAL;
    send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID, stStart_stopSig);  //给小车主机发送NSC启动信号 
    
    // 6. 记录暂停持续时间
    uint64_t pauseDuration = get_current_time_ms() - g_measureCtx.pauseStartTime;
    LOG(LOG_DEBUG, "System RESUMED after %llu ms to state: %d", pauseDuration, g_measureCtx.state);
    
}





// 状态机处理函数
void measurementStateMachine(void) 
{
    //bool bTimeoutFlag = false;
    static float lastCarPosition = 0.0f;                // 上一次水平位置
    static float lastCatenaryDepthChange = 0.0f;        // 上一次缆道变化深度
    float fHeightfdiff = 0.0f;                          //  垂直高度差  
    uint32_t currentDevices = 0;                          //  深度设备
    uint32_t max_time_ms = 0;                           //  最大测量时间
    Start_stop_signal_inner stStart_stopSig;            // 启动停止信号
    memset(&stStart_stopSig, 0, sizeof(stStart_stopSig));   /* 避免重发时把栈垃圾当成起点距/要素明细发出去 */
    int lineIndex = 0;                                  //  测线索引  
    DepthProfile* currentProfile = NULL;                //  当前侧线深度信息
    int depthIndex = 0;                                 //  深度索引
    //float fInwaterDepth = 0.0f;                         // 水下深度
    uint64_t currentime = getCurrentTimeMs();
    // 加锁检查暂停状态
    pthread_mutex_lock(&g_measureCtx.lock);
    bool paused = g_measureCtx.paused;
    float fcurrentfishPosition = g_i16CarReportEncoderFishHigh;    // 当前垂直位置
    float fcurrentCarPosition = g_stEncoderPara.fCarTotalSpace;     // 当前水平位置
    bool topLimit = g_stDIStatusFlag.u8Top_limit_flag;
    pthread_mutex_unlock(&g_measureCtx.lock);
    
    // 检查系统是否暂停
    if (paused) 
    {
        // 在暂停状态下,只处理关键任务
        monitor_safety_during_pause();
        return;
    }
    
    // 加锁获取当前状态
    pthread_mutex_lock(&g_measureCtx.lock);
    //MeasurementState currentState = g_measureCtx.state;
    lineIndex = g_measureCtx.currentStartDistIndex;
    if (lineIndex < g_measureCtx.totalStartDistsNum) 
    {   
        currentProfile = &g_measureCtx.depthProfiles[g_measureCtx.currentStartDistIndex];
    }
    g_measureCtx.surfaceSignals.surface_bottom = g_stDIStatusFlag.u8Down_WaterSurface_flag == 1 ? true : false;
    g_measureCtx.surfaceSignals.surface_top    = g_stDIStatusFlag.u8UP_WaterSurface_flag == 1 ? true : false;

    pthread_mutex_unlock(&g_measureCtx.lock);
    
    switch (g_measureCtx.state) 
    {
        case STATE_PAUSED:
            // 不应该执行到这里,因为paused标志会跳过状态机
        break;
        case STATE_IDLE:
            // 等待启动信号
        break;
        case STATE_START: 
            pthread_mutex_lock(&g_measureCtx.lock);
              
            
    
            
            g_measureCtx.u64CmdSendTime = currentime;
            // 在创建新定时器前,取消旧的定时器
            if (g_measureCtx.timeoutTimer.timer_id != -1)
            {
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
            } 
            // 启动NCS测量超时计时器

            g_measureCtx.timeoutTimer = start_timeout_timer(180 * 1000);
            
            LOG(LOG_DEBUG, "started measurement with timeout %d ms" ,max_time_ms);
            
            
            g_measureCtx.state =  STATE_WAIT_RECSTART_ACK;
            pthread_mutex_unlock(&g_measureCtx.lock);
            break;
        case STATE_WAIT_RECSTART_ACK:
            if (timeout_expired(&g_measureCtx.timeoutTimer)) 
            {
                // 超时处理
                LOG(LOG_WARNING,"wait start ack timeout,please retry!");  
                 
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state = STATE_IDLE;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            else  if(currentime -  g_measureCtx.u64CmdSendTime  > 6000)
            {
                if(g_measureCtx.ResendCount > 3)
                {
                    LOG(LOG_WARNING,"wait start ack timeout,please retry!");  
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_IDLE;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else
                {
                    /* 重发"走航NCS启动"：必须现场组一个有效信号，
                       原实现直接把函数开头未初始化的 stStart_stopSig 发出去 */
                    Start_stop_signal_inner stResendSig;
                    memset(&stResendSig, 0, sizeof(stResendSig));
                    if (lineIndex < g_measureCtx.totalStartDistsNum)
                    {
                        stResendSig.u32StartDistence = (uint32_t)g_measureCtx.startDistances[lineIndex];
                    }
                    stResendSig.u32Element = NCS;
                    stResendSig.u8Start_stop_signal = START_SIGNAL;
                    send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID, stResendSig);  //给小车主机发送走航NCS启动信号
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.ResendCount ++;
                }


            }
            else if (g_measureCtx.Start_measure_ACK) 
            { 
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state = STATE_FISH_UP;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }

        break;
        case STATE_FISH_UP:     //垂直电机上升,收起铅鱼

            if(topLimit)
            {
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock);
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                g_measureCtx.state = STATE_CAR_GOHOME;
                pthread_mutex_unlock(&g_measureCtx.lock);
                g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                g_measureCtx.ResendCount = 0;

                
            }
            else
            {
                LOG(LOG_DEBUG,"STATE_FISH_UP");
                
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,DETLA_UP);  //上升
                Relay_MotorUnbreak(RELAY_COM1_ADDR);
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                pthread_mutex_lock(&g_measureCtx.lock);
                // 在创建新定时器前,取消旧的定时器
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );//启动超时定时器
                g_measureCtx.state =  STATE_WAIT_FISH_UP;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            
        break;
        case STATE_WAIT_FISH_UP:    //等待收起铅鱼完成
            pthread_mutex_lock(&g_measureCtx.lock);
            bool timeout = timeout_expired(&g_measureCtx.timeoutTimer);
            
            pthread_mutex_unlock(&g_measureCtx.lock);
            
            if (timeout) 
            {
                // 超时处理
                LOG(LOG_WARNING,"fish up timeout,need retry");
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state = STATE_IDLE;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            else if(topLimit)
            {
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock);
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                g_measureCtx.state = STATE_CAR_GOHOME;
                pthread_mutex_unlock(&g_measureCtx.lock);
                g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                g_measureCtx.ResendCount = 0;

                
            }
            else if (currentime - g_measureCtx.u64CmdSendTime > 10000)
            {
                if(fabs( fcurrentfishPosition -  g_measureCtx.fLastFishPosition) < 1)//垂直下降未动作
                {
                    LOG(LOG_DEBUG, "vertical motor not move,Resend vertical motor cmd");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                        Relay_MotorBreak(RELAY_COM1_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.state =  STATE_IDLE;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1/2,DETLA_UP);  //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);  //驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_WAIT_FISH_UP;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }

        break;
        case STATE_CAR_GOHOME:  //小车回到原点

        
            LOG(LOG_DEBUG,"STATE_CAR_GOHOME");
            g_stDIStatusFlag.u8Original_flag = 0;
            
            Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 /2 ,DETLA_BACKWARD);  //后退
            Relay_MotorUnbreak(RELAY_COM0_ADDR);
            g_measureCtx.u64CmdSendTime = currentime;
            g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;
            pthread_mutex_lock(&g_measureCtx.lock);
            // 在创建新定时器前,取消旧的定时器
            if (g_measureCtx.timeoutTimer.timer_id != -1)
            {
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
            }
            if(g_measureCtx.bCompleteFlag )  // 如果测量完成
            {
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT *2);
            } 
            else 
            {
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT);
            }
            g_measureCtx.state = STATE_WAIT_CAR_GOHOME;
            pthread_mutex_unlock(&g_measureCtx.lock);
        break;  
            
        case STATE_WAIT_CAR_GOHOME: //等待小车回到原点
            
            if (timeout_expired(&g_measureCtx.timeoutTimer))    //  超时
            {
                g_measureCtx.ResendCount = 0;
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                // 超时处理,等待新的命令
                LOG(LOG_WARNING,"car go home timeout,need retry");
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state =  STATE_IDLE;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            else if(g_stDIStatusFlag.u8Original_flag)   //  到达水平限位
            {
                g_measureCtx.ResendCount = 0;
                LOG(LOG_DEBUG,"car has touch orginal point");
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                if(g_measureCtx.bCompleteFlag)  //测量完成
                {
                    LOG(LOG_DEBUG,"measure complete,%s has adcp measurement",g_measureCtx.hasVeAdcpMeasurement?"yes":"no");
                    pthread_mutex_lock(&g_measureCtx.lock);
                    
                    if(g_measureCtx.hasVeAdcpMeasurement && !g_measureCtx.allDevicesMeasurementComplete)    //有走航adcp测量,且没有完成
                    {
                        //水平移动到adcp起点
                        g_measureCtx.currentTarget.targetCarSpace = (float)g_measureCtx.i32VE_ADCPStartpos;
                        g_measureCtx.currentTarget.targetFishSpace = 0.0f; // 先不移动垂直位置
                        g_measureCtx.currentTarget.tolerance = 50; // 容差
                        
                        // 开始移动
                        Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1/2,DETLA_FORWARD);  //前进
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;                       
                        if (g_measureCtx.timeoutTimer.timer_id != -1)
                        {   // 在创建新定时器前,取消旧的定时器
                            cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                        }
                        g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );//启动超时定时器
                        g_measureCtx.state =  STATE_WAIT_CAR_MOVE_COMPLETE;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else //有走航adcp测量且完成,或者无走航adcp测量,则完成
                    {
                        LOG(LOG_DEBUG,"measure complete,start to STATE_COMPLETE,Platform hight is %d",g_stSetCableway.stSetCablewayBody.u16PlatToCableHight);
                        g_measureCtx.state =  STATE_COMPLETE;
                        //Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_DOWN);  //下降到平台
                        //Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.fLastFishPosition = g_stEncoderPara.fFishTotalSpace;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                        
                    }
                        
                }
                else    //测量未完成,则是开始测量,移动到起点距
                {   
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state =  STATE_MOVE_TO_ADJUST_POS_CAR;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                
                
            }   
            else if (currentime - g_measureCtx.u64CmdSendTime > 10000)
            {
                if(fabs( g_stEncoderPara.fCarTotalSpace - g_measureCtx.fLastCarPosition) < 1.0)//水平未动作
                {
                    LOG(LOG_DEBUG, "Horizontal motor timeout, resending command");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                        Relay_MotorBreak(RELAY_COM0_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        
                        Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 2,DETLA_BACKWARD);  //后退
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_WAIT_CAR_GOHOME;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }
            
            
        break;
        case STATE_MOVE_TO_ADJUST_POS_CAR:
        {
            g_measureCtx.currentTarget.targetCarSpace = (float)(g_stTyls_config.i32CarAdjustPos) + g_stSetCableway.stSetCablewayBody.i16StartPointDes;
            g_measureCtx.currentTarget.targetFishSpace = 0.0f; // 先不移动垂直位置
            g_measureCtx.currentTarget.tolerance = 20; // 容差
            LOG(LOG_DEBUG,"STATE_MOVE_TO_ADJUST_POS_CAR  pos is %f",g_measureCtx.currentTarget.targetCarSpace);
            // 开始移动
            uint8_t direction = fcurrentCarPosition  > g_measureCtx.currentTarget.targetCarSpace ?   DETLA_BACKWARD : DETLA_FORWARD;
            
            if(g_measureCtx.bCompleteFlag)     
            {
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,direction);  //如果是结束测量返回调整位置,则正常速度前往
            }
            else
            {
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 3,direction);  //如果是刚开始测量到调整位置,则以1/3速度前往
            }
            Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
            g_measureCtx.u64CmdSendTime = currentime;

            pthread_mutex_lock(&g_measureCtx.lock);
            g_measureCtx.state =  STATE_WAIT_MOVE_TO_ADJUST_POS_CAR;
            pthread_mutex_unlock(&g_measureCtx.lock);
            
            break;
        }
        case STATE_WAIT_MOVE_TO_ADJUST_POS_CAR:
        {

            if (position_reached(&g_measureCtx.currentTarget, MOTOR_CAR)) 
            {
                g_measureCtx.ResendCount = 0;
                LOG(LOG_DEBUG,"STATE_MOVE_TO_ADJUST_POS_CAR position_reached");
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);        //停止水平电机
                Relay_MotorBreak(RELAY_COM0_ADDR);          //刹车
                g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;
                g_measureCtx.u64LastCarStopTime = currentime;
                pthread_mutex_lock(&g_measureCtx.lock);
                if(g_measureCtx.bCompleteFlag  )    //测量完成
                {
                    if(g_measureCtx.hasVeAdcpMeasurement && !g_measureCtx.allDevicesMeasurementComplete)    //  如果有走航adcp测量,且未完成,需要再次开始走航ADCP
                    {
                        g_measureCtx.currentStartDistIndex = 0;
                        g_measureCtx.currentTarget.targetCarSpace = g_measureCtx.i32VE_ADCPStartpos + g_stSetCableway.stSetCablewayBody.i16StartPointDes ;
                        g_measureCtx.currentTarget.targetFishSpace = 0.0f; // 先不移动垂直位置
                        g_measureCtx.currentTarget.tolerance = 30; // 容差
                        LOG(LOG_DEBUG,"start ve_adcp,target pos is %f",g_measureCtx.currentTarget.targetCarSpace);
                        // 开始移动
                        
                        Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,DETLA_FORWARD);  //前进
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;
                        // 在创建新定时器前,取消旧的定时器
                        if (g_measureCtx.timeoutTimer.timer_id != -1)
                        {
                            cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                        }
                        g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );//启动超时定时器
                        g_measureCtx.state =  STATE_WAIT_CAR_MOVE_COMPLETE;
                    }
                    else        // 无走航,或者全部测量完成,如果有拉偏,就停止,等待取拉偏,如果没有拉偏,就收起铅鱼
                    {

                        g_measureCtx.state = g_stTyls_config.u8EnableMount ? STATE_COMPLETE : STATE_FISH_UP;
                            
                    }
                    
                }
                else            // 测量未完成,移动到垂直调整位置
                {
                    g_measureCtx.state =  STATE_MOVE_TO_ADJUST_POS_FISH;
                }
                
                pthread_mutex_unlock(&g_measureCtx.lock);
    
            }           
            //减速阶段
            else if(fabs( g_measureCtx.currentTarget.targetCarSpace -fcurrentCarPosition) < SPEED_DOWN_DENTENCE && !g_measureCtx.bSpeedDownFlag)
            {
                uint8_t direction = fcurrentCarPosition  > g_measureCtx.currentTarget.targetCarSpace ?   DETLA_BACKWARD : DETLA_FORWARD;
                g_measureCtx.bSpeedDownFlag = true;
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 3,direction);  //前进,减速至原速度的三分之一
            }
            else if (currentime - g_measureCtx.u64CmdSendTime > 10000)
            {
                uint8_t direction = fcurrentCarPosition  > g_measureCtx.currentTarget.targetCarSpace ?   DETLA_BACKWARD : DETLA_FORWARD;
                if(fabs( g_stEncoderPara.fCarTotalSpace -  g_measureCtx.fLastCarPosition) < 1.0)//水平未动作
                {
                    LOG(LOG_DEBUG, "Horizontal motor timeout, resending command");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                        Relay_MotorBreak(RELAY_COM0_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        
                        Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,direction);  //运动
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_WAIT_MOVE_TO_ADJUST_POS_CAR;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }

            //LOG(LOG_DEBUG,"STATE_MOVE_TO_ADJUST_POS_CAR  pos is %f",fcurrentCarPosition);
            break;
        }
        case STATE_MOVE_TO_ADJUST_POS_FISH:
        {
            g_measureCtx.currentTarget.targetCarSpace = 0;
            g_measureCtx.currentTarget.targetFishSpace = g_stTyls_config.u16FishAdjustPos; // 垂直调整位置
            g_measureCtx.currentTarget.tolerance = 10; // 容差
            g_measureCtx.ResendCount = 0;
            LOG(LOG_DEBUG,"STATE_MOVE_TO_ADJUST_POS_FISH  is %f",g_measureCtx.currentTarget.targetFishSpace);
            // 开始移动
            uint8_t direction = fcurrentfishPosition  > g_measureCtx.currentTarget.targetFishSpace ?   DETLA_UP : DETLA_DOWN;           
            if(g_measureCtx.bCompleteFlag)
            {
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);  //结束时,正常速度
            } 
            else

            {
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);  //开始时,一半的速度
            }
            Relay_MotorUnbreak(RELAY_COM1_ADDR);  //垂直驱动器取消刹车
            g_measureCtx.u64CmdSendTime = currentime;
            pthread_mutex_lock(&g_measureCtx.lock);
            g_measureCtx.state =  STATE_WAIT_MOVE_TO_ADJUST_POS_FISH;
            pthread_mutex_unlock(&g_measureCtx.lock);
            break;
        }
        case  STATE_WAIT_MOVE_TO_ADJUST_POS_FISH:
        {
            //LOG(LOG_DEBUG," fish CURRENT pos is %f,target pos is %f",fcurrentfishPosition,g_measureCtx.currentTarget.targetFishSpace);
            if (position_reached(&g_measureCtx.currentTarget, MOTOR_FISH)) 
            {
                g_measureCtx.ResendCount = 0;
                LOG(LOG_DEBUG,"STATE_MOVE_TO_ADJUST_POS_FISH position_reached");
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);        //停止垂直电机
                Relay_MotorBreak(RELAY_COM1_ADDR);          //刹车
                g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                g_measureCtx.u64LastCarStopTime = currentime;
                pthread_mutex_lock(&g_measureCtx.lock);
                if(g_measureCtx.bCompleteFlag)  //  如果是测量完毕,则到水平调整位置
                {
                    if(g_stTyls_config.u8EnableMount)       // 如果启用了拉偏,则跳转到拉偏位置
                    {
                        LOG(LOG_DEBUG,"TEST COMPLETE,NEXT STATE IS :STATE_COMPLETE");
                        g_measureCtx.state =  STATE_MOVE_TO_ADJUST_POS_CAR;
                    }
                    else
                    {
                        g_measureCtx.state =  STATE_MOVE_TO_ADJUST_POS_CAR;
                    }
                    
                }
                else    //  如果是开始,则移动到水平目标位置
                {
                    g_measureCtx.state =  STATE_MOVE_TO_START_DIST;
                }
                
                pthread_mutex_unlock(&g_measureCtx.lock);
    
            }
            //减速阶段
            else if(fabs( g_measureCtx.currentTarget.targetFishSpace -fcurrentfishPosition < SPEED_DOWN_DENTENCE )&& !g_measureCtx.bSpeedDownFlag)
            {
                uint8_t direction = fcurrentfishPosition  > g_measureCtx.currentTarget.targetFishSpace ?   DETLA_UP : DETLA_DOWN;
                g_measureCtx.bSpeedDownFlag = true;
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 3,direction);  //前进,减速至原速度的五分之一
            }

            else if (currentime - g_measureCtx.u64CmdSendTime > 5000)
            {
                uint8_t direction = fcurrentfishPosition  > g_measureCtx.currentTarget.targetFishSpace ?   DETLA_UP : DETLA_DOWN;
                if(fabs( fcurrentfishPosition -  g_measureCtx.fLastFishPosition) < 3)//垂直下降未动作
                {
                    LOG(LOG_DEBUG, "vertical motor not move,Resend vertical motor cmd");
                    if(g_measureCtx.ResendCount > 20)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                        Relay_MotorBreak(RELAY_COM1_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        LOG(LOG_DEBUG,"error,NEST state is STATE_UP_HOME");
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        if(g_measureCtx.bCompleteFlag)
                        {
                            Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);  //垂直运动
                        } 
                        else

                        {
                            Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,direction);  //垂直运动
                        }
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);  //驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_WAIT_MOVE_TO_ADJUST_POS_FISH;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }


            break;
        }

    
        case STATE_MOVE_TO_START_DIST:
            // 设置目标位置（水平位置为当前起点距,垂直位置为水面）
            LOG(LOG_DEBUG,"STATE is STATE_MOVE_TO_START_DIST,total startline num is %d,current startline num is %d",g_measureCtx.totalStartDistsNum,g_measureCtx.currentStartDistIndex);    
            if(g_measureCtx.currentStartDistIndex >= g_measureCtx.totalStartDistsNum)           // 起点距索引大于总起点距,测量完毕
            {
                 
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.hasVeAdcpMeasurement = false;
                g_measureCtx.state =  STATE_UP_GOHOME;              // 进入上升回程
                pthread_mutex_unlock(&g_measureCtx.lock);

            }
            else            // 测量未结束
            {
                pthread_mutex_lock(&g_measureCtx.lock);
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);//再次发送电机停止指令
                Relay_MotorBreak(RELAY_COM0_ADDR);  //水平驱动器刹车
                //水平目标位置 = 测线起点距 + 坐标偏移量
                if(g_measureCtx.hasVeAdcpMeasurement)
                {
                    g_measureCtx.currentTarget.targetCarSpace = (float)(g_measureCtx.i32VE_ADCPStartpos + g_stSetCableway.stSetCablewayBody.i16StartPointDes);
                }
                else
                {
                    g_measureCtx.currentTarget.targetCarSpace = (float)(g_measureCtx.startDistances[g_measureCtx.currentStartDistIndex]+ g_stSetCableway.stSetCablewayBody.i16StartPointDes) ;
                }
                
                g_measureCtx.currentTarget.targetFishSpace = 0.0f; // 先不移动垂直位置
                g_measureCtx.currentTarget.tolerance = 30; // 容差
                LOG(LOG_DEBUG,"STATE_MOVE_TO_START_DIST ,car target pos is %f",g_measureCtx.currentTarget.targetCarSpace );
                // 开始移动
                
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,DETLA_FORWARD);  //前进
                Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;
                g_measureCtx.bNCSDataRequested =false;
                // 在创建新定时器前,取消旧的定时器
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );//启动超时定时器
                LOG(LOG_DEBUG,"Next state is STATE_WAIT_CAR_MOVE_COMPLETE");
                g_measureCtx.state =  STATE_WAIT_CAR_MOVE_COMPLETE;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            
        break;
            
        case STATE_WAIT_CAR_MOVE_COMPLETE:  //等待水平移动完成
            if (position_reached(&g_measureCtx.currentTarget, MOTOR_CAR)) 
            {
                g_measureCtx.ResendCount = 0;
                LOG(LOG_DEBUG,"STATE_WAIT_CAR_MOVE_COMPLETE position_reached");
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);        //停止水平电机
                Relay_MotorBreak(RELAY_COM0_ADDR);          //刹车
                g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;
                g_measureCtx.u64LastCarStopTime = currentime;
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state =  STATE_ENSURE_CAR_STOP;
                pthread_mutex_unlock(&g_measureCtx.lock);
    
            }
            //减速阶段
            else if(fabs( g_measureCtx.currentTarget.targetCarSpace - fcurrentCarPosition) < SPEED_DOWN_DENTENCE * 2 && !g_measureCtx.bSpeedDownFlag)
            {
                g_measureCtx.bSpeedDownFlag = true;
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 3,DETLA_FORWARD);  //前进,减速至原速度的三分之一
            }
            else if(timeout_expired(&g_measureCtx.timeoutTimer))          //运动超时,收起并回到原点
            {
                g_measureCtx.ResendCount = 0;
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state =  STATE_UP_GOHOME;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            else if (currentime - g_measureCtx.u64CmdSendTime > 10000)
            {
                if(fabs( g_stEncoderPara.fCarTotalSpace -  g_measureCtx.fLastCarPosition) < 1.0)//水平未动作
                {
                    LOG(LOG_DEBUG, "Horizontal motor timeout, resending command");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                        Relay_MotorBreak(RELAY_COM0_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        
                        Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1,DETLA_FORWARD);  //前进
                        Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_WAIT_CAR_MOVE_COMPLETE;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }
            
            break;

        case STATE_ENSURE_CAR_STOP:
        {
            if(currentime - g_measureCtx.u64LastCarStopTime > 3000)
            {
                if(fabs(g_stEncoderPara.fCarTotalSpace - g_measureCtx.fLastCarPosition) > 1.0)
                {
                    Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                    Relay_MotorBreak(RELAY_COM0_ADDR);
                }

            }

            
            // 加锁访问共享数据
            pthread_mutex_lock(&g_measureCtx.lock);
            int currentIndex = g_measureCtx.currentStartDistIndex;
            
            // 边界检查
            if (currentIndex >= g_measureCtx.totalStartDistsNum) {
                LOG(LOG_ERROR, "Invalid currentStartDistIndex: %d, max is %d", currentIndex, g_measureCtx.totalStartDistsNum - 1);
                g_measureCtx.state = STATE_UP_GOHOME;   
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            
            DepthProfile* currentProfile = &g_measureCtx.depthProfiles[currentIndex];
            
            // 保护字段检查
            if (currentProfile->guard_front != 0xDEADBEEF || currentProfile->guard_back != 0xCAFEBABE) 
            {
                LOG(LOG_ERROR, "Depth profile memory corrupted! Index=%d, front=0x%08X, back=0x%08X", currentIndex, currentProfile->guard_front, currentProfile->guard_back);
                g_measureCtx.state = STATE_UP_GOHOME;  
                g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_ERROR_STATE;
                pthread_mutex_unlock(&g_measureCtx.lock);

            }
            
            pthread_mutex_unlock(&g_measureCtx.lock);
            

            LOG(LOG_DEBUG,"Has veadcp measurement ?(1 yes 0 no) %d,has ncs measurement ?(1 yes 0 no) %d",g_measureCtx.hasVeAdcpMeasurement,g_measureCtx.hasNcsMeasurement);
            
            if(g_measureCtx.bCompleteFlag && !g_measureCtx.allDevicesMeasurementComplete)//如果其他的测量完毕,只剩下走航ADCP.
            {
                
                if(g_measureCtx.hasVeAdcpMeasurement)
                {
                    g_measureCtx.currentTarget.targetFishSpace = g_stSetCableway.stSetCablewayBody.u32CableHight-g_u32waterLevel - calculate_catenary_depth(g_measureCtx.currentTarget.targetCarSpace);//缆道高度
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,DETLA_DOWN);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.adcpAdjustmentStep = 3.0f; // 每次调整3cm
                    g_measureCtx.adcpAdjustmentActive = true;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_DOWN_TO_SUFACE_PREV;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                
            }
            else//刚开始测量
            {
                
                // 有深度设备处理（可能含有NCS）
                if (g_measureCtx.hasDepthMeasurement) 
                {  
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,DETLA_DOWN);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.DepthAdjustmentStep = 3.0f; // 每次调整3cm
                    g_measureCtx.deepthAdjustmentActive = true;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    if(g_stTyls_config.u8Fish_type == TRADITION_FISH)  //传统铅鱼
                    {
                        g_measureCtx.state = STATE_DOWN_TO_SURFACE_BY_TRADITIONAL_ROTATOR;
                    }
                    else            //智能铅鱼
                    {
                        g_measureCtx.state = STATE_DOWN_TO_SURFACE_BY_DEPTH;
                    }
                    
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    
                }
                else if(g_measureCtx.hasNcsMeasurement && ! g_measureCtx.hasVeAdcpMeasurement && !g_measureCtx.hasDepthMeasurement)// 只有非接触式设备
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.hasOnlyNCSMeasurement = true;
                    g_measureCtx.state =  STATE_START_NCS;

                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else if(g_measureCtx.hasVeAdcpMeasurement&& !g_measureCtx.hasNcsMeasurement && !g_measureCtx.hasDepthMeasurement)// 只有走航ADCP
                {
                    //Start_stop_Sensor_Signal stSignal_inner;
                    //stSignal_inner.u32Element = VE_ADCP;
                    //stSignal_inner.u8Start_stop_signal = START_SIGNAL;
                    //SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                    LOG(LOG_DEBUG,"ONLY HAS VE_ADCP");
                    g_measureCtx.currentTarget.targetFishSpace = g_stSetCableway.stSetCablewayBody.u32CableHight-g_u32waterLevel - calculate_catenary_depth(g_measureCtx.currentTarget.targetCarSpace);//缆道高度
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,DETLA_DOWN);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.adcpAdjustmentStep = 3.0f; // 每次调整3cm
                    g_measureCtx.adcpAdjustmentActive = true;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_DOWN_TO_SUFACE_PREV;
                    pthread_mutex_unlock(&g_measureCtx.lock);

                }

            }
        }

        break;

        case STATE_DOWN_TO_SURFACE_BY_DEPTH:
        
            if (g_measureCtx.deepthAdjustmentActive) 
            {
                // 情况1: surface_top为真（全部没入水中）-> 需要提升
                if (g_measureCtx.surfaceSignals.surface_top  && g_measureCtx.surfaceSignals.surface_bottom ) 
                {
                    if(currentime - g_measureCtx.u64CmdSendTime > 50)
                    {
                        g_measureCtx.currentDepthDepth -= g_measureCtx.DepthAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1   ,DETLA_UP);    //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        //LOG(LOG_DEBUG, "Fish submerged, lifting to %.2f cm", g_measureCtx.currentDepthDepth);
                    }
                    
                }
                // 情况2: surface_bottom不为真（全部提出水面）-> 需要下降
                else if (!g_measureCtx.surfaceSignals.surface_top && !g_measureCtx.surfaceSignals.surface_bottom) 
                {
                    if(currentime - g_measureCtx.u64CmdSendTime > 50)
                    {
                        g_measureCtx.currentDepthDepth += g_measureCtx.DepthAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1  ,DETLA_DOWN);    //下降
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        //LOG(LOG_DEBUG, "Fish surfaced, lowering to %.2f cm", g_measureCtx.currentDepthDepth);
                    }
                    
                }
                // 情况3: 上水面 -> 在水面位置
                else if(!g_measureCtx.surfaceSignals.surface_top && g_measureCtx.surfaceSignals.surface_bottom )
                {

                    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                    Relay_MotorBreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.u64LineStartTime = currentime;
                    g_measureCtx.deepthAdjustmentActive = false;
                    g_measureCtx.fAirDraft = fcurrentfishPosition;//空高
                    // 在创建新定时器前,取消旧的定时器
                    if (g_measureCtx.timeoutTimer.timer_id != -1)
                    {
                        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                    }

                    int currentIndex = g_measureCtx.currentStartDistIndex;
                    int Derthcount = currentProfile->count;
                    // 设置第一个深度目标
                    depthIndex = g_measureCtx.currentDepthIndexes[currentIndex];
                    LOG(LOG_DEBUG, "currentIndex  = %d,currentProfile[%d].count = %d",currentIndex,currentIndex,currentProfile->count);
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    
                    // 边界检查
                    if (depthIndex >= Derthcount) {
                        LOG(LOG_ERROR, "Invalid depthIndex: %d, max is %d", depthIndex, Derthcount - 1);
                        return;
                    }
                    
                    for(int i = 0;i< Derthcount;i++)
                    {
                        LOG(LOG_DEBUG, "LINE %d depthIndex:%d,depth:%d",g_measureCtx.currentStartDistIndex,depthIndex,currentProfile->stDeepthPara[i].u8Deepth);
                    }
                    
                    
                    //计算当前入水深度
                    g_measureCtx.fInwaterDepth = currentProfile->stDeepthPara[depthIndex].u8Deepth * (g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[currentIndex]) / 10;
                    //铅鱼目标深度 = 水内的深度+ 空高
                    g_measureCtx.currentTarget.targetFishSpace = g_measureCtx.fInwaterDepth  + g_measureCtx.fAirDraft ;
                    g_measureCtx.currentTarget.tolerance = 15.0f;
                    LOG(LOG_DEBUG, "Current  depth is %d,inwaterdepth is %f,currentTarget.targetFishSpace = %f",currentProfile->stDeepthPara[depthIndex].u8Deepth,g_measureCtx.fInwaterDepth, g_measureCtx.currentTarget.targetFishSpace);
                    uint8_t direction = fcurrentfishPosition > g_measureCtx.currentTarget.targetFishSpace ? DETLA_UP : DETLA_DOWN;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,direction);    ///使电机下降
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.fLastFishPosition = fcurrentfishPosition;                        
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64LineStartTime = currentime;
                    if(g_measureCtx.hasNcsMeasurement)//到达水面,有NCS的话启动ncs测量
                    {
                        Start_stop_Sensor_Signal stsignal;
                        stsignal.u32Element = NCS;
                        stsignal.u8Start_stop_signal = START_SIGNAL;
                        SendSensorStartStopSignal(SD_DRIVE_ID,SD_CAR_ID,stsignal);
                        currentDevices = currentDevices | NCS; 
                    }

                    g_measureCtx.state =  STATE_DESCEND_TO_DEPTH;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    break;    
                }
            }
        break;

        case STATE_DOWN_TO_SURFACE_BY_TRADITIONAL_ROTATOR:
            if (g_measureCtx.deepthAdjustmentActive) 
            {   
                if (!g_measureCtx.surfaceSignals.surface_top ) 
                {
                    if(currentime - g_measureCtx.u64CmdSendTime > 50)
                    {
                        g_measureCtx.currentDepthDepth += g_measureCtx.DepthAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1  ,DETLA_DOWN);    //下降
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        //LOG(LOG_DEBUG, "Fish surfaced, lowering to %.2f cm", g_measureCtx.currentDepthDepth);
                    }
                    
                }        
                //传统铅鱼,只有一个水面信号,只要判断水面信号到了就停止
                else if(g_measureCtx.surfaceSignals.surface_top)
                {

                    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                    Relay_MotorBreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.u64LineStartTime = currentime;
                    g_measureCtx.deepthAdjustmentActive = false;
                    g_measureCtx.fAirDraft = fcurrentfishPosition;//空高
                    // 在创建新定时器前,取消旧的定时器
                    if (g_measureCtx.timeoutTimer.timer_id != -1)
                    {
                        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                    }

                    int currentIndex = g_measureCtx.currentStartDistIndex;
                    int Derthcount = currentProfile->count;
                    // 设置第一个深度目标
                    depthIndex = g_measureCtx.currentDepthIndexes[currentIndex];
                    LOG(LOG_DEBUG, "currentIndex  = %d,currentProfile[%d].count = %d",currentIndex,currentIndex,currentProfile->count);
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    
                    // 边界检查
                    if (depthIndex >= Derthcount) {
                        LOG(LOG_ERROR, "Invalid depthIndex: %d, max is %d", depthIndex, Derthcount - 1);
                        return;
                    }
                    
                    for(int i = 0;i< Derthcount;i++)
                    {
                        LOG(LOG_DEBUG, "LINE %d depthIndex:%d,depth:%d",g_measureCtx.currentStartDistIndex,depthIndex,currentProfile->stDeepthPara[i].u8Deepth);
                    }
                    
                    
                    //计算当前入水深度
                    g_measureCtx.fInwaterDepth = currentProfile->stDeepthPara[depthIndex].u8Deepth * (g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[currentIndex]) / 10;
                    //铅鱼目标深度 = 水内的深度+ 空高
                    g_measureCtx.currentTarget.targetFishSpace = g_measureCtx.fInwaterDepth  + g_measureCtx.fAirDraft ;
                    g_measureCtx.currentTarget.tolerance = 15.0f;
                    LOG(LOG_DEBUG, "Current  depth is %d,inwaterdepth is %f,currentTarget.targetFishSpace = %f",currentProfile->stDeepthPara[depthIndex].u8Deepth,g_measureCtx.fInwaterDepth, g_measureCtx.currentTarget.targetFishSpace);
                    uint8_t direction = fcurrentfishPosition > g_measureCtx.currentTarget.targetFishSpace ? DETLA_UP : DETLA_DOWN;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 2,direction);    ///使电机下降
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.fLastFishPosition = fcurrentfishPosition;                        
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64LineStartTime = currentime;
                    if(g_measureCtx.hasNcsMeasurement)//到达水面,有NCS的话启动ncs测量
                    {
                        Start_stop_Sensor_Signal stsignal;
                        stsignal.u32Element = NCS;
                        stsignal.u8Start_stop_signal = START_SIGNAL;
                        SendSensorStartStopSignal(SD_DRIVE_ID,SD_CAR_ID,stsignal);
                        currentDevices = currentDevices | NCS; 
                        g_radar_measuring = 1;
                        g_measureCtx. u8AutoMeasureFlag = 1;    //  自动测量标志置1
                        
                    }

                    g_measureCtx.state =  STATE_DESCEND_TO_DEPTH;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    
                }
            }
        

        break;

    
        case STATE_START_NCS:   //开始NCS测量
            LOG(LOG_DEBUG, "STATE_START_NCS");
            // 发送NCS测量命令给主机B
            pthread_mutex_lock(&g_measureCtx.lock);
              
            max_time_ms = get_depth_measurement_timeout(NCS, &g_measureCtx.measure_time); 
            stStart_stopSig = Get_Start_stopPara(g_measureCtx.startDistances[lineIndex],0,NCS,START_SIGNAL);
                    

            // 创建测量记录
            int32_t start_distance = g_measureCtx.startDistances[lineIndex];
            g_measureCtx.u64RecordTime = currentime;
            create_measurement_records_from_element_mask(   g_stEncoderPara.fCarTotalSpace,  // 当前水平位置
                                                            0,  // NCS没有深度
                                                            NCS,
                                                            start_distance,
                                                            g_measureCtx.currentWaterLevel,
                                                            &g_measureCtx.measure_time
                                                        );
           
            g_measureCtx. u8AutoMeasureFlag = 1;                        //  自动测量标志置1
            g_measureCtx. i32MeasureStartDistence = start_distance;     //上报用的起点距
            create_task_thread(StartRadarTask, NULL);                   // 启动雷达测量任务
            // 清空雷达数据缓存
            memset(&g_stRadar_Manager, 0, sizeof(g_stRadar_Manager));
            // 清空测流历时显示（可选）
            ReportToTouchScreen(CTRL_RADAR_MEASURE_TIME, "0");
            // 在创建新定时器前,取消旧的定时器
            if (g_measureCtx.timeoutTimer.timer_id != -1)
            {
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
            } 
            // 启动NCS测量超时计时器

            g_measureCtx.timeoutTimer = start_timeout_timer(g_stMeasureTime.u16Ncs * 1500);
            
            LOG(LOG_DEBUG, "NCS measurement started at start distance: %.2f m", g_measureCtx.startDistances[g_measureCtx.currentStartDistIndex]);
            
            g_measureCtx.u64LineStartTime = currentime;
            g_measureCtx.state =  STATE_WAIT_NCS_DATA;
            g_measureCtx.stDataReceivedFlag.ncsDataReceived = false;
            pthread_mutex_unlock(&g_measureCtx.lock);
        break;
            
        case STATE_WAIT_NCS_DATA:
            // 检查是否收到NCS数据
            
            if (g_measureCtx.stDataReceivedFlag.ncsDataReceived  || timeout_expired(&g_measureCtx.timeoutTimer) )
            {
                g_radar_measuring = 0;
                if(!timeout_expired(&g_measureCtx.timeoutTimer))
                {
                    LOG(LOG_DEBUG, "NCS data received for start distance: %.2f m", g_measureCtx.startDistances[g_measureCtx.currentStartDistIndex]);
                     
                    // 重置标志    
                    g_measureCtx.stDataReceivedFlag.ncsDataReceived = false;
                    
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                else if(g_measureCtx.stDataReceivedFlag.ncsDataReceived)
                {
                    LOG(LOG_DEBUG, "NCS data timeout for start distance: %.2f m", g_measureCtx.startDistances[g_measureCtx.currentStartDistIndex]);
                    g_measureCtx.stDataReceivedFlag.ncsDataReceived = false;
                }
                RequestMeasurementData_Inner(NCS,g_measureCtx.u64LineStartTime,currentime);
                g_measureCtx.currentStartDistIndex++;
                pthread_mutex_lock(&g_measureCtx.lock);
                if(g_measureCtx.hasOnlyNCSMeasurement)
                {
                    
            
                    if (g_measureCtx.currentStartDistIndex < g_measureCtx.totalStartDistsNum) 
                    {
                        
                        g_measureCtx.state =  STATE_MOVE_TO_START_DIST;
                        
                    } 
                    else 
                    {

                        g_measureCtx.u64CmdSendTime = currentime;
                        LOG(LOG_DEBUG, "NCS measurement completed,next state: STATE_UP_GOHOME,now ask final data");
                        g_measureCtx.state =STATE_ASK_FINAL_NCS_DATA;
                        //发送请求全部数据
                        
                    }
                }
                pthread_mutex_unlock(&g_measureCtx.lock);
            
                    //sned_sensor_timeout(NCS);       //发送传感器超时
  
            }
  
        break; 
        case STATE_ASK_FINAL_NCS_DATA:
        if(currentime - g_measureCtx.u64CmdSendTime > 10 * 1000)
        {
            pthread_mutex_lock(&g_measureCtx.lock);          
            SendAskFinalData( NCS ,SD_DRIVE_ID,SD_CAR_ID);//请求所有数据
            g_measurementRecordManager.bRequestfinal_data_NCS = true;
            g_measureCtx.state =  STATE_UP_GOHOME;
            pthread_mutex_unlock(&g_measureCtx.lock);
        }

        break;   
            
        case STATE_DOWN_TO_SUFACE_PREV:     //走航ADCP,下降到水面
            
            if (g_measureCtx.adcpAdjustmentActive) 
            {
                // 情况1: surface_top为真（ADCP全部没入水中）-> 需要提升
                if (g_measureCtx.surfaceSignals.surface_top  && g_measureCtx.surfaceSignals.surface_bottom ) 
                {
                    if(currentime - g_measureCtx.u64CmdSendTime > 50)
                    {
                        g_measureCtx.currentAdcpDepth -= g_measureCtx.adcpAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1  ,DETLA_UP);    //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        LOG(LOG_INFO, "ADCP submerged, lifting to %.2f cm", g_measureCtx.currentAdcpDepth);
                    }
                    
                }
                // 情况2: surface_bottom不为真（ADCP全部提出水面）-> 需要下降
                else if (!g_measureCtx.surfaceSignals.surface_top && !g_measureCtx.surfaceSignals.surface_bottom) 
                {
                    if(currentime - g_measureCtx.u64CmdSendTime > 50)
                    {
                        g_measureCtx.currentAdcpDepth += g_measureCtx.adcpAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 ,DETLA_DOWN);    //下降
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);
                        g_measureCtx.u64CmdSendTime = currentime;
                        LOG(LOG_INFO, "ADCP surfaced, lowering to %.2f cm", g_measureCtx.currentAdcpDepth);
                    }
                    
                }
                // 情况3: 上水面 -> ADCP在水面位置
                else if(! g_measureCtx.surfaceSignals.surface_top && g_measureCtx.surfaceSignals.surface_bottom )
                {
                    g_measureCtx.u8MeasureState = 	MEASURE_START ;
                    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                    Relay_MotorBreak(RELAY_COM1_ADDR);
                    
                    Start_stop_Sensor_Signal stSignal_inner;
                    stSignal_inner.u32Element = VE_ADCP;
                    stSignal_inner.u8Start_stop_signal = START_SIGNAL;
                    SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                    

                    // 创建VE_ADCP测量记录
                    if (g_measureCtx.hasVeAdcpMeasurement) 
                    
                    {
                        uint32_t start_distance = g_measureCtx.startDistances[lineIndex];
                        create_measurement_records_from_element_mask(
                            g_measureCtx.currentTarget.targetCarSpace,
                            0,  // 水面测量,深度为0
                            VE_ADCP,
                            start_distance,
                            g_measureCtx.currentWaterLevel,
                            &g_measureCtx.measure_time
                        );
                        g_measureCtx.u64RecordTime = currentime;
                        g_measureCtx.u64LastRequestVE_ADCP_single_time = currentime;
                    }
                    g_measureCtx.adcpAdjustmentActive = false;
                    // 在创建新定时器前,取消旧的定时器
                    if (g_measureCtx.timeoutTimer.timer_id != -1)
                    {
                        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                    }
                    g_measureCtx.timeoutTimer = start_timeout_timer(60000);// 60S超时
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.currentAdcpDepth = fcurrentfishPosition;
                    g_measureCtx.ResendCount = 0;
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.u64LineStartTime = currentime;
                    g_measureCtx.state =  STATE_WAIT_VE_ADCP_STARTFLAG;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                    LOG(LOG_DEBUG, "ADCP at proper depth: %.2f cm,next state is STATE_WAIT_VE_ADCP_STARTFLAG", g_measureCtx.currentAdcpDepth);
                    break;
                    // 保持当前深度
                    
                }

            }
        break;
        case STATE_DESCEND_TO_DEPTH:    //下降到测量深度
            
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_FISH)) 
            {
                LOG(LOG_DEBUG, "STATE_DESCEND_TO_DEPTH reach target");
                g_measureCtx.ResendCount = 0;
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                g_measureCtx.u64LastFishStopTime = currentime;
                // 获取当前深度启用的设备
                depthIndex = g_measureCtx.currentDepthIndexes[lineIndex];
                currentDevices = currentProfile->stDeepthPara[depthIndex].u32Element;
                g_measureCtx.currentElement = currentDevices;
                g_measureCtx.u8MeasureDepth = currentProfile->stDeepthPara[depthIndex].u8Deepth;
                if(currentDevices & ROTATOR)
                {
                    create_task_thread(StartRotatorTask, NULL);
                    
                }
                LOG(LOG_DEBUG, "STATE_DESCEND_TO_DEPTH depthIndex %d currentDevices: %d",depthIndex, currentDevices);  
                max_time_ms = get_depth_measurement_timeout(currentDevices, &g_measureCtx.measure_time);      //获取最大测量时间,以最长的传感器测量时间为准
                uint32_t current_element = currentProfile->stDeepthPara[depthIndex].u32Element;
                LOG(LOG_DEBUG, "current_element: %d,current device is %d",current_element,currentDevices);
                uint32_t start_distance = g_measureCtx.startDistances[lineIndex];
                //创建当前位置的要素记录
                create_measurement_records_from_element_mask(
                                        fcurrentCarPosition + g_stSetCableway.stSetCablewayBody.i16StartPointDes,
                                        currentProfile->stDeepthPara[depthIndex].u8Deepth,
                                        currentDevices & (~VE_ADCP),
                                        start_distance,
                                        g_measureCtx.currentWaterLevel,
                                        &g_measureCtx.measure_time);
                g_measureCtx.u64RecordTime = currentime;
                
                // 获取并启动超时计时器,在创建新定时器前,取消旧的定时器
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }

                // 创建新的超时定时器
                g_measureCtx.timeoutTimer = start_timeout_timer(max_time_ms);
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state =  STATE_WAIT_DEPTH_DATA;
                LOG(LOG_DEBUG, "NEXT STATE_WAIT_DEPTH_DATA");
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            //减速阶段
            else if(g_measureCtx.currentTarget.targetFishSpace - fcurrentfishPosition  < SPEED_DOWN_DENTENCE * 2 && !g_measureCtx.bSpeedDownFlag)
            {
                g_measureCtx.bSpeedDownFlag = true;
                Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 3,DETLA_DOWN);  //前进,减速至原速度的三分之一
            }
            
            else if (currentime - g_measureCtx.u64CmdSendTime > 3000)
            {
                if(fabs( fcurrentfishPosition -  g_measureCtx.fLastFishPosition) < 2.0)//垂直下降未动作
                {
                    LOG(LOG_DEBUG, "vertical motor not move,Resend vertical motor cmd");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                        Relay_MotorBreak(RELAY_COM1_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        uint8_t direction = fcurrentfishPosition > g_measureCtx.currentTarget.targetFishSpace ? DETLA_UP : DETLA_DOWN;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);  //垂直运动
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);  //水平驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_DESCEND_TO_DEPTH;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }
        break;
            
        case STATE_WAIT_DEPTH_DATA:

            currentDevices = g_measureCtx.devices[g_measureCtx.currentStartDistIndex] & (MUDS | ROTATOR | TEMPRATURE | ADCP | NCS);
            if (/* AllDataReceived(currentDevices, &g_measureCtx.stDataReceivedFlag) ||  */timeout_expired(&g_measureCtx.timeoutTimer)) 
            {    
                // 检查是否超时
                if (timeout_expired(&g_measureCtx.timeoutTimer)) 
                {
                    if(currentDevices & ROTATOR)
                    {
                        create_task_thread(StopRotatorTask, NULL);
                    }
                    if(g_measureCtx.hasNcsMeasurement && !g_measureCtx.bNCSDataRequested)
                    {
                        RequestMeasurementData_Inner(NCS,g_measureCtx.u64LineStartTime,currentime);
                        g_measureCtx.bNCSDataRequested = true;
                    }
                    
                    // 超时处理
                    LOG(LOG_WARNING, "Measurement timeout, not all data received. continue to next depth.Devices: 0x%04X", currentDevices);
                    
                } 
                else
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer); //取消超时定时器
                }
                
                memset(&g_measureCtx.stDataReceivedFlag, 0, sizeof(DataReceivedFlag));   
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.currentDepthIndexes[lineIndex]++;  // 当前深度索引加1
                depthIndex = g_measureCtx.currentDepthIndexes[lineIndex];
                pthread_mutex_unlock(&g_measureCtx.lock);
                // 检查是否还有更多深度需要测量
                if (depthIndex < currentProfile->count) 
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.fInwaterDepth = currentProfile->stDeepthPara[depthIndex].u8Deepth * (g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[lineIndex]) / 10;   // 计算当前入水深度    
                    g_measureCtx.fInwaterDepth = g_measureCtx.fInwaterDepth < g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[lineIndex] ? g_measureCtx.fInwaterDepth : g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[lineIndex];
                    g_measureCtx.currentTarget.targetFishSpace = g_measureCtx.fInwaterDepth + g_measureCtx.fAirDraft;
                    LOG(LOG_DEBUG, "Current  depth is %d,inwaterdepth is %f,currentTarget.targetFishSpace = %f",currentProfile->stDeepthPara[depthIndex].u8Deepth,g_measureCtx.fInwaterDepth, g_measureCtx.currentTarget.targetFishSpace);
                    uint8_t direction = g_measureCtx.currentTarget.targetFishSpace > fcurrentfishPosition ? DETLA_DOWN :DETLA_UP  ;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,direction);    ///使电机下降
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                    
                    // 下降到下一个深度
                    
                    g_measureCtx.state =  STATE_DESCEND_TO_DEPTH;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                } 
                else 
                {
                    //水面上50cm目标位置：当前位置 - 入水深度  + 50

                    float fInwaterDepth = currentProfile->stDeepthPara[depthIndex - 1].u8Deepth * (g_measureCtx.currentWaterLevel - g_measureCtx.u32RiverBedElevation[lineIndex]) / 10;   // 计算当前入水深度
                    g_measureCtx.currentTarget.targetFishSpace = fcurrentfishPosition - fInwaterDepth - 200;
                    g_measureCtx.currentTarget.tolerance = 10;
                    LOG(LOG_DEBUG,"fInwaterDepth: %f,g_measureCtx.currentTarget.targetFishSpace,",g_measureCtx.fInwaterDepth,g_measureCtx.currentTarget.targetFishSpace);
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,DETLA_UP);    //使电机上升
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.u64LineStopTime = currentime;
                    g_measureCtx.ResendCount = 0;
                    g_measureCtx.fLastFishPosition = fcurrentfishPosition;
                    // 获取并启动超时计时器
                    // 在创建新定时器前,取消旧的定时器
                    if (g_measureCtx.timeoutTimer.timer_id != -1)
                    {
                        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                    }
                    g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );
                    // 所有深度测量完成,开始上升
                    pthread_mutex_lock(&g_measureCtx.lock);
                    LOG(LOG_DEBUG, "next STATE_UP_TO_ABOVE_WAIER_50");
                    g_measureCtx.state =  STATE_UP_TO_ABOVE_WAIER_50;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
            }
            else if(currentime  - g_measureCtx.u64LastFishStopTime > 3000)//3秒内铅鱼电机未停
            {
                if( fabs( g_measureCtx.fLastFishPosition - fcurrentfishPosition) > 1.0f )
                {
                    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                    Relay_MotorBreak(RELAY_COM1_ADDR);
                }
            }
            
            
  
        break;
        case STATE_UP_TO_ABOVE_WAIER_50:    //  上升到水面上50公分
        // ========== 新增：上升过程中长时间未收到转子数据,强制认为已出水 ==========
            if (get_vertical_motion_direction() == -1) // 电机正在上升
            {  
                uint64_t time_since_last_rotator = currentime - g_measureCtx.last_rotator_data_time_ms;
                if (time_since_last_rotator > 5000) {  // 5秒未收到转子数据
                    if (g_stDIStatusFlag.u8UP_WaterSurface_flag == 1) 
                    {
                        LOG(LOG_WARNING, "No rotator data for %llu ms while ascending -> force water left",
                            time_since_last_rotator);
                        g_stDIStatusFlag.u8UP_WaterSurface_flag = 0;
                        g_stFishWaterStatus.u8Up_surface_status = 0;
                    }
                }
            }
            
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_FISH) )
            { 

                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock); 
                currentDevices = g_measureCtx.devices[g_measureCtx.currentStartDistIndex-1] & (MUDS | ROTATOR | TEMPRATURE | ADCP );
                LOG(LOG_DEBUG, "Fish arrrved at up surface 100cm,currentDevices: %x", currentDevices);
                RequestMeasurementData_Inner(currentDevices,g_measureCtx.u64LineStartTime,currentime);//请求深度数据
                g_measureCtx.ResendCount = 0;
                g_measureCtx.u64CmdSendTime = currentime;      
                g_measureCtx.state =  STATE_REQUEST_DEPTH_DATA;
                pthread_mutex_unlock(&g_measureCtx.lock);   
                break;
                

            }
            else if (timeout_expired(&g_measureCtx.timeoutTimer)) 
            {
                g_measureCtx.ResendCount = 0;
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock); 
                g_measureCtx.currentStartDistIndex++;
                if (g_measureCtx.currentStartDistIndex < g_measureCtx.totalStartDistsNum)    // 还有起点距需要处理
                {
                    LOG(LOG_DEBUG, "next STATE_MOVE_TO_START_DIST");
                    g_measureCtx.state =  STATE_MOVE_TO_START_DIST;
                    
                } 
                else        // 所有起点距处理完成
                {
                    
                    LOG(LOG_DEBUG, "next STATE_UP_GOHOME");
                    SendAskFinalData(NCS,SD_DRIVE_ID,SD_FISH_ID);//请求非接触式最终数据
                    g_measureCtx.state =  STATE_UP_GOHOME;
                    
                }
                pthread_mutex_unlock(&g_measureCtx.lock);
                // 超时处理
                //LOG(LOG_WARNING, "Measurement timeout, not all data received. continue to next depth.Devices: 0x%04X", currentDevices);
                
            }
            if (currentime - g_measureCtx.u64CmdSendTime > 5000)
            {
                if(fabs( fcurrentfishPosition -  g_measureCtx.fLastFishPosition) < 3)//垂直未动作
                {
                    LOG(LOG_DEBUG, "vertical motor not move,Resend vertical motor cmd");
                    if(g_measureCtx.ResendCount > 3)
                    {
                        g_measureCtx.ResendCount = 0;
                        Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                        Relay_MotorBreak(RELAY_COM1_ADDR);
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.is_StartedFlag = false;
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    else
                    {
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1,DETLA_UP);  //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);  //水平驱动器取消刹车
                        pthread_mutex_lock(&g_measureCtx.lock);
                        g_measureCtx.u64CmdSendTime = currentime;
                        g_measureCtx.state = STATE_UP_TO_ABOVE_WAIER_50;
                        g_measureCtx.ResendCount ++;
                        pthread_mutex_unlock(&g_measureCtx.lock);
                    }
                    
                }
            }

            break;

        case STATE_REQUEST_DEPTH_DATA:
            
            if(currentime - g_measureCtx.u64CmdSendTime > 30000)
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag || g_measureCtx.ResendCount > MAX_RETRY_COUNT) 
                {
                    if(g_measureCtx.ResendCount > MAX_RETRY_COUNT)
                    {
                        LOG(LOG_WARNING, "RequestMeasurementData_Inner Fail after %d count,change to next state ", MAX_RETRY_COUNT);
                    }
                    else if(successFlag)
                    {
                        LOG(LOG_DEBUG, "RequestMeasurementData_Inner Success,change to next state ");
                    }
                    g_measureCtx.ResendCount = 0;
                    // 移动到下一个起点距
                    g_measureCtx.currentStartDistIndex++;
                    if (g_measureCtx.currentStartDistIndex < g_measureCtx.totalStartDistsNum)    // 还有起点距需要处理
                    {
                        LOG(LOG_DEBUG, "now state STATE_REQUEST_DEPTH_DATA ,next state STATE_MOVE_TO_START_DIST");
                        g_measureCtx.state =  STATE_MOVE_TO_START_DIST;
                        
                    } 
                    else        // 所有起点距处理完成
                    {
                        
                        
                        currentDevices = g_measureCtx.devices[g_measureCtx.currentStartDistIndex-1] & (MUDS | ROTATOR | TEMPRATURE | ADCP );
                        SendAskFinalData(currentDevices,SD_DRIVE_ID,SD_FISH_ID);//请求非接触式最终数据
                        g_measurementRecordManager.bRequestfinal_data_NCS = true;
                        g_measurementRecordManager.bRequestfinal_data_MUDS = true;
                        g_measurementRecordManager.bRequestfinal_data_ROTATOR = true;
                        g_measurementRecordManager.bRequestfinal_data_DOPPLER = true;
                        g_measurementRecordManager.bRequestfinal_data_TEMP = true;
                        g_measureCtx.u64CmdSendTime = currentime;
                        LOG(LOG_DEBUG, "now state STATE_REQUEST_DEPTH_DATA,all line measured, next state STATE_UP_GOHOME");
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        
                    }
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else
                {
                    currentDevices = g_measureCtx.devices[g_measureCtx.currentStartDistIndex-1] & (MUDS | ROTATOR | TEMPRATURE | ADCP | NCS);
                    RequestMeasurementData_Inner(currentDevices,g_measureCtx.u64LineStartTime,currentime);//请求深度数据
                    g_measureCtx.ResendCount ++;
                    g_measureCtx.state =  STATE_REQUEST_DEPTH_DATA;

                }
                
            }
        

        break;
            
        case STATE_ASCEND_TO_SURFACE:
            LOG(LOG_DEBUG, "STATE_ASCEND_TO_SURFACE");
            // 设置目标位置（保持水平位置,垂直位置到水面）
                       
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_FISH)) //此时铅鱼已经到达水面
            {
                // 检查是否需要走航ADCP测量
                if (g_measureCtx.devices[g_measureCtx.currentStartDistIndex] & VE_ADCP) 
                {
                    // 保持在水面位置,给铅鱼主机发送启动adcp标志
                    
                    max_time_ms = get_depth_measurement_timeout(currentDevices, &g_measureCtx.measure_time);      //获取最大测量时间,以最长的传感器测量时间为准
                    stStart_stopSig = Get_Start_stopPara(g_measureCtx.startDistances[lineIndex],currentProfile->stDeepthPara[depthIndex].u8Deepth,currentDevices & (VE_ADCP),START_SIGNAL);    

                    //send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID, stStart_stopSig);  //给小车主机发送走航ADCP启动信号

                    create_measurement_records_from_element_mask(
                            g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,  // 当前水平位置
                            stStart_stopSig.u8Deepth,           // 深度
                            stStart_stopSig.u32Element,         // 要素掩码
                            g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,   // 起点距
                            stStart_stopSig.u32WaterLevel,      // 水位
                            &g_measureCtx.measure_time       // 测量时间配置
                        );
                    
                    g_measureCtx.u64RecordTime = currentime;
    
                    // 在创建新定时器前,取消旧的定时器
                    if (g_measureCtx.timeoutTimer.timer_id != -1)
                    {
                        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                    }
                    g_measureCtx.timeoutTimer = start_timeout_timer(60000);// 60S超时
                    pthread_mutex_lock(&g_measureCtx.lock); 
                    g_measureCtx.state =  STATE_WAIT_VE_ADCP_STARTFLAG;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                } 
                else 
                {
                    // 移动到下一个起点距
                    pthread_mutex_lock(&g_measureCtx.lock); 
                    g_measureCtx.currentStartDistIndex++;
                    if (g_measureCtx.currentStartDistIndex < g_measureCtx.totalStartDistsNum) 
                    {
                        
                        g_measureCtx.state =  STATE_MOVE_TO_START_DIST;
                        
                    } 
                    else 
                    {
                        
                        g_measureCtx.state =  STATE_UP_GOHOME;
                        
                    }
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
            }
            
        break;
        case STATE_WAIT_VE_ADCP_STARTFLAG:  // 等待VE ADCP开始标志
            //LOG(LOG_DEBUG, "STATE_WAIT_VE_ADCP_STARTFLAG");
            if(currentime - g_measureCtx.u64CmdSendTime  > 5000)     //5秒等待
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag )
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_START_VE_ADCP;
                    g_measureCtx.ResendCount = 0;
                    LOG(LOG_DEBUG, "WAIT_VE_ADCP_STARTFLAG Success,change to STATE_START_VE_ADCP");
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else if( g_measureCtx.ResendCount > MAX_RETRY_COUNT * 6) 
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.bCompleteFlag = true;
                    g_measureCtx.allDevicesMeasurementComplete = true;
                    g_measureCtx.state =  STATE_UP_GOHOME;
                    LOG(LOG_ERROR, "START ADCP ERROR");
                    SendExecutionResult(ADD_MEASURE,g_u32CommansSeri,ERROR,START_SENSOR_ERROR,SD_DRIVE_ID,SD_RTU_ID);
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else
                {
                    Start_stop_Sensor_Signal stSignal_inner;
                    stSignal_inner.u32Element = VE_ADCP;
                    stSignal_inner.u8Start_stop_signal = START_SIGNAL;
                    // 发送数据包
                    SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                    g_measureCtx.u64CmdSendTime = currentime;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_WAIT_VE_ADCP_STARTFLAG;
                    g_measureCtx.ResendCount ++;
                    LOG(LOG_DEBUG, "WAIT_VE_ADCP_STARTFLAG Resend,count:%d",g_measureCtx.ResendCount);
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
            }
            
            
        break;
        
       
        case STATE_START_VE_ADCP:
            LOG(LOG_DEBUG, "STATE_START_VE_ADCP");
            // 设置初始ADCP深度（水面位置）
            g_measureCtx.currentAdcpDepth = 0.0f;
            
            // 设置ADCP调整参数
            g_measureCtx.adcpAdjustmentStep = 3.0; // 每次调整3cm
            g_measureCtx.adcpAdjustmentActive = true;
            if (fcurrentCarPosition >= g_measureCtx.i32VE_ADCPEndpos) 
            {
                // 往测量完成
                pthread_mutex_lock(&g_measureCtx.lock);
                LOG(LOG_DEBUG, "NEXT STATE_VE_ADCP_MOVE_BACK");
                g_measureCtx.state =  STATE_VE_ADCP_MOVE_BACK;
                pthread_mutex_unlock(&g_measureCtx.lock);
            } 
            else 
            {
                 
                lastCarPosition = g_measureCtx.currentTarget.targetCarSpace;
                // 设置水平移动目标
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.currentTarget.targetCarSpace = (float)g_measureCtx.i32VE_ADCPEndpos + g_stSetCableway.stSetCablewayBody.i16StartPointDes;
                LOG(LOG_DEBUG, "STATE_START_VE_ADCP targetCarSpace = %f,g_measureCtx.i32VE_ADCPEndpos is %f", g_measureCtx.currentTarget.targetCarSpace,(float)g_measureCtx.i32VE_ADCPEndpos);
                g_measureCtx.currentTarget.tolerance = 50.0;
                pthread_mutex_unlock(&g_measureCtx.lock);
                
                
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 6,DETLA_FORWARD);    //前进
                Relay_MotorUnbreak(RELAY_COM0_ADDR);
                g_measureCtx.u64CmdSendTime = currentime;
                // 在创建新定时器前,取消旧的定时器
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT * 3);// 90分钟超时
                g_measureCtx.initialCarPosition = g_stEncoderPara.fCarTotalSpace;
                g_measureCtx.initialCatenaryDepth = calculate_catenary_depth(g_measureCtx.initialCarPosition);
                g_measureCtx.initialAdcpDepth = fcurrentfishPosition;

                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state =  STATE_MOVE_WITH_VE_ADCP;
                g_measureCtx.u64RecordTime = currentime;
                LOG(LOG_DEBUG, "next STATE_MOVE_WITH_VE_ADCP");
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            
        break;
            
        case STATE_MOVE_WITH_VE_ADCP:
            // 1. 检查是否到达水平目标位置
            
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_CAR) || timeout_expired(&g_measureCtx.timeoutTimer)) 
            {

                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                mSleep(10);

                Detla_motor_Stop(MOTOR_FISH,SPEED_1);                
                Relay_MotorBreak(RELAY_COM1_ADDR);
                // 停止ADCP测量
                g_measureCtx.u8MeasureState = MEASURE_IDLE ;       //  设置测量状态为空闲
                uint64_t u64StopTime = getCurrentTimeMs();
                update_measurement_end_time_by_element_mask(VE_ADCP, u64StopTime);
            
                g_measureCtx.adcpAdjustmentActive = false;
                if(g_stTyls_config.u8AdcpRawMode == 0)  //  非原始数据模式
                {
                    SendAskFinalData(VE_ADCP,SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                }
                g_measureCtx.fLastCarPosition = g_stEncoderPara.fCarTotalSpace;

                if (g_measureCtx.hasVeAdcpMeasurement) 
                {
                    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = true;
                
                }
                
                g_measureCtx.u64LastRequestVE_ADCPTime  = currentime;
                // 开始返回测量
                pthread_mutex_lock(&g_measureCtx.lock);
                LOG(LOG_DEBUG, "next STATE_VE_ADCP_MOVE_BACK");
                g_measureCtx.state =  STATE_VE_ADCP_MOVE_BACK;
                g_measureCtx.adcp_go_endtime = currentime;
                 pthread_mutex_unlock(&g_measureCtx.lock);   
                if(!timeout_expired(&g_measureCtx.timeoutTimer))
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);   
                }
                
                break;
            }
            else 
            {
                if (currentime - g_measureCtx.u64CmdSendTime > 5000)
                {
                    if(fabs( g_stEncoderPara.fCarTotalSpace - g_measureCtx.fLastCarPosition) < 1.0)//水平未动作
                    {
                        LOG(LOG_DEBUG, "Horizontal motor timeout, resending command");
                        if(g_measureCtx.ResendCount > 3)
                        {
                            g_measureCtx.ResendCount = 0;
                            Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                            Relay_MotorBreak(RELAY_COM0_ADDR);
                            pthread_mutex_lock(&g_measureCtx.lock);
                            g_measureCtx.state =  STATE_UP_GOHOME;
                            pthread_mutex_unlock(&g_measureCtx.lock);
                        }
                        else
                        {
                            Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1/ 6,DETLA_FORWARD);  //前进
                            Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                            pthread_mutex_lock(&g_measureCtx.lock);
                            g_measureCtx.u64CmdSendTime = currentime;
                            g_measureCtx.state = STATE_MOVE_WITH_VE_ADCP;
                            g_measureCtx.ResendCount ++;
                            pthread_mutex_unlock(&g_measureCtx.lock);
                        }
                        
                    }
                }
                if(currentime  - g_measureCtx.u64RecordTime > 1000 && g_stTyls_config.u8AdcpRawMode == 0) //  传输结果模式,每秒添加一次走航adcp记录
                {
                    if(currentime  - g_measureCtx.u64LastRequestVE_ADCP_single_time > 2000)
                    {
                        RequestMeasurementData_Inner(VE_ADCP,g_measureCtx.u64RecordTime - 2000,currentime + 2000);
                        g_measureCtx.u64LastRequestVE_ADCP_single_time = currentime;
                    }
                    
                    g_measureCtx.u64RecordTime = currentime;
                    create_measurement_records_from_element_mask(
                                        g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,  // 当前水平位置
                                        0,           // 深度
                                        VE_ADCP,         // 要素掩码
                                        g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,   // 起点距(用当前水平位置代替)
                                        stStart_stopSig.u32WaterLevel,      // 水位
                                        &g_measureCtx.measure_time);       // 测量时间配置
                            
                }
                g_measureCtx.u8MeasureState = 	MEASURE_RUNNING ;   //  设置状态测量中
                
            }
            

            
            // 2. 根据水面信号调整ADCP深度
            if (g_measureCtx.adcpAdjustmentActive) 
            {
                // 情况1: surface_top为真（ADCP全部没入水中）-> 需要提升
                if (g_measureCtx.surfaceSignals.surface_top) 
                {
                    g_measureCtx.currentAdcpDepth -= g_measureCtx.adcpAdjustmentStep;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_UP);    //上升
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    //LOG(LOG_DEBUG, "ADCP submerged, lifting to %.2f m", g_measureCtx.currentAdcpDepth);
                }
                // 情况2: surface_bottom为真（ADCP全部提出水面）-> 需要下降
                else if (!g_measureCtx.surfaceSignals.surface_bottom) 
                {
                    g_measureCtx.currentAdcpDepth += g_measureCtx.adcpAdjustmentStep;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_DOWN);    //下降
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    //LOG(LOG_DEBUG, "ADCP surfaced, lowering to %.2f m", g_measureCtx.currentAdcpDepth);
                }
                // 情况3: 两个信号都不为真 -> ADCP在水面位置
                else if (g_measureCtx.surfaceSignals.surface_top && !g_measureCtx.surfaceSignals.surface_bottom) 
                {
                    // 保持当前深度
                    LOG(LOG_DEBUG, "ADCP at proper depth: %.2f m", g_measureCtx.currentAdcpDepth);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);

                }
                if(g_stDIStatusFlag.u8Down_WaterSurface_flag == 1 && g_stDIStatusFlag.u8UP_WaterSurface_flag == 1)
                {
                    float inwaterDepth = g_i16CarReportEncoderFishHigh  - g_fAirHight;
                    if(inwaterDepth > 10)
                    {
                        g_measureCtx.currentAdcpDepth -= g_measureCtx.adcpAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_UP);    //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);

                    }
                }
                
                // // 计算缆道悬链线变形导致的深度变化
                float currentCarPosition = fcurrentCarPosition;
                float currentCatenaryDepth = calculate_catenary_depth(currentCarPosition);
                
                // 计算相对于初始位置的深度变化
                float depthDelta = currentCatenaryDepth - g_measureCtx.initialCatenaryDepth;
                
                // 目标深度 = 初始深度 + 悬链线变化 + 水面调整
                float targetDepth = g_measureCtx.initialAdcpDepth + depthDelta + g_measureCtx.currentAdcpDepth;
                
                // 设置目标位置（不累加）
                g_measureCtx.currentTarget.targetFishSpace = targetDepth;
                
                // 控制电机移动
                if(targetDepth > fcurrentfishPosition) {
                    Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1/ 5, DETLA_DOWN);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                } 
                else 
                {
                    Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1/ 5, DETLA_UP);
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                }
                
                // 更新位置记录
                lastCarPosition = fcurrentCarPosition;
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.currentTarget.targetCarSpace = (float)g_measureCtx.i32VE_ADCPEndpos + g_stSetCableway.stSetCablewayBody.i16StartPointDes ;
                g_measureCtx.currentTarget.targetFishSpace = 0;
                g_measureCtx.currentTarget.tolerance = 50.f;
                //LOG(LOG_DEBUG,"Target position: %f,end pos is %f,current position: %f",g_measureCtx.currentTarget.targetCarSpace,(float)g_measureCtx.i32VE_ADCPEndpos,fcurrentCarPosition);
                pthread_mutex_unlock(&g_measureCtx.lock);
                
            }   
            
        break;
        case STATE_VE_ADCP_MOVE_BACK:
            
            pthread_mutex_lock(&g_measureCtx.lock);

            if(currentime - g_measureCtx.u64LastRequestVE_ADCPTime > 6000)//等待响应,成功就下一步,不成功重发
            {
                if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0 && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent && g_measureCtx.ResendCount < MAX_RETRY_COUNT) 
                {
                    g_measureCtx.ResendCount = 0;
                    // 响应成功
                    
                    g_measureCtx.state =  STATE_WAIT_VE_ADCP_STARTFLAG_BACK;
                }
                else
                {
                    // 响应失败
                    g_measureCtx.ResendCount ++;
                    
                    if(g_stTyls_config.u8AdcpRawMode == 0)  //非原始数据模式
                    {
                        SendAskFinalData(VE_ADCP,SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                    }
                    g_measureCtx.u64LastRequestVE_ADCPTime = currentime;
                    g_measureCtx.state =  STATE_VE_ADCP_MOVE_BACK;
                    if(g_measureCtx.ResendCount > MAX_RETRY_COUNT)//重发均失败,且等待时间够,转返测量
                    {
                        LOG(LOG_ERROR, "RequestMeasurementData_Inner failed after %d retries",MAX_RETRY_COUNT);
                        g_measureCtx.state =  STATE_WAIT_VE_ADCP_STARTFLAG_BACK;
                        //g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = false;
                    }

                }

            }


            pthread_mutex_unlock(&g_measureCtx.lock);

        break;
        case STATE_WAIT_VE_ADCP_STARTFLAG_BACK:
            if(currentime - g_measureCtx.adcp_go_endtime < 240 * 1000)
            {
                g_measureCtx.state =  STATE_WAIT_VE_ADCP_STARTFLAG_BACK;
                
            }      
            else
            {   
                //g_measurementRecordManager.btime_out_flag = true;
                // 设置ADCP调整参数
                g_measureCtx.u8MeasureState = MEASURE_START;   //  设置测量状态为开始
                g_measureCtx.adcpAdjustmentStep = 3.0; // 每次调整3cm
                g_measureCtx.adcpAdjustmentActive = true;
                lastCarPosition = g_measureCtx.startDistances[g_measureCtx.totalStartDistsNum - 1];
                g_measureCtx.currentTarget.targetCarSpace = g_measureCtx.i32VE_ADCPStartpos + g_stSetCableway.stSetCablewayBody.i16StartPointDes;
                g_measureCtx.currentTarget.targetFishSpace = 0;
                g_measureCtx.currentTarget.tolerance = 30.f;
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 6,DETLA_BACKWARD);    //后退
                Relay_MotorUnbreak(RELAY_COM0_ADDR);
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.ResendCount = 0;
                // 在创建新定时器前,取消旧的定时器
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                g_measureCtx.timeoutTimer = start_timeout_timer(DEFAULT_DEPTH_TIMEOUT );// 60秒钟超时
                pthread_mutex_lock(&g_measureCtx.lock);
                LOG(LOG_DEBUG, "next STATE_STOP_VE_ADCP,car target is %f",g_measureCtx.currentTarget.targetCarSpace);
                g_measureCtx.state =  STATE_STOP_VE_ADCP;
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
            
        break;

        case STATE_STOP_VE_ADCP:
            // 1. 检查是否到达水平目标位置
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_CAR) || timeout_expired(&g_measureCtx.timeoutTimer)) 
            {
                
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                mSleep(10);
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                  
                // 停止ADCP测量
                pthread_mutex_lock(&g_measureCtx.lock);
                
                uint64_t u64StopTime = getCurrentTimeMs();
                update_measurement_end_time_by_element_mask(VE_ADCP, u64StopTime);
                 
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.adcpAdjustmentActive = false;
                
                //结束测量
                g_measureCtx.allDevicesMeasurementComplete = true;
                g_measureCtx.state =  STATE_ASK_VEADCP_DATA_BACK;
                pthread_mutex_unlock(&g_measureCtx.lock); 
                if(!timeout_expired(&g_measureCtx.timeoutTimer))
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);   
                }
                
                break;
            }
            else
            {
                if(currentime  - g_measureCtx.u64RecordTime > 1000 && g_stTyls_config.u8AdcpRawMode == 0) // 传输结果模式, 每秒添加一次走航adcp记录
                {
                    if(currentime  - g_measureCtx.u64LastRequestVE_ADCP_single_time > 2000)
                    {
                        RequestMeasurementData_Inner(VE_ADCP,g_measureCtx.u64RecordTime - 2000,currentime + 2000);
                        g_measureCtx.u64LastRequestVE_ADCP_single_time = currentime;
                    }
                    g_measureCtx.u64RecordTime = currentime;
                    create_measurement_records_from_element_mask(
                                        g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,  // 当前水平位置
                                        0,           // 深度
                                        VE_ADCP,         // 要素掩码
                                        g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes,   // 起点距(用当前水平位置代替)
                                        stStart_stopSig.u32WaterLevel,      // 水位
                                        &g_measureCtx.measure_time);       // 测量时间配置
                }
                if (currentime - g_measureCtx.u64CmdSendTime > 5000)
                {
                    if(fabs( g_stEncoderPara.fCarTotalSpace - g_measureCtx.fLastCarPosition) < 1.0)//水平未动作
                    {
                        LOG(LOG_DEBUG, "Horizontal motor timeout, resending command");
                        if(g_measureCtx.ResendCount > 3)
                        {
                            g_measureCtx.ResendCount = 0;
                            Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                            Relay_MotorBreak(RELAY_COM0_ADDR);
                            pthread_mutex_lock(&g_measureCtx.lock);
                            g_measureCtx.state =  STATE_UP_GOHOME;
                            pthread_mutex_unlock(&g_measureCtx.lock);
                        }
                        else
                        {
                            Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1/ 6,DETLA_BACKWARD);  //后退
                            Relay_MotorUnbreak(RELAY_COM0_ADDR);  //水平驱动器取消刹车
                            pthread_mutex_lock(&g_measureCtx.lock);
                            g_measureCtx.u64CmdSendTime = currentime;
                            g_measureCtx.state = STATE_STOP_VE_ADCP;
                            g_measureCtx.ResendCount ++;
                            pthread_mutex_unlock(&g_measureCtx.lock);
                        }
                        
                    }
                }
                g_measureCtx.u8MeasureState = 	MEASURE_RUNNING ;   //  设置状态测量中

            }
            
            
            // 3. 根据水面信号调整ADCP深度
            if (g_measureCtx.adcpAdjustmentActive) 
            {
                // 情况1: surface_top为真（ADCP全部没入水中）-> 需要提升
                if (g_measureCtx.surfaceSignals.surface_top) 
                {
                    g_measureCtx.currentAdcpDepth -= g_measureCtx.adcpAdjustmentStep;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_UP);    //上升
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    LOG(LOG_INFO, "ADCP submerged, lifting to %.2f cm", g_measureCtx.currentAdcpDepth);
                }
                // 情况2: surface_bottom为真（ADCP全部提出水面）-> 需要下降
                else if (!g_measureCtx.surfaceSignals.surface_bottom) 
                {
                    g_measureCtx.currentAdcpDepth += g_measureCtx.adcpAdjustmentStep;
                    Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_DOWN);    //下降
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    LOG(LOG_INFO, "ADCP surfaced, lowering to %.2f cm", g_measureCtx.currentAdcpDepth);
                }
                // 情况3: 两个信号都不为真 -> ADCP在水面位置
                else if(!g_measureCtx.surfaceSignals.surface_top && g_measureCtx.surfaceSignals.surface_bottom)
                {
                    // 保持当前深度
                    LOG(LOG_INFO, "ADCP at proper depth: %.2f m", g_measureCtx.currentAdcpDepth);
                }
                if(g_stDIStatusFlag.u8Down_WaterSurface_flag == 1 && g_stDIStatusFlag.u8UP_WaterSurface_flag == 1)
                {
                    float inwaterDepth = g_i16CarReportEncoderFishHigh  - g_fAirHight;
                    if(inwaterDepth > 10)
                    {
                        g_measureCtx.currentAdcpDepth -= g_measureCtx.adcpAdjustmentStep;
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_UP);    //上升
                        Relay_MotorUnbreak(RELAY_COM1_ADDR);

                    }
                }
                
                // 计算缆道悬链线变形导致的深度变化
                lastCatenaryDepthChange = calculate_catenary_depth(lastCarPosition);
                float horizontalMovement = g_stEncoderPara.fCarTotalSpace;
                float catenaryDepthChange = calculate_catenary_depth(horizontalMovement);
                fHeightfdiff = catenaryDepthChange - lastCatenaryDepthChange;
                // 应用悬链线深度补偿
                if (fabs(fHeightfdiff) > 0.01f) 
                {
                    float compensatedDepth = g_measureCtx.currentAdcpDepth + fHeightfdiff;
                    g_measureCtx.currentTarget.targetFishSpace = g_measureCtx.currentTarget.targetFishSpace + compensatedDepth;
                    if(compensatedDepth > 0)
                    {
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_DOWN);
                        
                    }
                    else if(compensatedDepth < 0)
                    {
                        Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_UP);
                    }
                    Relay_MotorUnbreak(RELAY_COM1_ADDR);
                    //LOG(LOG_DEBUG, "Applying catenary compensation: %.2f -> %.2f m", g_measureCtx.currentAdcpDepth, compensatedDepth);
                }
                
                lastCarPosition = g_stEncoderPara.fCarTotalSpace;
            }  
            
        break;
        case STATE_ASK_VEADCP_DATA_BACK:
            if(currentime - g_measureCtx.u64CmdSendTime > 30 * 1000)
            {
                g_measureCtx.u8MeasureState = MEASURE_IDLE ;       //  设置测量状态为空闲
                if(g_stTyls_config.u8AdcpRawMode == 0)
                {
                    SendAskFinalData(VE_ADCP,SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                }
                
                g_measureCtx.ResendCount = 0;
                g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = true;
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.state = STATE_WAIT_VE_ADCP_DATA_BACK;
                pthread_mutex_unlock(&g_measureCtx.lock);

            }

        break;

        case STATE_WAIT_VE_ADCP_DATA_BACK:
        {
            if(currentime - g_measureCtx.u64CmdSendTime > 5 * 1000)
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag || g_measureCtx.ResendCount > MAX_RETRY_COUNT) 
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.bCompleteFlag = true;
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.ResendCount = 0; 
                    LOG(LOG_DEBUG, "STATE_MOVE_TO_ADJUST_POS_FISH");
                    g_measureCtx.state = STATE_MOVE_TO_ADJUST_POS_FISH;
                    pthread_mutex_unlock(&g_measureCtx.lock);

                }
                else
                {
                    if(g_stTyls_config.u8AdcpRawMode == 0)
                    {
                        SendAskFinalData(VE_ADCP,SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                    }
                    g_measureCtx.ResendCount ++;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.state = STATE_WAIT_VE_ADCP_DATA_BACK;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }

            }
            
            
        }
        break;
        case STATE_UP_GOHOME:
            if(currentime - g_measureCtx.u64CmdSendTime > 30 * 1000)
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag || g_measureCtx.ResendCount > MAX_RETRY_COUNT) 
                {
                    if(g_measureCtx.ResendCount > MAX_RETRY_COUNT)
                    {
                        LOG(LOG_ERROR, "SendAskFinalData command failed after %d times",MAX_RETRY_COUNT);
                    }
                    if(successFlag )
                    {
                        g_measurementRecordManager.bRequestfinal_data_NCS = true;
                    }
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.bCompleteFlag = true;
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.ResendCount = 0; 
                    LOG(LOG_DEBUG, "now state is STATE_UP_GOHOME,next state is STATE_MOVE_TO_ADJUST_POS_FISH");
                    g_measureCtx.state = STATE_MOVE_TO_ADJUST_POS_FISH;
                    pthread_mutex_unlock(&g_measureCtx.lock);

                }
                else
                {
                    if(g_measureCtx.hasOnlyNCSMeasurement)
                    {
                        SendAskFinalData( NCS,SD_DRIVE_ID,SD_CAR_ID);//请求所有数据
                    }
                    else
                    {
                        SendAskFinalData( ALLDEVICE & ~(VE_ADCP ),SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                    }
                    
                    g_measureCtx.ResendCount ++;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.state = STATE_UP_GOHOME;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }

            }

            
        break;  
            
        case STATE_COMPLETE:
            {
                LOG(LOG_DEBUG, "STATE_COMPLETE - Requesting measurement data");
                
                pthread_mutex_lock(&g_measurementRecordManager.lock);
                g_measurementRecordManager.bRequestfinal_data_NCS = true;
                g_measurementRecordManager.bRequestfinal_data_MUDS = true;
                g_measurementRecordManager.bRequestfinal_data_ROTATOR = true;
                g_measurementRecordManager.bRequestfinal_data_DOPPLER = true;
                g_measurementRecordManager.bRequestfinal_data_TEMP = true;
                // 根据VE_ADCP的测量情况设置相应的标志
                if (g_measureCtx.hasVeAdcpMeasurement) {
                    //g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = true;
                    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = true;
                }
                pthread_mutex_unlock(&g_measurementRecordManager.lock);
                uint32_t element = g_stTyls_config.u8EnableMount? ALLDEVICE & ~(VE_ADCP):ALLDEVICE & ~(VE_ADCP | NCS);
                SendAskFinalData(element,SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                g_measureCtx.u64CmdSendTime = currentime;
                g_measureCtx.ResendCount = 0;
                pthread_mutex_lock(&g_measureCtx.lock);

                g_measureCtx.state = STATE_WAIT_REQUEST_ALLDATA_FLAG_BACK;
                pthread_mutex_unlock(&g_measureCtx.lock);
            
            } 
            
        break;
        case STATE_WAIT_REQUEST_ALLDATA_FLAG_BACK://等待请求所有数据标志返回
        {
            if(currentime - g_measureCtx.u64CmdSendTime > 3000)
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag || g_measureCtx.ResendCount > MAX_RETRY_COUNT) 
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.ResendCount = 0; 
                    Start_stop_Sensor_Signal stSignal_inner;
                    stSignal_inner.u32Element = ALLDEVICE;
                    stSignal_inner.u8Start_stop_signal = STOP_SIGNAL;
                    //g_measurementRecordManager.btime_out_flag = true;
                        // 发送数据包
                    SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                    LOG(LOG_DEBUG,"NEXT STATE_STOP_SENSOR");
                    g_measureCtx. u8AutoMeasureFlag = 0;    //  自动测量标志置0
                    g_measureCtx.state = STATE_STOP_SENSOR;
                    pthread_mutex_unlock(&g_measureCtx.lock);

                }
                else
                {
                    SendAskFinalData(ALLDEVICE & ~(VE_ADCP | NCS),SD_DRIVE_ID,SD_FISH_ID);//请求所有数据
                    g_measureCtx.ResendCount ++;
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.u64CmdSendTime = currentime;
                    g_measureCtx.state = STATE_WAIT_REQUEST_ALLDATA_FLAG_BACK;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
            }
            
        }
        case STATE_STOP_SENSOR://停止传感器
        {
            LOG(LOG_DEBUG, "STATE_STOP_SENSOR");
            if(currentime - g_measureCtx.u64CmdSendTime > 3000)
            {
                bool successFlag = g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0  && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent;
                if (successFlag || g_measureCtx.ResendCount > MAX_RETRY_COUNT) 
                {
                    pthread_mutex_lock(&g_measureCtx.lock);
                    if(g_stTyls_config.u8EnableDownPlatform)
                    {
                        g_measureCtx.state =  STATE_DOWN_TO_PLATFORM;
                        LOG(LOG_DEBUG, "NEST STATE IS STATE_DOWN_TO_PLATFORM");
                    }
                    else
                    {
                        g_measureCtx.state =  STATE_IDLE;
                        LOG(LOG_DEBUG, "NEST STATE IS STATE_IDLE");
                    }
                    
                    
                    
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
                else
                {
                    Start_stop_Sensor_Signal stSignal_inner;
                    stSignal_inner.u32Element = ALLDEVICE;
                    stSignal_inner.u8Start_stop_signal = STOP_SIGNAL;
                    // 发送数据包
                    SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                    pthread_mutex_lock(&g_measureCtx.lock);
                    g_measureCtx.state = STATE_STOP_SENSOR;
                    g_measureCtx.ResendCount ++;
                    pthread_mutex_unlock(&g_measureCtx.lock);
                }
            }
        }
        break;
        case STATE_DOWN_TO_PLATFORM:
        {
            LOG(LOG_DEBUG, "STATE_DOWN_TO_PLATFORM") ;
            pthread_mutex_lock(&g_measureCtx.lock);
            g_measureCtx.currentTarget.targetFishSpace = g_stSetCableway.stSetCablewayBody.u16PlatToCableHight;
            g_measureCtx.currentTarget.tolerance = 5.0f;
            //uint8_t u8Direction = fcurrentfishPosition > g_measureCtx.currentTarget.targetFishSpace ? DETLA_UP : DETLA_DOWN;
            Detla_motor_Move(MOTOR_FISH,SPEED_1,DEFAULT_SPEED_1 / 3,DETLA_DOWN);
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
            // 在创建新定时器前,取消旧的定时器
            if (g_measureCtx.timeoutTimer.timer_id != -1)
            {
                cancel_timeout_timer(&g_measureCtx.timeoutTimer);
            }
            g_measureCtx.timeoutTimer = start_timeout_timer(180 * 1000  );// 120秒钟超时
            g_measureCtx.state =  STATE_WAIT_DOWN_TO_PLATFORM;
            pthread_mutex_unlock(&g_measureCtx.lock);
        }
        break;
        case STATE_WAIT_DOWN_TO_PLATFORM:
        {
            if (position_reached(&g_measureCtx.currentTarget,MOTOR_FISH) || timeout_expired(&g_measureCtx.timeoutTimer) || is_Motor_DownLimited()) 
            {
                Detla_motor_Stop(MOTOR_FISH,SPEED_1);
                Relay_MotorBreak(RELAY_COM1_ADDR);
                mSleep(5);
                Detla_motor_Move(MOTOR_CAR,SPEED_1,DEFAULT_SPEED_1 / 5,DETLA_BACKWARD);
                Relay_MotorUnbreak(RELAY_COM0_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock);
                LOG(LOG_DEBUG,"NEXT STATE: STATE_MOVE_TO_CHARGER");
                g_measureCtx.state = STATE_MOVE_TO_CHARGER;
                pthread_mutex_unlock(&g_measureCtx.lock);
                if (g_measureCtx.timeoutTimer.timer_id != -1)
                {
                    cancel_timeout_timer(&g_measureCtx.timeoutTimer);
                }
                g_measureCtx.timeoutTimer = start_timeout_timer(30 * 1000 );// 30秒钟超时

            }
        }

        break;
        case STATE_MOVE_TO_CHARGER:
        {
            if(is_Motor_OriginalLimited() || timeout_expired(&g_measureCtx.timeoutTimer) /* || g_stDIStatusFlag.u8Original_flag */)
            {
                LOG(LOG_DEBUG,"STATE_MOVE_TO_CHARGER REACHED");
                Detla_motor_Stop(MOTOR_CAR,SPEED_1);
                Relay_MotorBreak(RELAY_COM0_ADDR);
                pthread_mutex_lock(&g_measureCtx.lock);
                g_measureCtx.state = STATE_IDLE;
                // 测量完成,重置状态机
                reset_measurement_state_machine();
                pthread_mutex_unlock(&g_measureCtx.lock);
            }
        }
        break;
        

        default:
            pthread_mutex_lock(&g_measureCtx.lock);
            g_measureCtx.state =  STATE_IDLE;
            pthread_mutex_unlock(&g_measureCtx.lock);
        break;
    }
}

uint32_t getInputDeviceElement(uint8_t u8MeasureCtrl)
{
    uint32_t u32Element = 0;
    switch(u8MeasureCtrl)
	{
		case 0://正常测流模式,不改变原有测量要素
			u32Element = ALLDEVICE;
			break;
		case 1:
			u32Element = NCS;//只非接触式转子测流
			break;
		case 2:
			u32Element = ROTATOR;//只转子测流
			break;
		case 3:
			u32Element = VE_ADCP;//只走航ADCP测流
			break;	
            default:
        u32Element = ALLDEVICE;
            break;			
	}
    return u32Element;
}

uint32_t* get_all_devices(uint32_t u32inputElement,MeasureMode stMeasureMode)
{
    // 检查测线数量是否为0
    if (stMeasureMode.stMeaModeHead.u16LineNum == 0) 
    {
        return NULL;
    }
    
    uint32_t * devices = (uint32_t *)malloc(sizeof(uint32_t) * stMeasureMode.stMeaModeHead.u16LineNum);
    
    // 检查内存分配是否成功
    if (devices == NULL) {
        return NULL;
    }
    
    for (uint16_t i = 0; i < stMeasureMode.stMeaModeHead.u16LineNum; i++)
    {
        devices[i] =  (u32inputElement == ALLDEVICE) ? stMeasureMode.stLine[i].u32MeaElement :  u32inputElement;
    }
    return devices;
}

uint32_t get_total_start_distances_num(MeasureMode stMeasureMode)
{
    return (uint32_t)stMeasureMode.stMeaModeHead.u16LineNum;
}

int32_t * get_start_distances_array(MeasureMode stMeasureMode)
{
    if (stMeasureMode.stMeaModeHead.u16LineNum == 0) 
    {
        return NULL;
    }
    int32_t * startDistanceAyy = (int32_t *)malloc(sizeof(int32_t) * stMeasureMode.stMeaModeHead.u16LineNum);
    // 检查内存分配是否成功
    if (startDistanceAyy == NULL) 
    {
        return NULL;
    }
    uint16_t i = 0;
    for (i = 0; i < stMeasureMode.stMeaModeHead.u16LineNum; i++)
    {
        startDistanceAyy[i] = stMeasureMode.stLine[i].i32StartDistance;
    }
    LOG(LOG_DEBUG,"startDistanceAyy line num is  %d",i);
    for(int i = 0;i< stMeasureMode.stMeaModeHead.u16LineNum;i++ )
    {
        LOG(LOG_DEBUG,"startDistanceAyy[%d] is %d",i,startDistanceAyy[i]);
    }
    return startDistanceAyy;
}
uint32_t *Get_u32RiverBedElevation(MeasureMode stMeasureMode)
{
    if (stMeasureMode.stMeaModeHead.u16LineNum == 0) 
    {
        return NULL;
    }
    uint32_t *riverBedElevationAyy = (uint32_t *)malloc(stMeasureMode.stMeaModeHead.u16LineNum * sizeof(uint32_t));
    // 检查内存分配是否成功
    if (riverBedElevationAyy == NULL) 
    {
        return NULL;
    }
    uint16_t i = 0;
    for (i = 0; i < stMeasureMode.stMeaModeHead.u16LineNum; i++)
    {
        for(int j = 0;j< g_stSection_new.u16SectionNum;j++  )
        {
            if(stMeasureMode.stLine[i].i32StartDistance == g_stSection_new.stSection[j].u32StartDestence)
            {
                riverBedElevationAyy[i] = g_stSection_new.stSection[j].u32RiverBedElevation;
                LOG(LOG_DEBUG,"riverBedElevationAyy  %d  %d",i,riverBedElevationAyy[i]);
            }
              
        }
       
    }
    //LOG(LOG_DEBUG,"riverBedElevationAyy  num is  %d",i);
    return riverBedElevationAyy;
}


int32_t get_depth_count_for_line(MeasureLine stLine)
{
    SLTNode* pHead = NULL;
    pHead = DeepthProc(stLine);
    if (pHead == NULL) 
    {
        return 0;
    }
    return Size_SLTList(pHead);
}


// /**
//  * 检查深度是否已存在于数组中
//  * @param depths 深度数组
//  * @param count 数组中有效深度数量
//  * @param depth 待检查深度
//  * @return 存在返回true,否则返回false
//  */
// static bool depth_exists(const uint32_t *depths, int count, uint32_t depth) {
//     for (int i = 0; i < count; i++) {
//         if (depths[i] == depth) {
//             return true;
//         }
//     }
//     return false;
// }

/**
 * 统计测线中有效深度的数量（去重且排除0值）
 * @param line 测线结构体实例（不可为NULL）
 * @return 有效深度数量
 */
/* int get_depth_count_for_line( MeasureLine line) {


    uint32_t unique_depths[8] = {0};  // 存储去重后的有效深度
    int count = 0;                    // 有效深度计数

    // 处理转子测流深度
    if ((line.u32MeaElement & ROTATOR) && line.u32RotatorDeepth != 0) {
        if (!depth_exists(unique_depths, count, line.u32RotatorDeepth) && count < 8) {
            unique_depths[count++] = line.u32RotatorDeepth;
        }
    }

    // 处理ADCP测流深度（4个波束）
    if (line.u32MeaElement & ADCP) {
        for (int i = 0; i < 4; i++) {
            uint32_t adcp_depth = line.astADCPDeepth[i].u8Depth;
            if (adcp_depth != 0 && !depth_exists(unique_depths, count, adcp_depth) && count < 8) {
                unique_depths[count++] = adcp_depth;
            }
        }
    }

    // 处理泥沙深度
    if ((line.u32MeaElement & MUDS) && line.u32MudDeepth != 0) {
        if (!depth_exists(unique_depths, count, line.u32MudDeepth) && count < 8) {
            unique_depths[count++] = line.u32MudDeepth;
        }
    }

    // 处理水温深度（转换为uint32_t类型）
    if ((line.u32MeaElement & TEMPRATURE) && line.u8WaterTempraDeepth != 0) {
        uint32_t temp_depth = (uint32_t)line.u8WaterTempraDeepth;
        if (!depth_exists(unique_depths, count, temp_depth) && count < 8) {
            unique_depths[count++] = temp_depth;
        }
    }

    return count;
} */


/*
*函数名称:DeepthProc
*函数功能:当前测线的深度处理,按照从小到大排序,根据不同深度添加到链表里,相同深度不同要素则将要素添加至该深度的节点中
*输   入: MeasureLine stLine  测线参数
*输   出: 无
*返   回: DeepthPara  测线高度结构体数组
*/

SLTNode* DeepthProc(MeasureLine stLine)
{
    SLTNode* pHead = NULL;
    ElemDeepth stDeepthPara;
    DeepthPara tempArray[17]; // 最多17个深度参数
    int tempCount = 0;
    SLTNode* pTempNode = NULL;
    int i = 0;
    
    memset(&stDeepthPara, 0, sizeof(ElemDeepth));
    
    LOG(LOG_DEBUG, "DeepthProc stLine.u32MeaElement is %08x", stLine.u32MeaElement);
    

    if((stLine.u32MeaElement & NCS) != 0) {  // 非接触
        stDeepthPara.NCSDeepth.u32Element = NCS;
        stDeepthPara.NCSDeepth.u8Deepth = 0;
    }

    if((stLine.u32MeaElement & VE_ADCP) != 0) {  // 走航
        stDeepthPara.VE_ADCPDeepth.u32Element = VE_ADCP;
        stDeepthPara.VE_ADCPDeepth.u8Deepth = 0;
    }

    // 根据测量要素填充stDeepthPara
    if((stLine.u32MeaElement & ROTATOR) != 0) {  // 转子
        for(i = 0; i < 4; i++) {
            stDeepthPara.RotatorDeepth[i].u32Element = ROTATOR;
            stDeepthPara.RotatorDeepth[i].u8Deepth = (stLine.u32RotatorDeepth >> (i * 8)) & 0xFF;
            LOG(LOG_DEBUG, "RotatorDeepth[%d].u32Element is %08x; RotatorDeepth[%d].u8Deepth is %02X", 
                i, stDeepthPara.RotatorDeepth[i].u32Element, i, stDeepthPara.RotatorDeepth[i].u8Deepth);
        }
    }
    
    if((stLine.u32MeaElement & ADCP) != 0) {  // 单波束ADCP
        for(i = 0; i < 4; i++) {
            stDeepthPara.ADCPDeepth[i].u32Element = ADCP;
            stDeepthPara.ADCPDeepth[i].u8Deepth = stLine.astADCPDeepth[i].u8Depth;
        }
    }
    
    if((stLine.u32MeaElement & MUDS) != 0) {  // 泥沙
        for(i = 0; i < 4; i++) {
            stDeepthPara.MudsDeepth[i].u32Element = MUDS;
            stDeepthPara.MudsDeepth[i].u8Deepth = (stLine.u32MudDeepth >> (i * 8)) & 0xFF;
        }
    }
    
    if((stLine.u32MeaElement & TEMPRATURE) != 0) {  // 水温
        stDeepthPara.WaterDeepth.u32Element = TEMPRATURE;
        stDeepthPara.WaterDeepth.u8Deepth = stLine.u8WaterTempraDeepth;
    }
    
    tempArray[tempCount++] = stDeepthPara.NCSDeepth;
    tempArray[tempCount++] = stDeepthPara.VE_ADCPDeepth;

    // 收集非零深度到临时数组
    for(i = 0; i < 4; i++) {
        if(stDeepthPara.RotatorDeepth[i].u8Deepth != 0) {
            tempArray[tempCount++] = stDeepthPara.RotatorDeepth[i];
        }
    }
    for(i = 0; i < 4; i++) {
        if(stDeepthPara.ADCPDeepth[i].u8Deepth != 0) {
            tempArray[tempCount++] = stDeepthPara.ADCPDeepth[i];
        }
    }
    for(i = 0; i < 4; i++) {
        if(stDeepthPara.MudsDeepth[i].u8Deepth != 0) {
            tempArray[tempCount++] = stDeepthPara.MudsDeepth[i];
        }
    }
    if(stDeepthPara.WaterDeepth.u8Deepth != 0) {
        tempArray[tempCount++] = stDeepthPara.WaterDeepth;
    }
    
    // 对临时数组排序
    QuickSort(tempArray, 0, tempCount - 1);
    
    // 打印排序后的数组
    for(i = 0; i < tempCount; i++) {
        LOG(LOG_INFO, "After sort tempArray[%d].u32Element is %08x, tempArray[%d].u8Deepth is %02x",
            i, tempArray[i].u32Element, i, tempArray[i].u8Deepth);
    }
    
    // 构建链表
    for(i = 0; i < tempCount; i++) {
        if(tempArray[i].u8Deepth == 0 && tempArray[i].u32Element != NCS && tempArray[i].u32Element != VE_ADCP) 
        {
            continue;    
        }
        
        SLTNode* cur = SLTFind(pHead, tempArray[i]);
        if(NULL == cur) {
            SLTPushBack(&pHead, tempArray[i]);
            LOG(LOG_DEBUG, "Added new depth node: %02x", tempArray[i].u8Deepth);
        } else {
            pTempNode = cur;
            pTempNode->data.u32Element |= tempArray[i].u32Element;
            LOG(LOG_DEBUG, "Merged element: depth=%02x, elements=%08x", 
                tempArray[i].u8Deepth, pTempNode->data.u32Element);
        }   
    }
    
    SLTPrint(&pHead);
    return pHead;
}

DeepthPara * get_depths_for_line(MeasureLine stLine)
{
    DeepthPara * depthsArray = NULL;
    SLTNode* pHead = NULL;
    pHead = DeepthProc(stLine);
    
    // 检查DeepthProc返回是否为空
    if (pHead == NULL) 
    {
        LOG(LOG_ERROR, "DeepthProc return NULL");
        return NULL;
    }
    
    int32_t iDepthCount = Size_SLTList(pHead);
    depthsArray = (DeepthPara *)malloc(sizeof(DeepthPara) * iDepthCount);
    if (depthsArray == NULL) 
    {
        SLTDestroy(&pHead);
        LOG(LOG_ERROR, "depthsArray malloc failed");
        return NULL;
    }   
    
    SLTNode* pCurrent = pHead;
    for (int i = 0; i < iDepthCount; i++)
    {
        // 检查当前节点是否为空,防止空指针解引用
        if (pCurrent == NULL) 
        {
            free(depthsArray);
            SLTDestroy(&pHead);
            LOG(LOG_ERROR, "pCurrent is NULL");
            return NULL;
        }
        depthsArray[i] =pCurrent->data;
        LOG(LOG_DEBUG, "depthsArray[%d] = %d", i, depthsArray[i].u8Deepth);
        pCurrent = pCurrent->next;
    }
    SLTDestroy(&pHead);  
    return depthsArray;
}


// 初始化测量上下文
void init_measurement_context(uint8_t u8inputMeasureCtrl, MeasureMode stMeasureMode, MeasurementContext* ctx) 
{
    // 清除旧数据
    if (ctx->depthProfiles) {
        for (int i = 0; i < ctx->totalStartDistsNum; i++) {
            if (ctx->depthProfiles[i].stDeepthPara) {
                free(ctx->depthProfiles[i].stDeepthPara);
            }
        }
        free(ctx->depthProfiles);
    }
    
    // 初始化互斥锁
    if (pthread_mutex_init(&ctx->lock, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize measurement context lock");
        return;
    }
    uint32_t u32Element = getInputDeviceElement(u8inputMeasureCtrl);
    // 设置设备标志
    ctx->devices = get_all_devices(u32Element, stMeasureMode);
    if (ctx->devices == NULL) {
        LOG(LOG_ERROR, "Failed to get devices");
        return;
    }
    
    // 获取起点距配置
    ctx->totalStartDistsNum = get_total_start_distances_num(stMeasureMode);
    ctx->startDistances = get_start_distances_array(stMeasureMode);
    if (ctx->startDistances == NULL) {
        LOG(LOG_ERROR, "Failed to get start distances");
        free(ctx->devices);
        return;
    }
    
    // 为每条测线分配深度配置
    ctx->depthProfiles = (DepthProfile*)malloc(ctx->totalStartDistsNum * sizeof(DepthProfile));
    if (ctx->depthProfiles == NULL) {
        LOG(LOG_ERROR, "Failed to allocate memory for depth profiles");
        free(ctx->devices);
        free(ctx->startDistances);
        return;
    }
    
    ctx->currentDepthIndexes = (int*)calloc(ctx->totalStartDistsNum, sizeof(int));
    if (ctx->currentDepthIndexes == NULL) {
        LOG(LOG_ERROR, "Failed to allocate memory for current depth indexes");
        free(ctx->devices);
        free(ctx->startDistances);
        free(ctx->depthProfiles);
        return;
    }
    
    // 重新计算VE_ADCP的起点和终点
    g_measureCtx.i32VE_ADCPStartpos = 0x7FFFFFFF;  // 初始化为最大值
    g_measureCtx.i32VE_ADCPEndpos = 0;             // 初始化为最小值
    
    // 遍历所有断面,只选择水深大于50cm的断面
    for(int i = 0; i < g_stSection_new.u16SectionNum; i++)
    {
        int32_t tempstartpoint = g_stSection_new.stSection[i].u32StartDestence;
        int32_t riverBedElevation = g_stSection_new.stSection[i].u32RiverBedElevation;
        
        // 计算水深：当前水位 - 河底高程
        int32_t waterDepth = g_measureCtx.currentWaterLevel - riverBedElevation;
        
        // 只有当水深大于50cm时,才纳入VE_ADCP测量范围
        if(waterDepth > 50)
        {
            if(g_measureCtx.i32VE_ADCPStartpos > tempstartpoint)
            {
                g_measureCtx.i32VE_ADCPStartpos = tempstartpoint;
            }
            if(g_measureCtx.i32VE_ADCPEndpos < tempstartpoint)
            {
                g_measureCtx.i32VE_ADCPEndpos = tempstartpoint;
            }
        }
    }
    
    // 如果没有找到合适的水深断面,设置默认值
    if(g_measureCtx.i32VE_ADCPStartpos == 0x7FFFFFFF)
    {
        g_measureCtx.i32VE_ADCPStartpos = 0;
        g_measureCtx.i32VE_ADCPEndpos = 0;
        LOG(LOG_WARNING, "No suitable section found with water depth > 50cm for VE_ADCP measurement,g_measureCtx.currentWaterLevel is %d",g_measureCtx.currentWaterLevel);
    }
    
    // 检查测线中的VE_ADCP设备
    g_measureCtx.hasVeAdcpMeasurement = false;
    g_measureCtx.hasNcsMeasurement = false;
    g_measureCtx.hasDepthMeasurement = false;
    g_measureCtx.actureDepthElement = 0;
    
    for(int i = 0; i < ctx->totalStartDistsNum; i++)
    {
        if(ctx->devices[i] & VE_ADCP)
        {
            g_measureCtx.hasVeAdcpMeasurement = true;
        }
        if(ctx->devices[i] & NCS)
        {
            g_measureCtx.hasNcsMeasurement = true;
        }
        if(ctx->devices[i] & (ROTATOR | ADCP | TEMPRATURE | MUDS))
        {
            g_measureCtx.actureDepthElement |= ( ctx->devices[i] & (ROTATOR | ADCP | TEMPRATURE | MUDS) );
            g_measureCtx.hasDepthMeasurement = true;
        }
    }
    
    LOG(LOG_DEBUG, "VE_ADCPStartpos = %d, VE_ADCPEndpos = %d, hasVeAdcpMeasurement = %d", 
        g_measureCtx.i32VE_ADCPStartpos, g_measureCtx.i32VE_ADCPEndpos, g_measureCtx.hasVeAdcpMeasurement);
    
    // 初始化每条测线的深度配置
    for (int i = 0; i < ctx->totalStartDistsNum; i++) {
        // 获取该测线的深度配置
        int depthCount = get_depth_count_for_line(stMeasureMode.stLine[i]);
        LOG(LOG_DEBUG, "get_depth_count_for_line(stMeasureMode.stLine[%d]) = %d", i, depthCount);
        DeepthPara* depths = get_depths_for_line(stMeasureMode.stLine[i]);
        if (depths == NULL) {
            LOG(LOG_ERROR, "Failed to get depths for line %d", i);
            // 清理已分配的内存
            for (int j = 0; j < i; j++) {
                free(ctx->depthProfiles[j].stDeepthPara);
            }
            free(ctx->devices);
            free(ctx->startDistances);
            free(ctx->depthProfiles);
            free(ctx->currentDepthIndexes);
            return;
        }
        
        ctx->u32RiverBedElevation = Get_u32RiverBedElevation(stMeasureMode);
        
        // 复制深度数据
        ctx->depthProfiles[i].guard_front = 0xDEADBEEF;
        ctx->depthProfiles[i].guard_back = 0xCAFEBABE;
        ctx->depthProfiles[i].count = depthCount;
        ctx->depthProfiles[i].stDeepthPara = (DeepthPara*)malloc(depthCount * sizeof(DeepthPara));
        if (ctx->depthProfiles[i].stDeepthPara == NULL) {
            LOG(LOG_ERROR, "Failed to allocate memory for depth parameters for line %d", i);
            // 清理已分配的内存
            for (int j = 0; j < i; j++) {
                free(ctx->depthProfiles[j].stDeepthPara);
            }
            free(ctx->devices);
            free(ctx->startDistances);
            free(ctx->depthProfiles);
            free(ctx->currentDepthIndexes);
            free(depths);
            return;
        }
        memcpy(ctx->depthProfiles[i].stDeepthPara, depths, depthCount * sizeof(DeepthPara));
        free(depths);
        
        // 初始化当前深度索引
        ctx->currentDepthIndexes[i] = 0;
        
        LOG(LOG_DEBUG, "Line %d: %d depths configured, guard_front=0x%08X, guard_back=0x%08X", 
            i, depthCount, ctx->depthProfiles[i].guard_front, ctx->depthProfiles[i].guard_back);
    }
    
    g_measureCtx.is_StartedFlag = true;
}

void stop_all_movements()
{
    /* 用异步停止：Detla_motor_Stop 内部要等减速(2s)并可能重发 3 轮，
       本函数在任务线程/状态机里调用，同步执行会阻塞十几秒。 */
    Detla_motor_Stop_Async(MOTOR_CAR,SPEED_1);
    usleep(5000);
    Detla_motor_Stop_Async(MOTOR_FISH,SPEED_1);
    Relay_MotorBreak(RELAY_COM0_ADDR);
    usleep(5000);
    Relay_MotorBreak(RELAY_COM1_ADDR);
    Detla_motor_Stop_Async(MOTOR_CAR,SPEED_1);
    usleep(5000);
    Detla_motor_Stop_Async(MOTOR_FISH,SPEED_1);
}


//加测控制
void Add_measure_Proc(void *arg) 
{
    assert(arg != NULL);
    
    CommandProcParam *pstCommandPara = (CommandProcParam *)arg;
    
    // 验证参数
    if (pstCommandPara->u16datalen > 1024) 
    { // 根据实际需要调整
        LOG(LOG_ERROR, "Invalid data length in Add_measure_Proc: %hu", pstCommandPara->u16datalen);
        return;
    }
    
    // 验证pData指针
    if (pstCommandPara->pData == NULL && pstCommandPara->u16datalen > 0) 
    {
        LOG(LOG_ERROR, "pData is NULL but data length is %hu", pstCommandPara->u16datalen);
        return;
    }
    
    // 拷贝参数以避免在任务执行过程中参数被修改
    CommandProcParam stCommandPara = *pstCommandPara;
    uint8_t *pData = stCommandPara.pData;
    uint16_t u16datalen = stCommandPara.u16datalen;

    //LOG(LOG_DEBUG,"start AddMeauCtrl,data len is %d",u16datalen);
    Start_stop_signal_inner stStart_stop;
    
    uint8_t u8Start_Stop_signal = stCommandPara.u8ActionType;

    // 处理控制指令
    switch (u8Start_Stop_signal) 
    {
        case PAUSE_SIGNAL:
            handle_pause_command();
            return;
        case RESUME_SIGNAL:
            handle_resume_command();
            return;
        case STOP_SIGNAL:
            stop_all_movements();
            
            // 使用重置函数来重置状态机
            reset_measurement_state_machine();
            
            Start_stop_Sensor_Signal stSignal_inner;
            stSignal_inner.u32Element = ALLDEVICE;
            stSignal_inner.u8Start_stop_signal = STOP_SIGNAL;
            // 发送数据包
            SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);

            // 在发送STOP_SIGNAL时更新结束时间
            update_measurement_end_time_by_element_mask(ALLDEVICE, time(NULL));
            
            LOG(LOG_DEBUG, "Measurement stopped by STOP_SIGNAL, state machine reset");
            return;
    }
    

    // 初始化状态机
    if (u8Start_Stop_signal == START_SIGNAL &&  g_measureCtx.is_StartedFlag == false ) 
    {
        ReadSectionPara_new(&g_stSection_new);
        ReadCablewayPara(&g_stSetCableway);
        ReadAutoMeasurePara(&g_stAutoMeasure);
        ReadRotatorConfig(&g_stRotatorConfig);
        
        // 验证数据长度是否足够
        if (u16datalen < sizeof(AddMeasureCtrl) - sizeof(SeriverCommandHead)) {
            LOG(LOG_ERROR, "Data length is too small for AddMeasureCtrl: %hu < %zu", u16datalen, sizeof(AddMeasureCtrl) - sizeof(SeriverCommandHead));
            
            return;
        }
        
        AddMeasureCtrl stMeasureData;
        memcpy(&stMeasureData.u32WaterLevel, pData, sizeof(AddMeasureCtrl)- sizeof(SeriverCommandHead));

        g_WebSendWaterLevel = stMeasureData.u32WaterLevel;
        
        LOG(LOG_DEBUG,"g_WebSendWaterLevel is %d",g_WebSendWaterLevel);
        uint32_t currentLevel  = g_WebSendWaterLevel == 1000000? g_u32waterLevel : g_WebSendWaterLevel;
        g_ChoosedMode = GetMaeasureMode(g_stAutoMeasure);//获取当前测量模式
        bool getFlag = false;
        for(int i = 0;i< g_stAutoMeasure.stAutoMeaHead.u8ModeNum;i++)//遍历水位每个模式的水位,找到与当前水位匹配的测量模式
        {  
            if(currentLevel >= ( g_stAutoMeasure.stMode[i].stMeaModeHead.u32StartWaterlevel) && currentLevel < ( g_stAutoMeasure.stMode[i].stMeaModeHead.u32EndWaterlevel))
            {
                
                getFlag |= true;
            }
        
        }
        if(getFlag == false)
        {
            LOG(LOG_ERROR,"No matching mode found for current water level");
            SendExecutionResult(ADD_MEASURE,g_u32CommansSeri,ERROR,WATER_LEVEL_ERROR,SD_DRIVE_ID,SD_RTU_ID);
            g_measureCtx.bErrorFlag = true;
            return;
        }
        else
        {
            g_measureCtx.bErrorFlag = false ;
        }

        
        g_measureCtx.is_StartedFlag =true;
        g_measureCtx.allDevicesMeasurementComplete = false;
        g_measureCtx.bCompleteFlag = false;
        if(g_stTyls_config.u8EnableMount)
        {
            g_measureCtx.state = STATE_MOVE_TO_ADJUST_POS_FISH;
        }
        else
        {
            g_measureCtx.state = STATE_FISH_UP;
        }
        
        g_measureCtx.hasDepthMeasurement = false;
        g_measureCtx.hasNcsMeasurement = false;
        g_measureCtx.hasVeAdcpMeasurement = false;
        g_measureCtx.currentStartDistIndex = 0;
        g_measureCtx.bErrorFlag = false;
        g_measurementRecordManager.bRequestfinal_data_NCS = false;
        g_measurementRecordManager.bRequestfinal_data_MUDS = false;
        g_measurementRecordManager.bRequestfinal_data_ROTATOR = false;
        g_measurementRecordManager.bRequestfinal_data_DOPPLER = false;
        g_measurementRecordManager.bRequestfinal_data_TEMP = false;
        memset(&g_measureCtx.stDataReceivedFlag,0,sizeof(g_measureCtx.stDataReceivedFlag));
        g_measureCtx.currentWaterLevel = currentLevel;
        init_measurement_context(stMeasureData.u8SpeedCtrl , g_ChoosedMode,&g_measureCtx); 
        memcpy(&g_measureCtx.measure_time,&g_stMeasureTime,sizeof(MEASURETIME));
        uint8_t depth_send_success = false;
        int retry_count =0; 

        if(g_measureCtx.hasVeAdcpMeasurement)  // 有VE_ADCP,启动
        {
                // 初始化ADCP文件存储
            InitADCPFileStorage();
            
            // 清空往测量数据文件
            ClearADCPDataFile(VE_ADCP_GO);
            ClearADCPDataFile(VE_ADCP_BACK);
        }
        
        if(g_measureCtx.hasDepthMeasurement)
        {
            Start_stop_Sensor_Signal stSignal_inner;
            stSignal_inner.u32Element = g_measureCtx.actureDepthElement;
            stSignal_inner.u8Start_stop_signal = START_SIGNAL;    
                
            
            depth_send_success = false;
            retry_count =0;           
            while (retry_count < MAX_RETRY_COUNT && !depth_send_success) 
            {
                // 发送数据包
                SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
                
                // 等待响应
                pthread_mutex_lock(&g_stFrameResponse.mutex);
                
                // 设置超时时间（1秒）
                struct timespec timeout;
                clock_gettime(CLOCK_REALTIME, &timeout);
                timeout.tv_sec += MAX_RESEND_TIMEOUT_TIME;
                
                int wait_ret = 0;
                while (!g_stFrameResponse.response_received) 
                {
                    wait_ret = pthread_cond_timedwait(&g_stFrameResponse.cond, 
                                                    &g_stFrameResponse.mutex, 
                                                    &timeout);
                    if (wait_ret == ETIMEDOUT) 
                    {
                        // 超时：记录日志,准备重试
                        LOG(LOG_WARNING, "SendSensorStartStopSignal timeout ,(retry %d/%d)", retry_count + 1,MAX_RETRY_COUNT);
                        retry_count++;
                        break;
                    } 
                    else if (wait_ret != 0) 
                    {
                        
                        retry_count = MAX_RETRY_COUNT;
                        break;
                    }
                }
                
                // 检查响应结果
                if (g_stFrameResponse.response_received && g_stFrameResponse.response_result == 0 
                    && g_stFrameResponse.response_emelent == g_stFrameResponse.expected_emelent) 
                {
                    // 响应成功
                    depth_send_success = true;
                    LOG(LOG_DEBUG, "SendSensorStartStopSignal sent successfully,signal is %s",stStart_stop.u8Start_stop_signal == START_SIGNAL ? "START_SIGNAL" : "STOP_SIGNAL");
                }
                pthread_mutex_unlock(&g_stFrameResponse.mutex);
                
                // 重试前短暂延时
                if (!depth_send_success && retry_count < MAX_RETRY_COUNT) 
                {
                    mSleep(200);  // 200ms间隔后重试
                }
            }

        }
       
        if( (g_measureCtx.hasDepthMeasurement && !depth_send_success)  /* || (g_measureCtx.hasVeAdcpMeasurement && !adcp_send_success)   */)
        {
            g_measureCtx.bErrorFlag = true;
            g_measureCtx.is_StartedFlag = false;
            SendExecutionResult(ADD_MEASURE,g_u32CommansSeri,ERROR,START_SENSOR_ERROR,SD_DRIVE_ID,SD_RTU_ID);
            LOG(LOG_ERROR, "Send Sensor start command failed!");
            return;
        }
        g_measureCtx.u64MeasureStartTime = getCurrentTimeMs();
        SendExecutionResult(ADD_MEASURE,g_u32CommansSeri,SUCCESS,NO_ERROR,SD_DRIVE_ID,SD_RTU_ID);
        

    }     
    g_workmode = MEASURE_MODE;
    // 运行状态机 
    measurementStateMachine();

}


void Pause_continue_task(void * arg)
{
    assert(arg != NULL);
    
    CommandProcParam *pstCommandPara = (CommandProcParam *)arg;
    
    // 验证参数
    if (pstCommandPara->u16datalen > 1024) { // 根据实际需要调整
        LOG(LOG_ERROR, "Invalid data length in Pause_continue_task: %hu", pstCommandPara->u16datalen);
        return;
    }
    
    // 验证pData指针
    if (pstCommandPara->pData == NULL && pstCommandPara->u16datalen > 0) {
        LOG(LOG_ERROR, "pData is NULL but data length is %hu", pstCommandPara->u16datalen);
        return;
    }
    
    // 拷贝参数以避免在任务执行过程中参数被修改
    CommandProcParam stCommandPara = *pstCommandPara;
    uint8_t *pData = stCommandPara.pData;
    uint8_t taskaction = pData[0];
    Start_stop_signal_inner stStart_stop;
    memset(&stStart_stop, 0, sizeof(stStart_stop));     /* 只填要素/启停位，其余清零 */
    stStart_stop.u8Start_stop_signal = taskaction;
    // 处理控制指令
    switch (taskaction) 
    {
        case PAUSE_SIGNAL:
            /* 简化引擎在跑时同步到简化状态机，否则走原状态机 */
            if (g_stTyls_config.u8MeasureEngine == 1 && SimpleMeasure_IsRunning())
            {
                SimpleMeasure_Pause();
                LOG(LOG_DEBUG, "Pause_continue_task: 已暂停简化状态机");
            }
            else
            {
                handle_pause_command();
            }
            return;
        case RESUME_SIGNAL:
            if (g_stTyls_config.u8MeasureEngine == 1 && SimpleMeasure_IsRunning())
            {
                SimpleMeasure_Resume();
                LOG(LOG_DEBUG, "Pause_continue_task: 已继续简化状态机");
            }
            else
            {
                handle_resume_command();
            }
            return;
        case STOP_SIGNAL:
        {
            bool bSimpleRunning = SimpleMeasure_IsRunning();
            /* 用 is_StartedFlag 判断"原状态机是否在测"，不要用 state：
               枚举 STATE_CAR_GOHOME=0，全局零初始化会被误判成运行中 */
            bool bLegacyRunning = g_measureCtx.is_StartedFlag;

            /* 停止本次测量：两套引擎都停一次（未运行的调用内部自会返回）。
               测流状态机在 DRIVE 侧，这里才是真正的"停测流"；
               CAR 只是传感器执行端，只有确实有测量在跑时才通知它停传感器。 */
            SimpleMeasure_Stop();

            stop_all_movements();
            g_measureCtx.is_StartedFlag = false;

            if (bLegacyRunning)
            {
                stStart_stop.u32Element = ALLDEVICE;
                stStart_stop.u8Start_stop_signal = STOP_SIGNAL;
                send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID,stStart_stop);

                update_measurement_end_time_by_element_mask(ALLDEVICE, time(NULL));
            }

            LOG(LOG_DEBUG, "Pause_continue_task: STOP 完成 (simple_running=%d legacy_running=%d)",
                bSimpleRunning, bLegacyRunning);

            pthread_mutex_lock(&g_measureCtx.lock);
            g_measureCtx.state =  STATE_IDLE;
            cancel_timeout_timer(&g_measureCtx.timeoutTimer);
            pthread_mutex_unlock(&g_measureCtx.lock);
            return;
        }
        default:
            return;
    }
}

void Add_measure_task(void *arg)
{
    if (!arg) 
    {
        LOG(LOG_ERROR, "NULL argument in Add_measure_task");
        return;
    }

    CommandProcParam *param = (CommandProcParam *)arg;
    
    // 参数有效性检查（保留）
    if (param->u16datalen > 1024) 
    {
        LOG(LOG_ERROR, "Invalid data length: %u (max 1024)", param->u16datalen);
        
        // 安全释放：确保只释放一次
        if (param->pData) 
        {
            free(param->pData);
            param->pData = NULL;  // 标记已释放,避免重复
        }
        free(param);
        return;
    }
    
    // 指针有效性检查（可选）
    if (param->u16datalen > 0 && !param->pData) 
    {
        LOG(LOG_ERROR, "Non-zero length %u with NULL pData", param->u16datalen);
        free(param);
        return;
    }
    reset_measurement_state_machine();
    g_measureCtx.is_StartedFlag =false;
    LOG(LOG_DEBUG, "Add_measure_task: len=%u ptr=%p", param->u16datalen, param->pData);
    
    // 循环执行状态机
    while(1) 
    {
        Add_measure_Proc(param); 
        
        // 检查退出条件
        pthread_mutex_lock(&g_measureCtx.lock);
        int current_state = g_measureCtx.state;
        pthread_mutex_unlock(&g_measureCtx.lock);
        
        if(g_measureCtx.bErrorFlag)
        {
            LOG(LOG_ERROR, "Error flag set in Add_measure_task");
            g_measureCtx.bErrorFlag = 0;
            break;
        }

        if (current_state == STATE_IDLE ) 
        {
            LOG(LOG_DEBUG, "Add_measure_task: Exiting task");
            break;
        }
        
        usleep(20000); // 20ms延时
    }
    
    
    // 任务完成后释放内存
    if (param->pData) 
    free(param->pData);
    free(param);
}


// 在暂停期间监控关键参数
void monitor_safety_during_pause(void) {
    static uint64_t lastCheck = 0;
    uint64_t currentTime = get_current_time_ms();
    
    // 每5秒检查一次
    if (currentTime - lastCheck < 5000) {
        return;
    }
    
    lastCheck = currentTime;
    
    // 1. 检查电池电压
    // float batteryVoltage = read_battery_voltage();
    // if (batteryVoltage < g_stSetCableway.stSetCablewayBody.u16HoriLowestVol || batteryVoltage < g_stSetCableway.stSetCablewayBody.u16VeriLowestVol) {
    //     LOG(LOG_WARNING, "Low battery during pause: %.1fV", batteryVoltage);
    //     // 发送警报
    //     //send_alert(ALERT_LOW_BATTERY, batteryVoltage);
    // }
    
    // 2. 检查水位变化
    /* float waterLevel = get_water_level();
    if (fabs(waterLevel - g_measureCtx.pausePosition.targetFishSpace) > WATER_LEVEL_CHANGE_THRESHOLD) {
        LOG(LOG_WARNING, "Significant water level change during pause: %.2f -> %.2f m", 
            g_measureCtx.pausePosition.targetFishSpace, waterLevel);
        send_alert(ALERT_WATER_LEVEL_CHANGE, waterLevel);
    } */
    
    
    // 4. 记录暂停时间
    uint64_t pauseDuration = currentTime - g_measureCtx.pauseStartTime;
    LOG(LOG_INFO, "System paused for %llu seconds", pauseDuration / 1000);
}





/**
 * @brief 重置测量状态机到初始状态
 * 
 * 该函数用于在测量完成、停止测量或紧急停止时,
 * 将状态机完全重置到初始状态,确保下次测量能正确开始
 */
/**
 * @brief 重置测量状态机到初始状态
 * 
 * 该函数用于在测量完成、停止测量或紧急停止时,
 * 将状态机完全重置到初始状态,确保下次测量能正确开始
 */
void reset_measurement_state_machine(void)
{
    LOG(LOG_DEBUG, "Resetting measurement state machine");
    
    pthread_mutex_lock(&g_measureCtx.lock);
    
    // 1. 停止所有运动
    //stop_all_movements();
    
    // 2. 取消所有定时器
    if (g_measureCtx.timeoutTimer.timer_id != -1) {
        cancel_timeout_timer(&g_measureCtx.timeoutTimer);
        g_measureCtx.timeoutTimer.timer_id = -1;
        g_measureCtx.timeoutTimer.timeout_ms = 0;
        g_measureCtx.timeoutTimer.start_time = 0;
    }
    
    // 3. 重置暂停相关的计时器
    if (g_measureCtx.prePauseTimer.timer_id != -1) {
        cancel_timeout_timer(&g_measureCtx.prePauseTimer);
        g_measureCtx.prePauseTimer.timer_id = -1;
        g_measureCtx.prePauseTimer.timeout_ms = 0;
        g_measureCtx.prePauseTimer.start_time = 0;
    }
    
    // 4. 重置状态机状态
    g_measureCtx.state = STATE_IDLE;
    //g_measureCtx.is_StartedFlag = false;  // 确保这个标志被重置
    g_measureCtx.bCompleteFlag = false;
    g_measureCtx.paused = false;
    g_measureCtx.bErrorFlag = false;
    g_measureCtx.allDevicesMeasurementComplete = false;
    
    // 5. 重置测量索引
    g_measureCtx.currentStartDistIndex = 0;
    
    // 6. 重置数据接收标志
    memset(&g_measureCtx.stDataReceivedFlag, 0, sizeof(DataReceivedFlag));
    
    // 7. 重置调整标志
    g_measureCtx.bSpeedDownFlag = false;
    g_measureCtx.adcpAdjustmentActive = false;
    g_measureCtx.deepthAdjustmentActive = false;
    
    // 8. 重置重发计数
    g_measureCtx.ResendCount = 0;
    g_measureCtx.Start_measure_ACK = false;  // 使用布尔值更清晰
    
    // 9. 重置测量设备标志
    g_measureCtx.hasVeAdcpMeasurement = false;
    g_measureCtx.hasDepthMeasurement = false;
    g_measureCtx.hasNcsMeasurement = false;
    g_measureCtx.hasOnlyNCSMeasurement = false;
    g_measureCtx.bNCSDataRequested = false;
    
    // 10. 重置位置信息
    g_measureCtx.currentTarget.targetCarSpace = 0.0f;
    g_measureCtx.currentTarget.targetFishSpace = 0.0f;
    g_measureCtx.currentTarget.tolerance = DEFAULT_TOLERANCE;  // 设置默认容差
    
    g_measureCtx.fLastCarPosition = 0.0f;
    g_measureCtx.fLastFishPosition = 0.0f;
    
    // 11. 重置时间戳
    g_measureCtx.u64CmdSendTime = 0;
    g_measureCtx.u64LastCarStopTime = 0;
    g_measureCtx.u64LastFishStopTime = 0;
    g_measureCtx.u64LastRequestVE_ADCPTime = 0;
    g_measureCtx.u64LineStartTime = 0;
    g_measureCtx.u64LineStopTime = 0;
    g_measureCtx.u64MeasureStartTime = 0;
    g_measureCtx.u64RecordTime = 0;
    g_measureCtx.pauseStartTime = 0;
    g_measureCtx.adcp_go_endtime = 0;
    
    // 12. 重置深度信息
    g_measureCtx.currentAdcpDepth = 0.0f;
    g_measureCtx.currentDepthDepth = 0.0f;
    g_measureCtx.fAirDraft = 0.0f;
    g_measureCtx.fInwaterDepth = 0.0f;
    
    // 13. 重置初始位置信息
    g_measureCtx.initialAdcpDepth = 0.0f;
    g_measureCtx.initialCatenaryDepth = 0.0f;
    g_measureCtx.initialCarPosition = 0.0f;
    
    // 14. 重置暂停相关信息
    g_measureCtx.prePauseState = STATE_IDLE;
    g_measureCtx.preCarMotorState = IS_STOP_STATE;
    g_measureCtx.preFishMotorState = IS_STOP_STATE;
    g_measureCtx.pausePosition.targetCarSpace = 0.0f;
    g_measureCtx.pausePosition.targetFishSpace = 0.0f;
    g_measureCtx.pausePosition.tolerance = DEFAULT_TOLERANCE;
    
    // 15. 重置水面信号
    g_measureCtx.surfaceSignals.surface_top = false;
    g_measureCtx.surfaceSignals.surface_bottom = false;
    
    // 16. 重置VE_ADCP位置信息
    g_measureCtx.i32VE_ADCPStartpos = 0x7FFFFFFF;
    g_measureCtx.i32VE_ADCPEndpos = 0;
    
    // 17. 重置当前设备元素
    g_measureCtx.currentElement = 0;
    
    // 18. 重置ADCP调整步长
    g_measureCtx.adcpAdjustmentStep = DEFAULT_ADJUSTMENT_STEP;
    g_measureCtx.DepthAdjustmentStep = DEFAULT_ADJUSTMENT_STEP;
    
    // 19. 重置帧响应状态
    g_stFrameResponse.response_received = false;
    g_stFrameResponse.response_result = 0;
    g_stFrameResponse.response_emelent = 0;
    g_stFrameResponse.expected_emelent = 0;
    
    pthread_mutex_unlock(&g_measureCtx.lock);
    
    // 20. 重置电机状态显示
    g_stUpCommandGroup.stBasicState.u8HoriCtrlState = IS_STOP_STATE;
    g_stUpCommandGroup.stBasicState.u8VeriCtrlState = IS_STOP_STATE;
    
    g_measureCtx.u8MeasureState = MEASURE_IDLE;
    LOG(LOG_DEBUG, "Measurement state machine reset completed");
}


