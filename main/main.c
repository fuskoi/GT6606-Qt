#include <signal.h>
#include "CRC.h"
#include "timer_manager.h"
#include "log.h"
#include "SL651_2014.h"
#include "sensor_proc.h"
#include "Relay.h"
#include "smoothmonitor.h"
#include "record_data.h"
#include "task_queue.h"
#include "dma_5213.h"
#include "Relay.h"
#include "Encoder.h"
#include "WaterLevel.h"
#include "zigbee_Data_proc.h"
#include "Delta_Motor.h"
#include "dacai.h"
#include "Radar_Speed.h"
#include "MeasurementDataStore.h"
#include "Coulomb.h"
#include "Doppler.h"
#include "lingkuai_adcp.h"
#include "tcp_interface.h"
#include "send_queue.h"
#include "sichuan_ams.h"
#include "simple_measure.h"
#include "RDI_ADCP.h"
#include "UM982.h"
#include "../xunhuan/XunhuanApp.h"
#include "build_version.h"

// 忽略SIGPIPE信号,防止send到已关闭的连接导致进程退出

float g_fCarCircumference;
#define SEND_INTERVEL_WORK   2000
#define SEND_INTERVEL_STANDBY (1000 * 120)

static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
static time_t last_active_time;
static int exit_flag = 0;

int g_EncoderTimer = 0;
void CheckOperateState(void * arg);
uint8_t g_workmode = IDEL_MODE;

static int NULL_TASK_ID = -1;
uint32_t g_u32CommansSeri = 0;





void updateActiveTime()
 {
    pthread_mutex_lock(&mutex);
    if(exit_flag)
    {
        //执行待机操作
    }
    exit_flag = 0;
    last_active_time = time(NULL); // 更新最后活动时间
    
    pthread_mutex_unlock(&mutex);
 }
/**
 * 检查操作状态函数
 * 本函数用于定期检查系统是否需要进入待机模式
 * 如果系统在指定时间内没有活动,将触发待机操作
 * 
 * @param arg 保留参数,目前未使用
 */
void CheckOperateState(void * arg)
{
    // 检查系统是否已经设置为退出状态
    if (!exit_flag) 
    {
        // 加锁,以确保时间读取的原子性
        pthread_mutex_lock(&mutex);
        
        // 获取当前时间
        time_t now = time(NULL);
        
        // 计算自上次活动以来的时间差
        time_t elapsed = now - last_active_time;
        
        // 解锁,释放资源
        pthread_mutex_unlock(&mutex);
        
        // 检查是否达到待机时间阈值
        if (elapsed >= g_stTyls_config.u16timeout_Intervel ) 
        {
            // 打印进入待机状态的时间
            LOG(LOG_DEBUG,"into standby time is %ld",now);
            
            // 设置退出标志,表明系统需要退出或重置
            exit_flag = 1;
            
            // 调用电机驱动关闭函数,进入待机模式
  
        } 
    }
}






 int Xunhuan_BusinessStart(void)
{   
    
    int base_delay = 1000;

    /* 统一时区：设备 RTC/BCD 时间都是本地时间(东八区)，
       若 /etc/TZ 缺失，glibc 默认按 UTC，会导致 mktime 换算差 28800 秒
       （内部帧时间比较、历史数据时间都会错） */
    setenv("TZ", "CST-8", 1);
    tzset();

    log_init();                          //日志初始化
    /* 注意 LogLevel 枚举是 INFO=0 < DEBUG=1 < WARNING=2 < ERROR=3，
       log_write 里是 "level < log_filter 就丢弃"，所以设成 LOG_DEBUG 反而会把 INFO 全过滤掉
       （[简化测流] 方案已设置/开始、收到四川测流方案 等都是 INFO）。
       这里默认 INFO(=0)，打印全部级别；可用 tyls.conf 的 LOG_LEVEL 覆盖(0=全部,1=只看DEBUG+,2=WARNING+,3=ERROR)。 */
    set_log_level(LOG_INFO);
    GlobalInit();
    InitDevice();                        //设备初始化
    InitMeasureConfig();                 //测量参数初始化 
    timer_init();                        //多定时器初始化  
    
    InitWatchDog();                      //看门狗初始化
    Record_file_init();                   //初始化记录数据文件
    //g_threadpool = thread_pool_create(4);//创建线程池
    
    if(g_WatchDogFd > 0)
    {
        /* 看门狗优先由独立线程喂：
           定时器喂狗（add_timer + FeedWatchDog）跑在 timer_manager 的单线程里，
           任何一个回调阻塞超过超时时间就会饿死喂狗 → 整机被复位。
           独立线程不依赖 timer_manager，所以正常路径下不再注册喂狗定时器；
           只有线程创建失败才退回老的定时器喂狗方式。 */
        pthread_t wd_tid;
        if (pthread_create(&wd_tid, NULL, WatchdogFeedThread, NULL) == 0)
        {
            pthread_detach(wd_tid);
            LOG(LOG_DEBUG, "看门狗由独立线程喂狗（不再注册喂狗定时器）");
        }
        else
        {
            LOG(LOG_ERROR, "独立喂狗线程创建失败(%s)，退回定时器喂狗", strerror(errno));
            add_timer(1000,1000,TIMER_REPEAT,0,FeedWatchDog,NULL,NULL_TASK_ID);  //兜底：每秒喂狗一次
        }

        sleep(1);
    }
	
    updateActiveTime();//更新最近操作时间
    LOG(LOG_INFO, "version=%s build_epoch=%ld", XUNHUAN_APP_VERSION, (long)BUILD_EPOCH);
	/*上行报文参数*/
    //set_log_level(g_stTcpConfig.log_level);            // 设置日志记录级别
    
    g_stM2UpFramepara.center_addr = g_CenterStationID;
    memcpy(g_stM2UpFramepara.tele_addr,g_RTUID,5) ;
    if (IsDtuSerialEnabled()) {
        g_stM2UpFramepara.fd = g_stDevicelist.UartList[g_stDevicelist.DTU].i32fd;
    } else {
        g_stM2UpFramepara.fd = -1; /* 无串口 DTU：SL651/平台上报走 TCP（板载 4G） */
        LOG(LOG_INFO, "Platform uplink via TCP/4G (no serial DTU)");
    }
    LOG(LOG_DEBUG,"g_stM2UpFramepara.fd IS %d",g_stM2UpFramepara.fd);
    g_stM2UpFramepara.password = 0x1234;
    
    ReadWaterLevel(NULL);
	#ifdef RTU_DEVICE
    signal(SIGPIPE, SIG_IGN);       // 忽略SIGPIPE：TCP对端断开时写socket不杀进程
    init_rtu_direct_tcp_server();   // RTU<->DRIVE 独立TCP服务端(监听RTU_TCP_PORT)
    SichuanAms_Init();              // 四川 AMS 操控规约（按配置启用,与现有WEB通道并存）
    add_timer(base_delay, 0, TIMER_ONCE, 0, sendSpeedAndSectionSeir, NULL,NULL_TASK_ID);           //上报测流和断面序号
    add_timer(base_delay += 100,1000, TIMER_REPEAT, 0, SendStatusFrame, NULL,NULL_TASK_ID);              //每秒发送一次基本状态
    add_timer(base_delay += 100,1000,TIMER_REPEAT,0,ReadWaterLevelper5min,NULL,NULL_TASK_ID);                           //每5分钟读取一次水位状态
    
    add_timer(base_delay +=100, 30 * 1000 ,TIMER_REPEAT, 0, SendWaterLevel_Inner, NULL,NULL_TASK_ID);
    /* RTU 本机继电器供电电压采样（原先只在 DRIVE 侧轮询，导致界面 RTU 电压一直为 0） */
    add_timer(base_delay += 100, 1000, TIMER_REPEAT, 0, Read_Driver_status, NULL, NULL_TASK_ID);
    //SendWaterLevel_Inner(NULL);
    
    #elif defined(DRIVE_DEVICE)
    touchScreenInit();
    signal(SIGPIPE, SIG_IGN);
    init_drive_rtu_direct_tcp();    // DRIVE<->RTU 独立TCP客户端(连接RTU_TCP_IP:RTU_TCP_PORT)
    SimpleMeasure_Init();           // 简化测流状态机（按 MEASURE_ENGINE 启用）
    Relay_MotorBreak(RELAY_COM0_ADDR);
    usleep(SLEEP_TIME_50_MS);
    Relay_MotorBreak(RELAY_COM1_ADDR);
    ResetEncoder(g_stDeviceAddr.u8Encoder_car);
    usleep(SLEEP_TIME_50_MS);
    Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
    usleep(SLEEP_TIME_50_MS);
    Relay_MotorDrivePowerOFF(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
    sleep(2);
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM0_ADDR);
    usleep(SLEEP_TIME_50_MS);
    Relay_MotorDrivePowerON(g_stDeviceAddr.u8Relay_2_port_power,RELAY_COM1_ADDR);
    /* 驱动器上电后需要一点时间完成自检才能响应 Modbus 写命令：
       原来只等 50ms，第一次"失能"往往收不到应答（日志里的 disable ack timeout）。
       这里给 300ms 的稳定时间，代价是启动多 0.25 秒。 */
    usleep(300 * 1000);
    Detla_motor_Stop(MOTOR_CAR,SPEED_1);
    usleep(SLEEP_TIME_50_MS);
    Detla_motor_Stop(MOTOR_FISH,SPEED_1);
    usleep(SLEEP_TIME_50_MS);

    ResetEncoder(g_stDeviceAddr.u8Encoder_fish);
    LOG(LOG_DEBUG,"g_stSetCableway.stSetCablewayBody.u16HoriWheelDm : %d",g_stSetCableway.stSetCablewayBody.u16HoriWheelDm);
    g_fCarCircumference = GenerateEncodercircumference((float)(g_stSetCableway.stSetCablewayBody.u16HoriWheelDm) / 10  ); // 
#ifndef XUNHUAN_QT_APP
    dacai_init();
#endif
    init_measurement_record_manager();
    g_stEncoderPara.fFishCircumference = GenerateEncodercircumference((float)g_stSetCableway.stSetCablewayBody.u16VeriEncoderDm  / 10  );//
    // 初始化UM982模块
    um982_init();
    
    // 根据全局变量初始化基准点
    um982_init_base_point();

    //uint64_t currentime_ms = getCurrentTimeMs();
    //RequestMeasurementData_Inner(NCS,(uint64_t)currentime_ms - 5* 60 * 1000,(uint64_t)currentime_ms);


    //Motor_Init();//初始化电机
    sleep(2);
    add_timer(base_delay +=100, 1000, TIMER_REPEAT, 0, SendStatusFrame_drive, NULL,NULL_TASK_ID);              //每秒发送一次基本状态
    //add_timer(base_delay +=100, 20 ,TIMER_REPEAT, 0, ReadMotorDIStatusTask, NULL,NULL_TASK_ID);      //每20ms读取电机DI状态
    //add_timer(base_delay +=100, 100 ,TIMER_REPEAT, 0, ReadDIStatusCmd, NULL,NULL_TASK_ID);      //每10ms读取开关输入状态 
#ifndef XUNHUAN_QT_APP
    add_timer(base_delay += 100,500,TIMER_REPEAT,0,(void *)ReportDeviceStatus,NULL,NULL_TASK_ID); // 每秒上报触摸屏数据
#endif
    /* DMA5213 直挂 DRIVE：轮询 DI0 转子计数，供测流/UI 实时使用 */
    if (g_stDevicelist.DMA_5213 >= 0
        && g_stDevicelist.DMA_5213 < MAX_UART_NUM
        && g_stDevicelist.UartList[g_stDevicelist.DMA_5213].staticUartType == DMA_5213_TYPE) {
        add_timer(base_delay += 100, 200, TIMER_REPEAT, 0, Read_Status_and_ValueCmd, NULL, NULL_TASK_ID);
        LOG(LOG_INFO, "DRIVE local DMA5213 poll enabled (COM%d)", g_stDevicelist.DMA_5213 + 1);
    }
    //add_timer(base_delay +=100,10000,TIMER_REPEAT,0,ErrorStateProc,NULL,NULL_TASK_ID);                           //每10秒读取一次错误状态
    //EncoderReadingInit();
    MotorReadingInit();
    
    sleep(1);
    // pthread_t tid;
    //if (pthread_create(&tid, NULL, findOriginalPoint, NULL) != 0) {
    //     LOG(LOG_ERROR, "Failed to create findOriginalPoint thread for DRIVE");
    //     return ERROR;
    // }
    // pthread_detach(tid);
    // LOG(LOG_DEBUG, "findOriginalPoint created for FISH");
    //task_queue_add(&g_stUartDataTool[g_stDevicelist.DC_Motor].taskQueue, findOriginalPoint, NULL, 0, 0);

    add_timer(base_delay +=100, 1000 ,TIMER_REPEAT, 0, SendOriginalLimitask, NULL,NULL_TASK_ID);      //每100ms判断是否需要发送原点限位
    add_timer(base_delay +=100,5000,TIMER_REPEAT,0,MotorErrorCheckTask,NULL,NULL_TASK_ID);          //每5s检查电机错误
    add_timer(base_delay +=100,1000,TIMER_REPEAT,0,Read_Driver_status,NULL,NULL_TASK_ID);          //每s检查驱动开关状态
    
    
    // Start_stop_Sensor_Signal stSignal_inner;
    // stSignal_inner.u32Element = NCS ;
    // stSignal_inner.u8Start_stop_signal = START_SIGNAL; 
    // 发送数据包
    //SendSensorStartStopSignal(SD_DRIVE_ID,SD_CAR_ID,stSignal_inner);

    //sleep(10);
    //add_timer(base_delay += 100,1000,TIMER_REPEAT,0,testRequestData,NULL,NULL_TASK_ID); // 请求数据测试
    // add_timer(base_delay += 1  * 60* 1000,3 * 60* 1000,TIMER_REPEAT,0,testRequestFinalData,NULL,NULL_TASK_ID); // 请求数据测试

    cableLengthToStartDistance(&g_stSection_new,6150);

    #elif defined(CAR_DEVICE )

    DMA_5213_POWER_OFF(RS485_COM);//关闭编码器电源
    sleep(1);
    DMA_5213_POWER_ON(RS485_COM);//打开编码器电源
    sleep(1);
    //ResetEncoder(g_stDeviceAddr.u8Encoder_fish_incar);//重置编码器
    //usleep(SLEEP_TIME_50_MS);
    add_timer(base_delay +=100, 1000, TIMER_REPEAT, 0, SendStatusFrame_car, NULL,NULL_TASK_ID);              //每秒发送一次基本状态
    add_timer(base_delay += 100, 100, TIMER_REPEAT, 0, Read_DI_DO_StatusCmd, NULL,NULL_TASK_ID);         //每100读取一次输入输出端口状态
    add_timer(base_delay += 100, 50, TIMER_REPEAT, 0, ReadEncoderDistencs, NULL,NULL_TASK_ID);           //每25毫秒读取一次小车编码器状态
    add_timer(base_delay += 100, 10000, TIMER_REPEAT, 0, ReadBatteryState, NULL,NULL_TASK_ID);
    //add_timer(base_delay += 100, 1000, TIMER_REPEAT, 0, status_monitoring_thread, NULL,NULL_TASK_ID);       //每秒监控定位模块状态
    InitAutoMeasurementStore(); 
    g_stEncoderPara.fFishCircumference = GenerateEncodercircumference(g_stSetCableway.stSetCablewayBody.u16VeriEncoderDm);
    signal(SIGPIPE, SIG_IGN);
    //DMA_5213_POWER_ON(RS232_COM);//打开232电源
    //sleep(2);
    //DMA_5213_POWER_OFF(RS232_COM);//关闭232电源
   
    
    
    // Start_stop_Sensor_Signal stSignal_inner;
    // stSignal_inner.u32Element = VE_ADCP;
    // stSignal_inner.u8Start_stop_signal = START_SIGNAL;
    
    // // 发送数据包
    // SendSensorStartStopSignal(SD_DRIVE_ID,SD_FISH_ID,stSignal_inner);
    // sleep(10);

    // add_timer(base_delay += 100,500,TIMER_REPEAT,0,testRequestData,NULL,NULL_TASK_ID); // 请求数据测试
    //add_timer(base_delay += 3 * 60* 1000,3 * 60* 1000,TIMER_REPEAT,0,testRequestFinalData,NULL,NULL_TASK_ID); // 请求数据测试
    //QueryAddrCmd();
    //QueryAddrCmd();
    //SendQueryCmd(g_stDeviceAddr.u8Radar_Speed);
    //SendQueryCmd(g_stDeviceAddr.u8Radar_Speed);
    //Start_stop_signal_inner stStart_stopSig = Get_Start_stopPara(7800,0,NCS,START_SIGNAL);
    //send_startFlag_inner(SD_DRIVE_ID,SD_CAR_ID, stStart_stopSig);  //给小车主机发送走航NCS启动信号
    #elif defined( FISH_DEVICE)
    
    g_stUpCommandGroup.stBasicState.u8FishState = NORMAL_STATE;
    InitAutoMeasurementStore();              //初始化测量数据存储
    add_timer(base_delay += 100, 200, TIMER_REPEAT, 0, Read_Status_and_ValueCmd, NULL,NULL_TASK_ID);
    add_timer(base_delay += 100, 5000, TIMER_REPEAT, 0, SendStatusFrame_fish, NULL,NULL_TASK_ID);              //每秒发送一次基本状态
    add_timer(base_delay += 100, 10* 60* 1000, TIMER_REPEAT, 0, Sed_wipe_proc, NULL,NULL_TASK_ID);  //每10分钟发送一次刮镜头
    //add_timer(base_delay += 100, 1000, TIMER_REPEAT, 0, testSendata, NULL,NULL_TASK_ID);
    
    if(g_stTyls_config.u8ADCP_type == LINGKUAI_ADCP)
    {
        add_timer(base_delay += 100, 100, TIMER_REPEAT, 0, (void (*)(void *))ADCP_StateMachine_TimerProcess, NULL,NULL_TASK_ID);  //veadcp状态机
    }
    else if(g_stTyls_config.u8ADCP_type == RDI_ADCP)
    {
        add_timer(base_delay += 100, 100, TIMER_REPEAT, 0, (void (*)(void *))RDI_StateMachine_TimerProcess, NULL,NULL_TASK_ID);
    }
    rdi_module_init();
    DMA_5213_POWER_OFF(RS232_COM);
    sleep(1);
    DMA_5213_POWER_OFF(RS485_COM);
    sleep(1);
    DMA_5213_POWER_ON(RS485_COM);
    sleep(1);
    DMA_5213_POWER_ON(RS232_COM);
    sed_wipe_lens();
    
    //send_Doppler_start();
    //sleep(2);
    //add_timer(base_delay += 100, 1000, TIMER_REPEAT, 0, Doppler_ReadDataCmd, NULL,NULL_TASK_ID);
    //for(int  i = 0;i< 9;i++)
    //{
        //send_Lingkuai_ADCP_CONFIG_1();
        //sleep(1);

    //} 
    //send_Lingkuai_ADCP_CONFIG_2();
    //set_adcp_start_signal(true);
    //g_adcpSM.state = ADCP_STATE_IDLE;
    
    #endif
    //add_timer(3000, 10000, TIMER_REPEAT, 0, ReadBatteryState, NULL);                       //每10秒读取电池状态
    //add_timer(base_delay+=100, 10000, TIMER_REPEAT, 0, CheckOperateState, NULL,NULL_TASK_ID);                      //每10秒读取操作状态,确定是否进入待机模式
    
    
    
    //add_timer(8000,1000,TIMER_REPEAT,0,CheckFixtimeAndHourlyFrame,&g_stM2UpFramepara,NULL_TASK_ID);     //每秒检查是否需要发送定时报和小时报

    LOG(LOG_INFO, "Xunhuan business ready");
    return 0;
}

#ifndef XUNHUAN_QT_APP
int main(void)
{
    if (Xunhuan_BusinessStart() != 0)
        return -1;

    while (1)
    {
        mSleep(1000);
    }
    log_close();
    StopTcpCommunication();
    SendQueue_Destroy();
    printf("main thread is stop!\n");
    return 0;
}
#endif




 











