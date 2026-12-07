#include "dma_5213.h"
#include "log.h"
#include "task_queue.h"
#include "zigbee_Data_proc.h"
#include "CRC.h"
#include "Delta_Motor.h"
#include "Relay.h"
#include "task_queue.h"
#include "Encoder.h"
#include "MeasurementDataStore.h"
#include "SL651_2014.h"
#include "sensor_proc.h"
#include "smoothmonitor.h"
#include "traditional_rotator.h"
#include <string.h>
DMA_5213_Para_Group g_stDMA_5213_Para_Group;
DMA_5213_DOSTATUS g_stDOSTATUS;
ReportFishWaterStatus_Inner g_stFishWaterStatus;
DMA_5213_MOTOR_CTRL stMotorCtrl;      /* BSS 零初始化 */
uint16_t g_u16voltage;   //  电压值
bool g_bRelayCtrlSuccess = false;


int DMA_5213_SendDataCmd(uint8_t SubAddr,uint8_t FuncCode, uint16_t RegAddr,uint16_t RegNum)
{
    if (g_stDevicelist.DMA_5213 < 0 || g_stDevicelist.DMA_5213 >= MAX_UART_NUM
        || g_stDevicelist.UartList[g_stDevicelist.DMA_5213].i32fd <= 0) {
        return ERROR;
    }

	uint8_t buffer[24] = {0};
	MODBUS_FRAME stSendFrame;
	//printf("sizeof(ModbusSendFrame) is %d\n",sizeof(ModbusSendFrame));
	stSendFrame.u8SlaveAddr = SubAddr;
	stSendFrame.u8FunctionCode = FuncCode;
	stSendFrame.u16StartAddr = RegAddr;
	stSendFrame.u16data = RegNum;
	stSendFrame.u16StartAddr = swap_u16(stSendFrame.u16StartAddr);
    stSendFrame.u16data = swap_u16(stSendFrame.u16data);
	stSendFrame.u16CRC = CRC16_Modbus((uint8_t *)&stSendFrame, sizeof(MODBUS_FRAME) - 2);
	stSendFrame.u16CRC = swap_u16(stSendFrame.u16CRC);
	memcpy(buffer,(uint8_t * )&stSendFrame,sizeof(MODBUS_FRAME));
	//LOG(LOG_DEBUG,"Sensor send data is");
	//LOG_ARRAY(LOG_DEBUG,buffer,sizeof(MODBUS_FRAME),"%02x");
    #ifdef FISH_DEVICE
    write(g_stDevicelist.UartList[g_stDevicelist.DMA_5213].i32fd, buffer, sizeof(MODBUS_FRAME));
    #else
    write(g_stDevicelist.UartList[g_stDevicelist.DMA_5213].i32fd, buffer, sizeof(MODBUS_FRAME));
    #endif
	
	return SUCCESS;
}




void ReadDIStatusCmd()
{
	int uartIndex = g_stDevicelist.DMA_5213;
    if (uartIndex < 0 || uartIndex >= MAX_UART_NUM) { // 假设 MAX_UART_LIST_SIZE 是最大数量
        return;
    }
	
    // 加锁,确保线程安全
    //pthread_mutex_lock(&g_stUartDataTool[g_stDevicelist.DMA_5213].logic_mutex);
	g_stDMA_5213_Para_Group.stDataFlag.u8ReadStatusFlag =1;	
	DMA_5213_SendDataCmd(g_stDeviceAddr.u8DMA_5213, MODBUS_READ_CODE, SWITCH_DI_STATUS, 2);
	//pthread_mutex_unlock(&g_stUartDataTool[g_stDevicelist.DMA_5213].logic_mutex);
}

void ResetRotatorValue(void * arg)
{
    // 记录函数执行日志,便于调试和追踪
    LOG(LOG_DEBUG,"ResetRotatorValue");
    
    // 向转子传感器发送重置值命令,重置内部值
    DMA_5213_SendDataCmd(g_stDeviceAddr.u8DMA_5213,MODBUS_WRITE_CODE,SWITCH_RESET_VALUE_REG,0x000f);
}

void Read_Status_and_ValueCmd()
{
    
    // 加锁,确保线程安全
    //pthread_mutex_lock(&g_stUartDataTool[fd].logic_mutex);
	g_stDMA_5213_Para_Group.stDataFlag.u8ReadValueFlag =1;	 
    DMA_5213_SendDataCmd(g_stDeviceAddr.u8DMA_5213, MODBUS_READ_CODE, DMA_5213_VOLTAGE, 9);//从电压值寄存器开始,读取9个寄存器
    //回复实例 ：01 03 12 30 6A 0C 80 0C 80 00 1F 00 00 00 00 00 00 00 00 00 03 A1 4C 
	//pthread_mutex_unlock(&g_stUartDataTool[fd].logic_mutex);
}

/*
读取驱动器供电继电器的状态命令函数
*/ 
void Read_Driver_status()
{
    static int s_log_count = 0;
    /* SET_LOG_LEVEL=1 时 INFO 会被滤掉，轮询痕迹用 DEBUG */
    if ((s_log_count++ % 10) == 0) {
        LOG(LOG_DEBUG, "Poll RTU relay voltage (addr=%u fd=%d)",
            (unsigned)g_stDeviceAddr.u8Relay_2_port_power,
            g_stDevicelist.UartList[g_stDevicelist.Relay].i32fd);
    }
    Relay_powerSendDataCmd(g_stDeviceAddr.u8Relay_2_port_power, MODBUS_READ_CODE, DMA_5213_VOLTAGE, 9);//从电压值寄存器开始,读取9个寄存器
}

/**
 * @brief 读取数字输入/数字输出状态命令函数
 * 
 * 该函数用于启动读取数字输入/数字输出状态的操作,通过设置状态标志位
 * 并发送Modbus读取命令来获取开关输入状态寄存器的数据
 * 
 * @param 无参数
 * @return 无返回值
 */
void Read_DI_DO_StatusCmd()
{
    // 设置读取状态标志位,表示开始读取操作
    g_stDMA_5213_Para_Group.stDataFlag.u8ReadStatusFlag =1;	 
    // 发送Modbus读取命令,读取从输入状态寄存器开始的6个寄存器数据
    DMA_5213_SendDataCmd(g_stDeviceAddr.u8DMA_5213, MODBUS_READ_CODE, SWITCH_DI_STATUS, 6);//从输入状态寄存器开始,读取6个寄存器
}

/**
 * 控制DMA5213继电器
 * 
 * @param relayseri 继电器序列号(1-4),用于指定要控制的继电器 继电器1、继电器2、继电器3、继电器4,实际上只有1和2
 * @param relaystatus 继电器状态,0表示关闭,1表示开启
 * 
 * 此函数根据继电器序列号和状态来控制继电器的开关
 * 它首先验证继电器状态参数是否有效,然后根据继电器序列号设置相应的状态
 * 最后,它发送命令以更新设备的继电器状态
 */
void DMA5213_RelayCtrl(int relayseri, int relaystatus)
{
    uint16_t u16DOStatus = 0;  // 用于存储所有继电器的状态
    
    // 参数校验
    if (relaystatus < 0 || relaystatus > 1) {
        LOG(LOG_ERROR, "DMA5213_RelayCtrl: input relaystatus error");
        return;
    }
    
    // 先获取当前所有继电器的状态
    memcpy(&u16DOStatus, &g_stDOSTATUS, sizeof(u16DOStatus));
    
    // 根据继电器序列号和状态更新对应位
    switch (relayseri)
    {
        case 1:
            if (relaystatus == RELAY_ON) 
            {
                u16DOStatus |= (1 << 0);  // 设置第0位为1
            } 
            else 
            {
                u16DOStatus &= ~(1 << 0); // 设置第0位为0
            }
            break;
        case 2:
            if (relaystatus == RELAY_ON) 
            {
                u16DOStatus |= (1 << 1);  // 设置第1位为1
            } 
            else 
            {
                u16DOStatus &= ~(1 << 1); // 设置第1位为0
            }
            break;
        case 3:
            if (relaystatus == RELAY_ON) 
            {
                u16DOStatus |= (1 << 2);  // 设置第2位为1
            } 
            else 
            {
                u16DOStatus &= ~(1 << 2); // 设置第2位为0
            }
            break;
        case 4:
            if (relaystatus == RELAY_ON) 
            {
                u16DOStatus |= (1 << 3);  // 设置第3位为1
            } 
            else 
            {
                u16DOStatus &= ~(1 << 3); // 设置第3位为0
            }
            break;
        default:
            // 非法 relayseri 处理
            LOG(LOG_ERROR, "DMA5213_RelayCtrl: invalid relay serial number");
            return;
    }
    
    
    // 发送数据命令以更新继电器状态
    // 使用u16DOStatus发送,它包含了所有继电器的状态
    DMA_5213_SendDataCmd(g_stDeviceAddr.u8DMA_5213, MODBUS_WRITE_CODE, SWITCH_DO_STATUS, u16DOStatus);
}

/**
 * @brief 控制DMA5213设备电源开启
 * 
 * 该函数通过控制继电器来开启DMA5213设备的电源
 * 
 * @param relay_com 继电器控制命令参数,用于指定要控制的继电器通道  com5/com6
 * 
 * @return 无返回值
 */
void DMA_5213_POWER_ON(int relay_com)
{ 
    g_bRelayCtrlSuccess = false;
    LOG(LOG_DEBUG, "DMA_5213_POWER_ON,COM IS %s",relay_com == RS485_COM ? "RS485_COM" : "RS232_COM");
    DMA5213_RelayCtrl(relay_com,RELAY_ON);
}



/**
 * @brief 关闭DMA_5213设备电源
 * 
 * 该函数通过控制继电器来关闭DMA_5213设备的电源供应
 * 
 * @param relay_com 继电器控制通道编号,用于指定要操作的继电器  com5/com6
 * 
 * @return 无返回值
 */
void DMA_5213_POWER_OFF(int relay_com)
{
    g_bRelayCtrlSuccess = false;
    LOG(LOG_DEBUG, "DMA_5213_POWER_OFF,COM IS %s",relay_com == RS485_COM ? "RS485_COM" : "RS232_COM");
    DMA5213_RelayCtrl(relay_com, RELAY_OFF);
}

/**
 * @brief 处理DI（数字输入）状态的函数
 * 
 * 本函数根据输入的DI状态值,解析并更新DI状态标志结构体中的相应字段
 * 不同设备类型（如FISH_DEVICE或CAR_DEVICE）会解析和更新不同的状态标志
 * 
 * @param u16DiStatus DI状态值,包含多个DI输入的状态信息
 * @param pDIStatusFlag 指向DI状态标志结构体的指针,用于存储解析后的状态标志
 */
void DMA_5213_RecDIStatusProc(uint16_t   u16DiStatus,DI_STATUS_FLAG * pDIStatusFlag)
{
    // 定义一个DMA_5213_DISTATUS结构体变量,用于解析DI状态值
    DMA_5213_DISTATUS stDISTATUS;

    // 将输入的DI状态值复制到DMA_5213_DISTATUS结构体中,以便于后续解析
    memcpy(&stDISTATUS, &u16DiStatus, sizeof(DMA_5213_DISTATUS));

    // 根据不同的设备类型,解析并更新DI状态标志结构体中的相应字段
    #ifdef FISH_DEVICE
    // 对于FISH_DEVICE设备类型,更新上水面和下水面状态标志
    pDIStatusFlag->u8UP_WaterSurface_flag = !stDISTATUS.u16DI2_STATUS;
    pDIStatusFlag->u8Down_WaterSurface_flag = !stDISTATUS.u16DI3_STATUS;
    //LOG(LOG_DEBUG,"Up Water Surface Flag: %d, Down Water Surface Flag: %d", pDIStatusFlag->u8UP_WaterSurface_flag, pDIStatusFlag->u8Down_WaterSurface_flag);
    #elif defined(CAR_DEVICE)
    // 对于CAR_DEVICE设备类型,更新触顶限位状态标志
    pDIStatusFlag->u8Top_limit_flag = !stDISTATUS.u16DI0_STATUS;
    #endif
}
void DMA_5123_Motor_Ctrl(DMA_5213_MOTOR_BUTTON  stCtrlButton)
{
    
    LOG(LOG_INFO, "DMA_5123_Motor_Ctrl:BW %d DOWN %d FW %d  UP%d", stCtrlButton.u16MOTOR_BW, stCtrlButton.u16MOTOR_DOWN, stCtrlButton.u16MOTOR_FW, stCtrlButton.u16MOTOR_UP);

    if(stCtrlButton.u16MOTOR_FW == 0 && stCtrlButton.u16MOTOR_BW == 0)  // 水平同时收到前进和后退
    {       
        if(!stMotorCtrl.bHoriMotorRunningFlag)
        {
            return ;
        }
        LOG(LOG_DEBUG,"Horizontal motor button press at the same time,Motor stop");
        stMotorCtrl.bHoriMutexFlag = true;      // 水平互斥
        /* 用异步停止接口：它自己 malloc 参数，避免把栈地址交给异步任务（free 栈地址会崩） */
        Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
        //Detla_motor_Stop(MOTOR_CAR, SPEED_1);   // 水平电机停止
        stMotorCtrl.bHoriMotorRunningFlag = false;
      
        
    }
    else
    {
        stMotorCtrl.bHoriMutexFlag = false;     // 水平不互斥
    }
    if(stCtrlButton.u16MOTOR_UP == 0 && stCtrlButton.u16MOTOR_DOWN == 0)    // 垂直同时收到前进和后退
    {
        
        if(!stMotorCtrl.bVertMotorRunningFlag)
        {
            return ;
        }
        LOG(LOG_DEBUG,"Vertical motor utton press at the same time,Motor stop");
        stMotorCtrl.bVertMutexFlag = true;      // 垂直互斥
        /* 同上：改用异步停止接口，参数由它 malloc */
        Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
        //Detla_motor_Stop(MOTOR_FISH, SPEED_1);  // 垂直电机停止
        stMotorCtrl.bVertMotorRunningFlag = false;     
      
    }
    else
    {
        stMotorCtrl.bVertMutexFlag = false;     // 垂直不互斥
    }
    if(!stMotorCtrl.bHoriMutexFlag)
    {
        if(stCtrlButton.u16MOTOR_FW == 0 && stMotorCtrl.bHoriMotorRunningFlag)
        {
            
            LOG(LOG_DEBUG,"Horizontal motor forward");
            stMotorCtrl.bHoriMotorRunningFlag = true;
            Relay_MotorUnbreak(RELAY_COM0_ADDR);
            Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, DETLA_FORWARD);
            
            
        }
        else if(stCtrlButton.u16MOTOR_BW == 0 && stMotorCtrl.bHoriMotorRunningFlag)
        {
            
            LOG(LOG_DEBUG,"Horizontal motor Backward");
            stMotorCtrl.bHoriMotorRunningFlag = true;
            Relay_MotorUnbreak(RELAY_COM0_ADDR);
            Detla_motor_Move(MOTOR_CAR, SPEED_1, DEFAULT_SPEED_1, DETLA_BACKWARD);
            
            
        }
        else if(stCtrlButton.u16MOTOR_FW == 1 && stCtrlButton.u16MOTOR_BW == 1 && stMotorCtrl.bHoriMotorRunningFlag == true)
        {
            
            LOG(LOG_DEBUG,"Horizontal motor Stop");
            stMotorCtrl.bHoriMotorRunningFlag = false;
            /* 异步停止接口内部自己 malloc 参数，不能把栈地址交给异步任务 */
            Detla_motor_Stop_Async(MOTOR_CAR, SPEED_1);
            //Detla_motor_Stop(MOTOR_CAR, SPEED_1);   // 水平电机停止
            Relay_MotorBreak(RELAY_COM0_ADDR);      // 电机刹车    
            
        }
        
        
    }

    if(!stMotorCtrl.bVertMutexFlag)
    {
        if(stCtrlButton.u16MOTOR_UP == 0 && !stMotorCtrl.bVertMotorRunningFlag)
        {
            LOG(LOG_DEBUG,"Vertical motor UP");
            stMotorCtrl.bVertMotorRunningFlag = true;
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
            Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_UP);
        }
        else if(stCtrlButton.u16MOTOR_DOWN == 0 && !stMotorCtrl.bVertMotorRunningFlag)
        {
            LOG(LOG_DEBUG,"Vertical motor DOWN");
            stMotorCtrl.bVertMotorRunningFlag = true;
            Relay_MotorUnbreak(RELAY_COM1_ADDR);
            Detla_motor_Move(MOTOR_FISH, SPEED_1, DEFAULT_SPEED_1, DETLA_DOWN);

        }
        else if(stCtrlButton.u16MOTOR_UP == 1 && stCtrlButton.u16MOTOR_DOWN == 1 && stMotorCtrl.bVertMotorRunningFlag == true)
        {
            LOG(LOG_DEBUG,"Vertical motor Stop");
            stMotorCtrl.bVertMotorRunningFlag = false;
            /* 同上：改用异步停止接口 */
            Detla_motor_Stop_Async(MOTOR_FISH, SPEED_1);
            //Detla_motor_Stop(MOTOR_FISH, SPEED_1);   // 垂直电机停止
            Relay_MotorBreak(RELAY_COM1_ADDR);       // 电机刹车
        }
    }
    
        
    

}


int DMA_5213_recData_Proc(KFIFO_ID pData)
{
    uint32_t u32fifolen = kfifo_len(pData);
    

    if (u32fifolen >= 200) 
    {
        LOG(LOG_ERROR, "fifo len %d is out of range (max is %d)", u32fifolen, 200 - 1);
        kfifo_clear(pData);
        return ERROR; // ERROR
    }

    if (u32fifolen < 5) 
    {
        return ERROR; // ERROR
    }

    uint8_t tempbuff[MAX_DATA_LEN] = {0};
    // if (kfifo_preview(pData, tempbuff, u32fifolen) == 0) 
    //     {
    //         LOG(LOG_ERROR, "Failed to preview data from FIFO");
    //         return ERROR;
    //     }

    //     LOG(LOG_DEBUG, "DMA_5123 rec data is:");
    //     LOG_ARRAY(LOG_DEBUG, tempbuff, (u32fifolen > 128 ? 128 : u32fifolen), "%02x"); // 限制日志输出长度
    

    uint8_t  devicetype = uartFindDeviceType(pData,g_stDeviceAddr.u8DMA_5213,MODBUS_WRITE_CODE,g_stDeviceAddr.u8DMA_5213,MODBUS_READ_CODE);
    if (devicetype == 0) 
	{
        return ERROR; // ERROR
    }
    u32fifolen = kfifo_len(pData);      
    switch (devicetype)
    {
        case 1:   //01  06  00  09  00  02  d8  09    
        {
            kfifo_get(pData, tempbuff, 8);
            {
                MODBUS_FRAME stframe;
                memcpy(&stframe, tempbuff, sizeof(MODBUS_FRAME));
                if(stframe.u16StartAddr == SWITCH_DO_STATUS);
                {
                    g_bRelayCtrlSuccess = true;
                    LOG(LOG_DEBUG,"RELAY_CTRL  SUCCESS");
                }
            }
        }
        break;
        case 2:
        {
            if (kfifo_preview(pData, tempbuff, 5) == 0) 
            {
                LOG(LOG_ERROR, "Failed to preview data from FIFO");
                return ERROR;
            }
            uint8_t recframelen = tempbuff[2] + 5;
            if (recframelen > u32fifolen) 
            {
                //LOG(LOG_ERROR, "Frame length %d exceeds available data %d", recframelen, u32fifolen);
                return ERROR; // ERROR
            }
            
            
            if (kfifo_get(pData, tempbuff, recframelen) != recframelen) 
            {
                LOG(LOG_ERROR, "Failed to get data from FIFO");
                return ERROR;
            }
            //LOG(LOG_DEBUG, "DMA_5123 rec data len  is %d:",recframelen);
            //LOG_ARRAY(LOG_DEBUG, tempbuff, recframelen, "%02x"); // 限制日志输出长度
            uint16_t u16GeneCRC = 0;
            uint16_t u16RecCRC = 0;
            memcpy(&u16RecCRC, tempbuff + recframelen - 2, sizeof(uint16_t));
            u16GeneCRC = CRC16_Modbus(tempbuff, recframelen - 2);
            u16GeneCRC = swap_u16(u16GeneCRC);
            //LOG(LOG_DEBUG, "CRC check: u16GeneCRC %04x,u16RecCRC %04x", u16GeneCRC, u16RecCRC);
            if (u16GeneCRC != u16RecCRC) 
            {
                LOG(LOG_ERROR, "CRC check failed, expected %04x, got %04x", u16GeneCRC, u16RecCRC);
                return ERROR; // ERROR
            }
            
            #ifdef DRIVE_DEVICE
            /* 短帧：DI 状态 → 本机电机按钮；长帧(读电压+计数)：转子 DI0 实时计数 */
            if (tempbuff[2] >= 0x12) {
                uint16_t u16Voltage = 0;
                uint16_t u16DIStatus = 0;
                uint32_t u32ReadValue = 0;
                DI_STATUS_FLAG stDISTATUSfLAG;
                memset(&stDISTATUSfLAG, 0, sizeof(stDISTATUSfLAG));
                memcpy(&u16Voltage, tempbuff + 3, sizeof(uint16_t));
                u16Voltage = swap_u16(u16Voltage);
                memcpy(&g_u16voltage, &u16Voltage, sizeof(uint16_t));
                memcpy(&u16DIStatus, tempbuff + 9, sizeof(uint16_t));
                u16DIStatus = swap_u16(u16DIStatus);
                DMA_5213_RecDIStatusProc(u16DIStatus, &stDISTATUSfLAG);
                memcpy(&u32ReadValue, tempbuff + 11, sizeof(uint32_t));
                u32ReadValue = swap_u32(u32ReadValue);
                g_stDMA_5213_Para_Group.stDIValue.u32DI0Value = u32ReadValue;
                /* 本地更新传统转子接收缓存，测流/UI 可实时读到 */
                {
                    Traditional_Rotator_data stRot;
                    memset(&stRot, 0, sizeof(stRot));
                    stRot.u32Rotator_value = u32ReadValue;
                    stRot.u8Surface_status = stDISTATUSfLAG.u8UP_WaterSurface_flag;
                    stRot.u8Bottom_status = stDISTATUSfLAG.u8Down_WaterSurface_flag
                        ? stDISTATUSfLAG.u8Down_WaterSurface_flag
                        : stDISTATUSfLAG.u8Bottom_limit_flag;
                    Handle_Traditional_Rotator_data_Receive(stRot, &g_stRotatorManager_Receive);
                }
            } else {
                uint16_t u16DIStatus = 0;
                memcpy(&u16DIStatus, tempbuff + 3, sizeof(uint16_t));
                u16DIStatus = swap_u16(u16DIStatus);
                DMA_5213_MOTOR_BUTTON stButton;
                memset(&stButton, 0, sizeof(DMA_5213_MOTOR_BUTTON));
                memcpy(&stButton, &u16DIStatus, sizeof(DMA_5213_MOTOR_BUTTON));
                DMA_5123_Motor_Ctrl(stButton);
            }

            #elif defined(FISH_DEVICE)
            uint16_t u16Voltage = 0;
            uint16_t u16DIStatus = 0;
            uint16_t u16DOStatus = 0;
            uint32_t u32ReadValue = 0;
            DI_STATUS_FLAG stDISTATUSfLAG;
            //01 03 12 30 7E 0C 80 0C 80 00 1F 00 00 00 00 00 00 00 00 00 01 6F 89 
            //          电压                                            输出状态
            memcpy(&u16Voltage, tempbuff + 3, sizeof(uint16_t));//电压
            //LOG(LOG_DEBUG,"DMA_5123 Voltage: %04x",u16Voltage);
            u16Voltage = swap_u16(u16Voltage);
            memcpy(&g_u16voltage,&u16Voltage,sizeof(uint16_t));
            //LOG(LOG_DEBUG,"DMA_5123 Voltage: %04x",g_u16voltage);
            memcpy(&u16DIStatus, tempbuff + 9, sizeof(uint16_t));//DI
            u16DIStatus = swap_u16(u16DIStatus);
            memcpy(&u16DOStatus, tempbuff + 19, sizeof(uint16_t));
            u16DOStatus = swap_u16(u16DOStatus);
            //LOG(LOG_DEBUG, "DMA_5213_RecDIStatusProc u16DIStatus = %04x,u16DOStatus = %04x", u16DIStatus,u16DOStatus);
            memcpy(&g_stDOSTATUS,&u16DOStatus,sizeof(DMA_5213_DOSTATUS));
            LOG(LOG_DEBUG,"232 Power  is %d,485 Power  is %d",g_stDOSTATUS.u16DO0_STATUS,g_stDOSTATUS.u16DO1_STATUS);
            DMA_5213_RecDIStatusProc(*(uint16_t *)&u16DIStatus, &stDISTATUSfLAG);  
            ReportFishWaterStatus_Inner stReportFishWaterStatus_Inner;
            stReportFishWaterStatus_Inner.u8Up_surface_status = stDISTATUSfLAG.u8UP_WaterSurface_flag;
            stReportFishWaterStatus_Inner.u8Down_surface_status = stDISTATUSfLAG.u8Down_WaterSurface_flag;
            memcpy(&g_stFishWaterStatus,&stReportFishWaterStatus_Inner,sizeof(ReportFishWaterStatus_Inner));
            LOG(LOG_DEBUG,"UP WATER STATUS %d,DOWN WATER STATUS %d",stReportFishWaterStatus_Inner.u8Up_surface_status,stReportFishWaterStatus_Inner.u8Down_surface_status);
            reportFishSurfacesStatus(stReportFishWaterStatus_Inner);
            memcpy(&u32ReadValue, tempbuff + 11, sizeof(uint32_t));//端口计数
            u32ReadValue = swap_u32(u32ReadValue);
            if(stReportFishWaterStatus_Inner.u8Down_surface_status ==1 || stReportFishWaterStatus_Inner.u8Up_surface_status ==1)
            {
                LOG(LOG_INFO,"voltage is %d,DI value is %d,Up_surface_status %d,Down_surface_status %d",g_u16voltage,u32ReadValue,stReportFishWaterStatus_Inner.u8Up_surface_status,stReportFishWaterStatus_Inner.u8Down_surface_status);
            }
            
            //转子状态机工作的情况下,数据入队
            if(g_stSimpleSensorContext.bRotatorWorking)
            {
                RotatorResult stRotatorResult;
                stRotatorResult.u32SignalNum = u32ReadValue;
                stRotatorResult.u64GetDataTime = get_current_time_ms();
                HEX_DATETIME stTime;
                get_hex_time(&stTime);
                AddRotatorMeasurement(&stRotatorResult,&stTime);

            }


            #elif defined(CAR_DEVICE)
            uint16_t u16DIStatus = 0;
            uint16_t u16DOStatus = 0;
            DI_STATUS_FLAG stDISTATUSfLAG;
            memset(&stDISTATUSfLAG, 0, sizeof(stDISTATUSfLAG));
            memcpy(&u16DIStatus, tempbuff + 3, sizeof(uint16_t)); 
            u16DIStatus = swap_u16(u16DIStatus);
            memcpy(&u16DOStatus, tempbuff + 13, sizeof(uint16_t));
            u16DOStatus = swap_u16(u16DOStatus);
            //LOG(LOG_DEBUG, "DMA_5213_RecDIStatusProc u16DIStatus = %04x,u16DOStatus = %04x", u16DIStatus,u16DOStatus);
            memcpy(&g_stDOSTATUS,&u16DOStatus,sizeof(DMA_5213_DOSTATUS));
            //LOG(LOG_DEBUG,"232 Power  is %d,485 Power  is %d",g_stDOSTATUS.u16DO0_STATUS,g_stDOSTATUS.u16DO1_STATUS);
            DMA_5213_RecDIStatusProc(*(uint16_t *)&u16DIStatus, &stDISTATUSfLAG);
            ReportFishLimitStatus_Inner stReportFishLimitStatus_Inner;
            stReportFishLimitStatus_Inner.u8Bottom_limit_status = stDISTATUSfLAG.u8Bottom_limit_flag;
            stReportFishLimitStatus_Inner.u8Top_limit_status = stDISTATUSfLAG.u8Top_limit_flag;
 
            //LOG(LOG_DEBUG, "Top_limit_status  is %d",stReportFishLimitStatus_Inner.u8Top_limit_status);
            if(stReportFishLimitStatus_Inner.u8Top_limit_status)
            {
                stMotorCtrl.TopDiTouchCount ++;
                LOG(LOG_INFO,"Top_limit touch count is %d",stMotorCtrl.TopDiTouchCount);
                if(stMotorCtrl.TopDiTouchCount == 100 )
                {
                    //g_stEncoderPara.fFishZeroPointSpace = g_stEncoderPara.fFishTotalSpace;
                    ResetEncoder(g_stDeviceAddr.u8Encoder_fish_incar);
                    stReportFishLimitStatus_Inner.u8Top_limit_status = false;
                    stMotorCtrl.TopDiTouchCount = 0;
                }
                
            }
            reportFishLimitPos(stReportFishLimitStatus_Inner);

            #endif
            
            
        
                
            
                
        }
            


        break;
    
    default:
        break;
    }

    
	

    return SUCCESS; // SUCCESS
}

/**
 * @brief 检查指定继电器是否处于通电状态
 * 
 * 该函数根据传入的继电器序列号检查对应的继电器是否处于通电状态
 * 
 * @param u8RelaySeri 继电器序列号,用于指定要检查的继电器类型
 *                    - RS232_COM: RS232通信继电器
 *                    - RS485_COM: RS485通信继电器
 * 
 * @return bool 返回继电器的通电状态
 *              - true: 继电器处于通电状态
 *              - false: 继电器处于断电状态
 */
bool DMA_5213_Relay_isPowered(uint8_t u8RelaySeri)
{ 
    // 根据继电器序列号判断并返回对应的继电器状态
    switch(u8RelaySeri)
    {
        case RS232_COM:
            return g_stDOSTATUS.u16DO0_STATUS == 1;
        case RS485_COM:
            return g_stDOSTATUS.u16DO1_STATUS == 1;
        default:
            // 对于无效的继电器序列号,返回false表示未供电
            return false;
    }
}