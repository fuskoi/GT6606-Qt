#include "Encoder.h"
#include "CRC.h"
#include "WebSeriver.h"
#include "log.h"
#include <math.h>
#include "Relay.h"
#include "UartProcess.h"
#include "timer_manager.h"
#include "zigbee_Data_proc.h"
#include "dma_5213.h"
ENCODER_DATA_PARA g_stEncoderPara = {0};
uint8_t g_EncoderResetFlag = 0;//
uint8_t g_EncoderSeri = 0;
uint8_t g_receiveCount = 0;
static uint8_t s_lastRequestAddr = 0;
static uint32_t s_lastRequestTime = 0;
static ENCODER_READ_STATE s_encoderState = ENCODER_IDLE;
static uint32_t s_lastReadTime = 0;
static uint32_t s_retryCount = 0;
static uint32_t s_requestSendTime = 0; // 记录请求发送时间
#ifdef CAR_DEVICE
uint32_t g_lastEncoderRecvTime = 0;
#endif

/*
*函数名称:SendDataToEncoder
*函数功能:向编码器发送数据
*输   入:uint8_t encoderAddr,  编码器地址 uint8_t funcCode,       功能码uint16_t regAddr,     寄存器地址      int16_t regNum   寄存器数量
*输   出:无
*返   回:成功      失败
*/
int SendDataToEncoder(uint8_t encoderAddr, uint8_t funcCode,uint16_t regAddr,int16_t regNum)
{
    int Writebyte = 0;
    uint8_t buff[20] = {0};
    EncoderSendFrame stSendFrame;
    stSendFrame.u8SubAddr = encoderAddr;
    stSendFrame.u8FunctionCode = funcCode;
    stSendFrame.u16RegAddr = regAddr;
    stSendFrame.u16RegNum = regNum;

    stSendFrame.u16RegAddr = swap_u16(stSendFrame.u16RegAddr);
    stSendFrame.u16RegNum = swap_u16(stSendFrame.u16RegNum);
    stSendFrame.u16CRC = CRC16_Modbus((uint8_t * )&stSendFrame,sizeof(EncoderSendFrame) - 2);
    stSendFrame.u16CRC = swap_u16(stSendFrame.u16CRC);
    Writebyte = UartWrite(g_stDevicelist.UartList[g_stDevicelist.Encoder].i32fd,(unsigned char *)&stSendFrame,sizeof(EncoderSendFrame));
    memcpy(buff,&stSendFrame,sizeof(EncoderSendFrame));
    //LOG(LOG_DEBUG,"Encoder Send Data is");
   // LOG_ARRAY(LOG_DEBUG,buff,sizeof(EncoderSendFrame),"%02x");
    if(sizeof(EncoderSendFrame)!= Writebyte)
    {
        LOG(LOG_ERROR,"Encoder send %d uint8_ts,need send uint8_t is %d",Writebyte,sizeof(EncoderSendFrame));
        return ERROR;
    }
    return SUCCESS;
}


/*
*函数名称:ReadEncoderTotalData
*函数功能:读取编码器总值
*输   入:uint8_t encoderAddr,  编码器地址 
*输   出:无
*返   回:成功      失败
*/
int ReadEncoderTotalData(uint8_t encoderAddr)
{
    if(ERROR == SendDataToEncoder(encoderAddr,MODBUS_READ_CODE,TOTAL_SPACE_REGADDR,ENCODER_REG_NUM))
    {
        return ERROR;
    }     
    return SUCCESS;
}

void ReadEncoderDistencs(void * arg)
{
    ReadEncoderTotalData(g_stDeviceAddr.u8Encoder_fish_incar);

#ifdef CAR_DEVICE
    static uint32_t startupTime = 0;
    uint32_t now = getCurrentTimeMs();
    if (startupTime == 0) 
    {
        startupTime = now;
    }

    if (g_lastEncoderRecvTime == 0) 
    {
        if (now - startupTime > 1000) 
        {
            LOG(LOG_ERROR, "Encoder never received within 1 second after startup, restarting...");
            DMA_5213_POWER_OFF(RS485_COM);//关闭编码器电源
            usleep(20000);//等待20ms
            DMA_5213_POWER_ON(RS485_COM);//打开编码器电源
            
        }
    } 
    else 
    {
        if (now - g_lastEncoderRecvTime > 1000) 
        {
            LOG(LOG_ERROR, "Encoder not received for 1 second, restarting...");
            DMA_5213_POWER_OFF(RS485_COM);//关闭编码器电源
            usleep(20000);//等待20ms
            DMA_5213_POWER_ON(RS485_COM);//打开编码器电源

        }
    }
#endif
}


int ResetEncoder(uint8_t encoderAddr)
{
    LOG(LOG_DEBUG,"Reset Encoder");
    if(ERROR == SendDataToEncoder(encoderAddr,MODBUS_WRITE_CODE,RESET_ZERO_REGADDR,WRITE_SUBDATA_2))
    {
        return ERROR;
    }
    g_EncoderResetFlag = 1;      
    return SUCCESS;
}

/**
 * @brief 处理编码器接收数据的函数
 * 
 * 该函数从指定的KFIFO缓冲区中读取编码器返回的数据帧,进行CRC校验,
 * 并根据子地址更新对应的编码器参数（如圈数、总行程等）。
 * 
 * @param[in] pData KFIFO缓冲区ID,用于读取编码器返回的数据
 * 
 * @return 成功返回SUCCESS,失败返回ERROR
 */
int EncoderRecDataProc(KFIFO_ID pData)
{
    #ifdef DRIVE_DEVICE
    EncoderRecFrame_RTU stEncoderRec;       // 用于存储解析后的编码器数据帧
    uint16_t u16RecCRC = 0;                 // 接收到的数据帧中的CRC值
    uint8_t tempbuff[128] = {0};            // 临时缓冲区,用于从KFIFO中读取数据
    uint32_t u32fifolen = 0;                // KFIFO中当前数据长度

    u32fifolen = kfifo_len(pData);          // 获取KFIFO中当前数据长度

    // 数据长度不足最小帧长度（4字节）,直接返回错误
    if (u32fifolen < 4)
    {
        return ERROR;
    }


    // 判断数据是否达到完整帧长度
    if (u32fifolen >= sizeof(EncoderRecFrame_RTU))
    {
        // 如果编码器复位标志被置位,则清空缓冲区并退出
        if (g_EncoderResetFlag)
        {
            g_EncoderResetFlag = 0;
            kfifo_clear(pData);
        }
        else
        {
            // 识别设备类型,判断是否为目标编码器设备
            uint8_t u8DeviceType = uartFindDeviceType(pData, g_stDeviceAddr.u8Encoder_car, MODBUS_READ_CODE, g_stDeviceAddr.u8Encoder_fish, MODBUS_READ_CODE);
            if (u8DeviceType != g_stDeviceAddr.u8Encoder_car && u8DeviceType != g_stDeviceAddr.u8Encoder_fish)
            {
                return ERROR;
            }
            
            // 从KFIFO中读取完整的编码器数据帧
            int ret = kfifo_get(pData, tempbuff, sizeof(EncoderRecFrame_RTU));
            if (ret != sizeof(EncoderRecFrame_RTU))
            {
                LOG(LOG_ERROR, "kfifo_get failed, expected %d bytes, got %d", sizeof(EncoderRecFrame_RTU), ret);
                return ERROR;
            }

            //LOG(LOG_INFO, "Encoder Rec Data is :");
            //LOG_ARRAY(LOG_INFO, tempbuff, sizeof(EncoderRecFrame_RTU), "%02x");  // 打印接收到的原始数据

            // 将数据拷贝到结构体中
            memcpy(&stEncoderRec, tempbuff, sizeof(EncoderRecFrame_RTU));

            // 计算CRC校验值并与接收到的CRC比较
            u16RecCRC = CRC16_Modbus(tempbuff, sizeof(EncoderRecFrame_RTU) - 2);
            if (u16RecCRC != swap_u16(stEncoderRec.u16CRC))
            {
                LOG(LOG_ERROR, "Encoder recData CRC is not Equal, genaratr CRC is %04x, rec CRC is %04x", u16RecCRC, stEncoderRec.u16CRC);
                return ERROR;
            }


            uint32_t currentTime = getCurrentTimeMs();
        
            // 检查响应是否超时
            if ((currentTime - s_requestSendTime) > RESPONSE_TIMEOUT_MS) {
               // LOG(LOG_WARNING, "Received response from encoder %02X, but response timeout. Discarding.",stEncoderRec.u8SubAddr);
                // 不重置请求地址,保持当前状态
                return ERROR;
            }
            
            // 检查响应地址是否匹配
            if (stEncoderRec.u8SubAddr != s_lastRequestAddr) {
                //LOG(LOG_WARNING, "Received response from encoder %02X, but last request was for %02X. Discarding.",
                   // stEncoderRec.u8SubAddr, s_lastRequestAddr);
                return ERROR;
            }
            
            // 重置请求信息
            s_lastRequestAddr = 0;
            s_lastRequestTime = 0;
        

            // 根据响应更新状态机
            if (stEncoderRec.u8SubAddr == g_stDeviceAddr.u8Encoder_car) {
                s_encoderState = ENCODER_FISH_PENDING; // 水平编码器读取完成,准备读取垂直编码器
            } else if (stEncoderRec.u8SubAddr == g_stDeviceAddr.u8Encoder_fish) {
                s_encoderState = ENCODER_CAR_PENDING; // 垂直编码器读取完成,准备读取水平编码器
            }


            // 字节序转换并记录数据
            stEncoderRec.u32RegData = swap_u32(stEncoderRec.u32RegData);
            //LOG(LOG_INFO, "stEncoderRec.u32RegData is %d", stEncoderRec.u32RegData);

            uint8_t u8SubAddr = stEncoderRec.u8SubAddr;  // 获取子地址
        
            g_receiveCount ++;
            // 根据子地址更新对应编码器参数
            switch (u8SubAddr)
            {
                case Encoder_car_addr:
                {
                
                    // 计算小车编码器圈数和总行程
                    g_stEncoderPara.fCarCircumference = GenerateEncodercircumference(g_stSetCableway.stSetCablewayBody.u16HoriEncoderDm);
                    g_stEncoderPara.fCarTurnsNum = ((float)stEncoderRec.u32RegData - ENCODE_HALF_BASE) / 1024;
                    g_stEncoderPara.fCarTurnsNum = roundf(g_stEncoderPara.fCarTurnsNum * 100.0f) / 100.0f;
                    g_stEncoderPara.fCarTotalSpace = g_stEncoderPara.fCarTurnsNum * g_stEncoderPara.fCarCircumference;
                    // 在成功接收并处理数据后重置重试计数
                    s_retryCount = 0;
                    if(g_receiveCount % 50)
                    //LOG(LOG_DEBUG, "Car stEncoderRec.u32RegData is %d, circel is %.4f, position is %.2f cm", stEncoderRec.u32RegData, g_stEncoderPara.fCarTurnsNum, g_stEncoderPara.fCarTotalSpace);

                    
                    break;
                }
                case Encoder_fish_addr:
                {
                    

                    // 计算铅鱼编码器圈数和总行程
                    g_stEncoderPara.fFishCircumference = GenerateEncodercircumference(g_stSetCableway.stSetCablewayBody.u16VeriEncoderDm);
                    g_stEncoderPara.fFishTurnsNum = ((float)stEncoderRec.u32RegData - ENCODE_HALF_BASE) / 1024;
                    g_stEncoderPara.fFishTurnsNum = roundf(g_stEncoderPara.fFishTurnsNum * 100.0f) / 100.0f;
                    g_stEncoderPara.fFishTotalSpace = g_stEncoderPara.fFishTurnsNum * g_stEncoderPara.fFishCircumference;
                    // 在成功接收并处理数据后重置重试计数
                    s_retryCount = 0;
                    if(g_receiveCount % 50)
                    //LOG(LOG_INFO, "Fish stEncoderRec.u32RegData is %d, circel is %.4f, Position is %.2f cm", stEncoderRec.u32RegData, g_stEncoderPara.fFishTurnsNum, g_stEncoderPara.fFishTotalSpace);

                    
                    break;
                }
                default:
                    break;
            }
            
        }

        return SUCCESS;
    }
    else
    {
        return ERROR;
    }
    #elif defined(CAR_DEVICE)
        EncoderRecFrame_RTU stEncoderRec;       // 用于存储解析后的编码器数据帧
        uint16_t u16RecCRC = 0;                 // 接收到的数据帧中的CRC值
        uint8_t tempbuff[128] = {0};            // 临时缓冲区,用于从KFIFO中读取数据
        uint32_t u32fifolen = 0;                // KFIFO中当前数据长度

        u32fifolen = kfifo_len(pData);          // 获取KFIFO中当前数据长度

        //kfifo_preview(pData, tempbuff,u32fifolen);
        //LOG(LOG_DEBUG, "FISH INCAR ENCODER RECEIVE DATA") ;
        //LOG_ARRAY(LOG_DEBUG, tempbuff, u32fifolen,"%02x");

        // 数据长度不足最小帧长度（4字节）,直接返回错误
        if (u32fifolen < 4)
        {
            return ERROR;
        }
        
        // 判断数据是否达到完整帧长度
        if (u32fifolen >= sizeof(EncoderRecFrame_RTU))
        {
            // 如果编码器复位标志被置位,则清空缓冲区并退出
            if (g_EncoderResetFlag)
            {
                g_EncoderResetFlag = 0;
                kfifo_clear(pData);
            }
            else
            {
                // 识别设备类型,判断是否为目标编码器设备
                bool bheadFlag = uartFindFrameHead(pData, g_stDeviceAddr.u8Encoder_fish_incar, MODBUS_READ_CODE);
                if (!bheadFlag)
                {
                    return ERROR;
                }
                kfifo_get(pData, tempbuff, sizeof(EncoderRecFrame_RTU));
                 // 将数据拷贝到结构体中
                memcpy(&stEncoderRec, tempbuff, sizeof(EncoderRecFrame_RTU));

                // 计算CRC校验值并与接收到的CRC比较
                u16RecCRC = CRC16_Modbus(tempbuff, sizeof(EncoderRecFrame_RTU) - 2);
                if (u16RecCRC != swap_u16(stEncoderRec.u16CRC))
                {
                    LOG(LOG_ERROR, "Encoder recData CRC is not Equal, genaratr CRC is %04x, rec CRC is %04x", u16RecCRC, stEncoderRec.u16CRC);
                    return ERROR;
                }

                //stEncoderRec = *(EncoderRecFrame_RTU *)tempbuff;
                stEncoderRec.u32RegData = swap_u32(stEncoderRec.u32RegData);
                //g_stEncoderPara.fFishCircumference = GenerateEncodercircumference(g_stSetCableway.stSetCablewayBody.u16VeriEncoderDm);
                g_stEncoderPara.fFishTurnsNum = ((float)stEncoderRec.u32RegData - ENCODE_HALF_BASE) / 1024.0f;
                g_stEncoderPara.fFishTotalSpace = g_stEncoderPara.fFishTurnsNum * g_stEncoderPara.fFishCircumference;
                //LOG(LOG_DEBUG, "Fish stEncoderRec.u32RegData is %d, circel is %.4f, Position is %.2f cm", stEncoderRec.u32RegData, g_stEncoderPara.fFishTurnsNum, g_stEncoderPara.fFishTotalSpace);
                
                g_lastEncoderRecvTime = getCurrentTimeMs();
            
            }
        }
        return SUCCESS;

    #else
    return SUCCESS;
    #endif

    
}


/*
*函数名称:FreeDataProc
*函数功能:编码器自由协议数据处理
*输   入:KFIFO_ID pData   数据缓区  ,  WORD *pUsed  已经使用的数据总长
*输   出:无
*返   回:成功      失败
*/
uint32_t FreeDataProc(KFIFO_ID pData ,  WORD *pUsed)
{
    bool bHeadflag;
    uint8_t u8SumCheck = 0;
    uint8_t u8NorCheck = 0;
    //uint16_t u16CrcCode = 0;
    EncoderRecFrame_FREE stEncodeFree;;
    uint8_t tempbuff[1024] ={0};
    uint32_t u32fifolen = 0;
    bHeadflag = uartFindFrameHead(pData,ENCODE_HEAD1,ENCODE_HEAD2);//检测帧头是否正确
    if(!bHeadflag)
    {
        return ERROR;
    }
    kfifo_preview(pData, tempbuff, 3);//查找帧长度,编码器固定返回0x05,
    u32fifolen = kfifo_len(pData);
    if((tempbuff[2] + 5) >= u32fifolen)//自由协议帧长度10个字节,编码器固定返回0x05,如果缓冲区中帧长小于10,返回错误,读取下一帧
    {
        return ERROR;
    }
    kfifo_get(pData,tempbuff,(tempbuff[2] + 5));//读取10个字节
    memcpy(&stEncodeFree,tempbuff,sizeof(EncoderRecFrame_FREE));
    u8SumCheck = stEncodeFree.u8DataLen + stEncodeFree.u8TurnsNum_H + stEncodeFree.u8TurnsNum_L + stEncodeFree.u8SigleData_H + stEncodeFree.u8SigleData_L;//计算和校验
    u8NorCheck = stEncodeFree.u8DataLen ^ stEncodeFree.u8TurnsNum_H ^ stEncodeFree.u8TurnsNum_L ^ stEncodeFree.u8SigleData_H ^ stEncodeFree.u8SigleData_L;//计算异或校验
    if((u8SumCheck != stEncodeFree.u8SumCheck)  || (u8NorCheck != stEncodeFree.u8NorCheck))
    {
        return ERROR;
    }
	//编码器总值 = 圈数值 + 单圈值
    g_stEncoderPara.fCarTotalSpace = (((stEncodeFree.u8TurnsNum_H << 8) + stEncodeFree.u8TurnsNum_L)  +  ((stEncodeFree.u8SigleData_H << 8 ) + stEncodeFree.u8SigleData_L)) ;

    return  SUCCESS ;          


}








/**
 * @brief 管理编码器读取过程的状态机
 * 
 * 该函数根据当前状态和时间间隔决定是否发送读取请求,
 * 确保两个编码器轮流读取且间隔在30-50ms之间。
 */
// 修改后的ManageEncoderReading函数
// 修改后的ManageEncoderReading函数
void ManageEncoderReading(void)
{
    uint32_t currentTime = getCurrentTimeMs();
    uint32_t timeSinceLastRead = currentTime - s_lastReadTime;
    uint32_t timeSinceRequest = currentTime - s_requestSendTime;
    
    // 检查是否达到读取间隔
    if (timeSinceLastRead < ENCODER_READ_INTERVAL_MS) {
        return; // 未达到读取间隔,等待
    }

    switch (s_encoderState) {
        case ENCODER_IDLE:
            // 初始状态,开始读取水平编码器
            if (SendEncoderReadRequest(g_stDeviceAddr.u8Encoder_car) == SUCCESS) {
                s_encoderState = ENCODER_CAR_READING;
                s_lastReadTime = currentTime;
                s_retryCount = 0;
            }
            break;
            
        case ENCODER_CAR_PENDING:
            // 等待读取水平编码器
            if (SendEncoderReadRequest(g_stDeviceAddr.u8Encoder_car) == SUCCESS) {
                s_encoderState = ENCODER_CAR_READING;
                s_lastReadTime = currentTime;
                //s_retryCount = 0;
            }
            break;
            
        case ENCODER_CAR_READING:
            // 水平编码器读取中,检查是否超时
            if (timeSinceRequest > RESPONSE_TIMEOUT_MS) {
                //LOG(LOG_WARNING, "Car encoder response timeout, retry count: %d", s_retryCount);
                s_retryCount++;
                
                if (s_retryCount >= MAX_RETRY_COUNT) {
                    // 重试次数超过限制,切换到垂直编码器
                    //LOG(LOG_WARNING, "Car encoder failed after %d retries, switching to fish encoder", MAX_RETRY_COUNT);
                    s_encoderState = ENCODER_FISH_PENDING;
                    s_retryCount = 0;
                } 
                else {
                    // 重试读取水平编码器
                    s_encoderState = ENCODER_CAR_PENDING;
                }
                s_lastReadTime = currentTime;
            }
            break;
            
        case ENCODER_FISH_PENDING:
            // 等待读取垂直编码器
            if (SendEncoderReadRequest(g_stDeviceAddr.u8Encoder_fish) == SUCCESS) {
                s_encoderState = ENCODER_FISH_READING;
                s_lastReadTime = currentTime;
                //s_retryCount = 0;
            }
            break;
            
        case ENCODER_FISH_READING:
            // 垂直编码器读取中,检查是否超时
            if (timeSinceRequest > RESPONSE_TIMEOUT_MS) {
                //LOG(LOG_WARNING, "Fish encoder response timeout, retry count: %d", s_retryCount);
                s_retryCount++;
                
                if (s_retryCount >= MAX_RETRY_COUNT) {
                    // 重试次数超过限制,切换到水平编码器
                    //LOG(LOG_WARNING, "Fish encoder failed after %d retries, switching to car encoder", MAX_RETRY_COUNT);
                    s_encoderState = ENCODER_CAR_PENDING;
                    s_retryCount = 0;
                } 
                else {
                    // 重试读取垂直编码器
                    s_encoderState = ENCODER_FISH_PENDING;
                }
                s_lastReadTime = currentTime;
            }
            break;
    }
}

/**
 * @brief 发送编码器读取请求
 * 
 * @param encoderAddr 编码器地址
 * @return 成功返回SUCCESS,失败返回ERROR
 */
int SendEncoderReadRequest(uint8_t encoderAddr)
{
    // 清空编码器串口的环形缓冲区
    kfifo_clear(g_stDevicelist.UartList[g_stDevicelist.Encoder].ringfifo);
    
    // 发送读取请求
    int result = SendDataToEncoder(encoderAddr, MODBUS_READ_CODE, TOTAL_SPACE_REGADDR, ENCODER_REG_NUM);
    
    // 只有发送成功时才更新请求信息
    if (result == SUCCESS) {
        // 记录请求信息
        s_lastRequestAddr = encoderAddr;
        s_requestSendTime = getCurrentTimeMs();
    }
    
    return result;
}


void EncoderTimerCallback(void * arg)
{
    ManageEncoderReading();
}

void EncoderReadingInit(void)
{
    s_encoderState = ENCODER_IDLE;
    s_lastReadTime = getCurrentTimeMs();
    s_lastRequestAddr = 0;
    s_lastRequestTime = 0;
    s_retryCount = 0;
    add_timer_lane(10, 20 ,TIMER_REPEAT, 0, EncoderTimerCallback, NULL,-1, TIMER_LANE_MOTOR);      //每10ms读取编码器距离
        
}