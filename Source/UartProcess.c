#include "UartProcess.h"
#include "sensor_proc.h"
#include "Relay.h"
#include "SL651_2014.h"
#include "WebSeriver.h"
#include "zigbee_Data_proc.h"
#include "dma_5213.h"
#include "Delta_Motor.h"
#include "Encoder.h"
#include "WaterLevel.h"
#include "lingkuai_adcp.h"
#include "Radar_Speed.h"
#include "sediment.h"
#include "deepth_temp.h"
#include "CRC.h"
#include "Doppler.h"
#include "dacai.h"
#include "Coulomb.h"
#include "RDI_ADCP.h"
#include "UM982.h"
#include "tcp_interface.h"
#include "traditional_rotator.h"
#include "sichuan_center_modbus.h"
/*
*函数名称:UartWrite
*函数功能:写入数据到串口
*输   入:int port_fd  串口句柄const unsigned char* data  需要发送的数据 int length 发送的数据长度
*输   出:char *pTimestr  时间字符串
*返   回:写入的字节长度
*/
int UartWrite(int port_fd, const unsigned char* data, int length) 
{
	int written = write(port_fd, data, length); 
	if (written == -1) {
		perror("write");
		return -1;
	}
	return written;
}

/*
*函数名称:UartRead
*函数功能:从串口读取数据
*输   入:int port_fd  串口句柄  int length 需要读取的数据长度
*输   出:unsigned char* data  读取到的数据
*返   回:读取到的数据长度
*/
int UartRead(int port_fd, unsigned char* buffer, int length)
 {
    int uint8_ts_read = 0;
    //LOG(LOG_INFO, "UartRead port_fd is %d",port_fd);
	uint8_ts_read = read(port_fd, buffer, length); 
	if (uint8_ts_read <= 0) 
    {
		//LOG(LOG_ERROR, "UartRead error");
		return ERROR;
	}
    //LOG_ARRAY(LOG_DEBUG, buffer, uint8_ts_read, "%02x");
	return uint8_ts_read;
}





/*
*函数名称:StartDealTaskThread
*函数功能:创建串口工作线程
*输   入:struct Uart_Info* pUartInfo  串口信息
*输   出:无
*返   回:SUCCESS - 创建成功  ERROR - 创建失败
*/
int32_t StartDealTaskThread(struct Uart_Info* pUartInfo)
{

	pthread_t ThreadID;
	if(SUCCESS ==   pthread_create(&ThreadID,NULL,(void*)DealTaskWork,pUartInfo))//创建线程
	{
		pthread_detach(ThreadID);
	    LOG(LOG_DEBUG,"StartDealTaskThread thread id %lu start success!", (unsigned long)ThreadID);
		return SUCCESS;

	}
	else
	{
		LOG(LOG_ERROR," uart thread creat error!");
		return ERROR;
	}
	
}




/*
*函数名称:DealTaskWork
*函数功能:处理任务队列中的任务
*输    入: pParam  线程输入参数
*输   出:无
*返   回:无
*/
void DealTaskWork(void* pParam)
{

    if(pParam == NULL)
    {
        LOG(LOG_ERROR,"pParam NULL,StartDealTaskThread pthread error!");
        return ;
    }
    struct Uart_Info * pUartinfo  = (struct Uart_Info*)pParam;
    uint32_t fifolen = 0;
    WORD pUsed; 
    
    LOG(LOG_DEBUG,"pUartinfo  ringfifo SIZE is: %d,uart fd is %d",pUartinfo->ringfifo->size,pUartinfo->i32fd);
    
    while(1)
    {
        #ifdef FISH_DEVICE
        static uint32_t lastProcessTime = 0;
        uint32_t currentTime = getCurrentTimeMs();
        // 对于ADCP设备,定期处理（即使没有新数据）
        if (pUartinfo->staticUartType == ADCP_TYPE && (currentTime - lastProcessTime) > 10) { // 100ms间隔
            UartReceiveDataProc(pUartinfo->staticUartType, pUartinfo->ringfifo, NULL);
            lastProcessTime = currentTime;
        }
        #endif
        fifolen = kfifo_len(pUartinfo->ringfifo);

        if(0 < fifolen) //10ms
        {   
            //LOG(LOG_DEBUG,"uart fd %d receive data len is %d",pUartinfo->i32fd,fifolen);
            
            UartReceiveDataProc(pUartinfo->staticUartType,pUartinfo->ringfifo,&pUsed);
            
        }
        else
        {
            usleep(100);
        }
       
           
    }

}




/*
*函数名称:startUartReceiveThread
*函数功能:创建串口接收线程
*输   入:struct DEVICE_LIST * devicelist  设备列表
*输   出:无
*返   回:SUCCESS - 创建成功  ERROR - 创建失败
*/
int32_t startUartReceiveThread( DEVICE_LIST * devicelist)
{
    if(devicelist == NULL)
	{
		LOG(LOG_ERROR,"devicelist is NULL!");
		return ERROR;
	}
	pthread_t receiveid;
	if(SUCCESS == pthread_create(&receiveid,NULL,(void*)uartRecvFun,devicelist))
	{
		pthread_detach(receiveid);
		LOG(LOG_INFO,"startUartReceiveThread pthread id %d start success!",getpid());
		return 0;

	}
	else
	{
		LOG(LOG_ERROR," uart thread creat error!");
		return ERROR;
	}
	
}


/*
*函数名称:uartRecvFun
*函数功能:串口接收线程工作函数,用于接收所有串口的信息,放到每个串口对应的环形缓冲区中
*输   入:void * pParam  线程传入参数,devicelist,设备列表
*输   出:无
*返   回:无
*/
void uartRecvFun(void * pParam)
{
    int i = 0;
    int iReadbyte = 0;
    DEVICE_LIST * devicelist = (DEVICE_LIST *)pParam;

    // 空指针检查
    if (devicelist == NULL) {
        LOG(LOG_ERROR, "devicelist is NULL");
        return;
    }

    if (devicelist->UartList == NULL) {
        LOG(LOG_ERROR, "UartList is NULL");
        return;
    }

    LOG(LOG_DEBUG, "Uart receive thread id is: %lu", getpid());

    int deviceNum = g_stDevicelist.DeviceNum;

    while (1)
    {
        for (i = 0; i < deviceNum; i++)
        {
            if (devicelist->UartList[i].staticUartType == -1)
            {
                continue;
            }

            iReadbyte = UartRead(devicelist->UartList[i].i32fd,devicelist->UartList[i].receiveBuffer,MAX_FILE_LEN);

            if (iReadbyte > 0)
            {
               
                
                //LOG(LOG_DEBUG, "uart fd %d receive data len is %d",devicelist->UartList[i].i32fd, iReadbyte);
                //LOG_ARRAY(LOG_DEBUG, devicelist->UartList[i].receiveBuffer, iReadbyte,"%02x");
                
                int ret = kfifo_put(devicelist->UartList[i].ringfifo,devicelist->UartList[i].receiveBuffer,iReadbyte);
                if (ret != iReadbyte) 
                {
                    LOG(LOG_WARNING, "uart %d kfifo_put failed, only %d bytes written",i + 1, ret);
                }
            }           
        }

       // usleep(10000); // 可替换为宏定义 UART_RECV_INTERVAL_US
    }
}



/*
*函数名称：UartReceiveDataProc
*函数功能：串口接收数据处理,根据串口的类型分别处理
*输   入：enum UartType StaticType 串口类型  KFIFO_ID pData 需要处理的数据缓冲区  WORD* pUserd 已经使用的字节数
*输   出：无
*返   回：SUCCESS - 串口接收数据处理成功  ERROR - 串口接收数据处理有问题
*/
int UartReceiveDataProc(enum UartType StaticType, KFIFO_ID pData, WORD* pUserd)
{
    int ret = 0;


    switch (StaticType)
    {
        case COMMON_TYPE:
            /* code */
            break;

        case DTU_TYPE:
                #ifdef RTU_DEVICE
                // 检查TCP连接状态
                    pthread_mutex_lock(&g_stTcpConfig.tcp_mutex);
                    bool tcp_connected = (g_stTcpConfig.mode == TCP_MODE_CLIENT && TcpHasAnyConnection());
                    pthread_mutex_unlock(&g_stTcpConfig.tcp_mutex);
                    
                    if (tcp_connected) {
                        // TCP已连接,直接清空FIFO,丢弃所有DTU数据
                        kfifo_clear(pData);
                        LOG(LOG_DEBUG, "DTU_RecDataProc: TCP connected, discard DTU data");
                        return SUCCESS;
                    }
                #endif
            ret = DTU_RecDataProc(pData);
            break;

        case ZIGBEE_UP_TYPE:
            //LOG(LOG_DEBUG,"Zigbee_Up_RecDataProc_InnerCmuc");
            ret = Zigbee_Up_RecDataProc_InnerCmuc(pData);
            break;
        case ZIGBEE_DOWN_TYPE:
            ret = Zigbee_Down_RecDataProc_InnerCmuc(pData);

        break;

        case DC_MOTOR_TYPE:
            ret = MotorRecDataProc(pData);
            break;

        case ENCODER_TYPE:
            ret = EncoderRecDataProc(pData);
            break;

        case RELAY_TYPE:
            ret = RelayRecDataProc(pData);
            break;

        case DMA_5213_TYPE:
            ret = DMA_5213_recData_Proc(pData);
            break;

        case RELAY_DMA_TYPE:
            ret = Relay_dma_recData_Proc(pData);
            break;

        case SEDIMENT_TYPE:
            ret = Sediment_recData_Proc(pData);
            break;

        case DEEPTH_TEMP_TYPE:
            ret = Tempeture_recData_Proc(pData);
            break;
        case SEDI_DEPTH_TEMP_TYPE:
            ret = Sediment_depth_temp_Rec_Proc(pData);

        case ADCP_TYPE:
            if(g_stTyls_config.u8ADCP_type == LINGKUAI_ADCP)
                ret = lingkuai_adcp_recData_Proc(pData);
            else if(g_stTyls_config.u8ADCP_type == RDI_ADCP)
                ret = rdi_adcp_recData_Proc(pData);
            break;

        case DOPPLER_TYPE:
            ret = Doppler_DataProcess_Modbus(pData);
            break;

        case TOUCHSCREEN_TYPE:
            TouchScreenCommandProc(pData);
            
            break;

        case WATERLEVEL_TYPE:
            ret = WaterLevelRecProc(pData);
            break;
        case RADAR_TYPR:
            ret = NCS_data_RecProc(pData);
            break;                      /* 必须 break：否则雷达帧会被库仑计再解析一次并清空 FIFO */
        case COULOMB_TYPE:
            ret = CoulombRecDataProc(pData);
            break;
        case RTK_TYPE:
            ret = UM982DataProc(pData);
            break;
        case TRAITIONAL_ROTATOR_TYPE:
        ret = Traditional_Rotator_Proc(pData);
            break;

        case CENTER_DEVICE:
        ret = sichuan_center_modbus_Dataproc(pData);
            break;


        default:
            break;
    }

    return ret;
}

