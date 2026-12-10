#include "Common.h"
#include "CRC.h"
#include "log.h"
#include <ctype.h>
#include "Relay.h"
#include "timer_manager.h"
#include "UartProcess.h"
#include "Delta_Motor.h"
#include "sensor_proc.h"
#include "zigbee_Data_proc.h"
#include "task_queue.h"
#include <linux/serial.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/select.h>
#include <netinet/tcp.h>
#include "tcp_interface.h"
#include "send_queue.h"
#include <signal.h>
#include <execinfo.h>
#include <setjmp.h>
#include "UM982.h"
// 全局清理标志和跳转点



#define WATCHDOG_DEV "/dev/watchdog"
DEVICE_LIST g_stDevicelist;
UART_DATA_TOOL g_stUartDataTool[MAX_UART_NUM];

DEVICE_ADDR g_stDeviceAddr;
TYLS_FILE_CONFIG  g_stTyls_config;
MEASURETIME g_stMeasureTime;
uint8_t g_aStationID[12] = {0};
uint8_t g_CenterStationID = 0;
uint8_t g_RTUID[5] = {0};
pthread_mutex_t g_lock[MAX_UART_NUM];
bool g_bDtuSerialEnabled = false;

int g_WatchDogFd = 0;

const uint16_t g_aSpeedRpm[7] = {100,500,1000,1500,2000,2500,3000};


/*
*函数名称:GetAppDir
*函数功能:获取进程所在目录
*输   入:无  
*输   出:char* appDir  进程所在目录字符
*返   回:true - 获取当前目录   false - 未获取当前目录
*/
bool GetAppDir(char* appDir)
{

    char szWorkDir[MAX_PATH] = {0} ;

    memset(szWorkDir,0,MAX_PATH);
    if(!getcwd(szWorkDir, 260))
    {
        return false ;
    }

    sprintf(appDir,"%s",szWorkDir);
    return true ;
}

void TrimLeft(char* pString)
{
    int nLength = strlen(pString);

    int i = 0;
    for(i = 0; i < nLength; i++)
    {
        if(pString[i] == ' ')
        {
            continue;
        }
        else
        {
            break;
        }
    }
    if(i > 0)
    {
        memcpy(pString,pString + i,nLength - i);
        pString[nLength - i] = 0;
    }
}

void TrimRight(char* pString)
{
    int nLength = strlen(pString);
    int i = 0;
    for(i = nLength - 1; i >=  0; i--)
    {
        if(pString[i] == ' ' || pString[i] == '\r' ||pString[i] == '\n')
        {
            pString[i] = 0;
        }
        else
        {
            break;
        }
    }
}

void TrimStr(char* pStr)
{
    TrimRight(pStr);
    TrimLeft(pStr);
}


/**
 * @brief 将字符串转换为BCD格式并存储在缓冲区中
 * 
 * @param str 输入的字符串,长度必须是偶数
 * @param buffer 指向存储BCD码的缓冲区,大小应为 strlen(str) / 2
 * @return int 返回成功转换的字节数,若输入字符串长度不是偶数则返回 -1
 */
int str_to_bcd(const char *str, uint8_t *buffer) 
{
    size_t len = strlen(str);
    
    // 检查空字符串
    if (len == 0) {
        memset(buffer, 0, 5);
        return 5;
    }

    // 确保字符串长度是偶数且不超过10个字符
    if (len % 2 != 0 || len > 10) {
        LOG(LOG_ERROR, "str_to_bcd: Invalid input string length");
        return ERROR;
    }

    // 初始化缓冲区为全0
    memset(buffer, 0, 5);

    // 计算有效数据在缓冲区中的起始位置
    size_t bcd_size = len / 2;
    size_t start_index = 5 - bcd_size;

    // 遍历字符串,每两个字符一组
    size_t i = 0;
    for (i = 0; i < bcd_size; i++) {
        char high_nibble = str[i * 2];
        char low_nibble = str[i * 2 + 1];

        // 检查字符是否为有效的十六进制字符
        if (!(('0' <= high_nibble && high_nibble <= '9') ||
            !(('0' <= low_nibble && low_nibble <= '9') ||
              ('A' <= low_nibble && low_nibble <= 'F') ||
              ('a' <= low_nibble && low_nibble <= 'f')))) {
            LOG(LOG_ERROR, "str_to_bcd: Invalid input string character");
            return ERROR;
        }

        // 转换字符为数值
        uint8_t high_val = ('0' <= high_nibble && high_nibble <= '9') ? 
                          (high_nibble - '0') : 
                          (toupper(high_nibble) - 'A' + 10);
        uint8_t low_val = ('0' <= low_nibble && low_nibble <= '9') ? 
                         (low_nibble - '0') : 
                         (toupper(low_nibble) - 'A' + 10);

        // 组合成BCD码并存入缓冲区
        buffer[start_index + i] = (high_val << 4) | low_val;
    }

    return 5; // 固定返回5字节
}
/*
*函数名称:ReadConfig
*函数功能:读取配置表
*输   入:无  
*输   出:无
*返   回:true - 成功读取配置表   false - 读取配置表失败
*/
bool ReadConfig(void)
{
    static uint8_t tcp_dual_mode = 0;
    static char tcp_server_ip2[64] = {0};
    static uint16_t tcp_server_port2 = 0;
    static uint8_t tcp_connect_mode2 = 1;  // 默认IP模式
    char configFileName[256];
    char tempBuffer[1024];
    char findChar = '=';
    char keyStr[1024];
    char valueStr[1024];
    memset(configFileName,0,256);
    if(!GetAppDir(configFileName))
    {
        LOG(LOG_ERROR, "GetConfigAppDir Error");
        return false;
    }
    {
        char baseDir[256];
        memcpy(baseDir, configFileName, sizeof(baseDir));
        snprintf(configFileName, sizeof(configFileName), "%s%s", baseDir, CONFIG_FILE_PATH);
    }
    LOG(LOG_INFO,"config file Path is %s",configFileName);
    FILE* pFile = fopen(configFileName,"rb");
    if(NULL == pFile)
    {
        LOG(LOG_ERROR,"config file open error!");
        return false;
    }
    while(true)
    {
        memset(tempBuffer,0,1024);
        if(NULL == fgets(tempBuffer, 1024, pFile))
        {
            break;
        }
        char* pValue = strchr(tempBuffer, findChar);
        if(NULL == pValue)
        {
            continue;
        }
        int nPos = pValue - tempBuffer;
        memset(keyStr,0,1024);
        memset(valueStr,0,1024);
        memcpy(keyStr,tempBuffer,nPos);
        memcpy(valueStr,tempBuffer + nPos + 1,strlen(tempBuffer) - nPos - 1);
        TrimStr(keyStr);
        TrimStr(valueStr);
        if(keyStr[0] == '#' || strlen(keyStr) == 0 || strlen(valueStr) == 0)
        {
            continue;
        }

        #ifdef RTU_DEVICE
        if(strcasecmp(keyStr,"DTU") == 0)
        {
            int dtu_com = atoi(valueStr);
            if (dtu_com <= 0)
            {
                /* DTU=0：不用外置串口 DTU，平台经板载 4G 拨号后走 TCP；
                   仍保留索引 0 作平台任务队列/互斥（软通道，不 OpenUart） */
                g_stDevicelist.DTU = 0;
                g_bDtuSerialEnabled = false;
                LOG(LOG_INFO, "DTU serial disabled; platform via onboard 4G + TCP");
            }
            else
            {
                g_stDevicelist.DTU = dtu_com - 1;
                g_bDtuSerialEnabled = true;
                LOG(LOG_INFO,"DTU  uart COM is COM%d", g_stDevicelist.DTU + 1);
                g_stDevicelist.UartList[g_stDevicelist.DTU].staticUartType = DTU_TYPE;
            }
        }

        if(strcasecmp(keyStr,"Relay") == 0)
        {
            g_stDevicelist.Relay = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Relay  uart COM is COM%d",g_stDevicelist.Relay);
            g_stDevicelist.UartList[g_stDevicelist.Relay].staticUartType = RELAY_TYPE;
            
        }

        if(strcasecmp(keyStr,"WaterLevel") == 0)
        {
            g_stDevicelist.WaterLevel = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"WaterLevel  uart COM is COM%d",g_stDevicelist.WaterLevel);
            g_stDevicelist.UartList[g_stDevicelist.WaterLevel].staticUartType = WATERLEVEL_TYPE;
            
        }
        if(strcasecmp(keyStr,"ZigBee_down") == 0)
        {
            g_stDevicelist.ZigBee_down = atoi(valueStr) -1;
            LOG(LOG_INFO,"ZigBee_down  uart COM is COM%d",g_stDevicelist.ZigBee_down);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_down].staticUartType = ZIGBEE_DOWN_TYPE;
            

        }

        if(strcasecmp(keyStr,"Center_Device") == 0)
        {
            g_stDevicelist.Center_Device = atoi(valueStr) -1;
            LOG(LOG_INFO,"Center_Device  uart COM is COM%d",g_stDevicelist.Center_Device);
            g_stDevicelist.UartList[g_stDevicelist.Center_Device].staticUartType = CENTER_DEVICE;
            

        }
        
        #elif defined(DRIVE_DEVICE)
        if(strcasecmp(keyStr,"DC_MOTOR") == 0)
        {
            g_stDevicelist.DC_Motor = atoi(valueStr) -1;
            g_stDevicelist.UartList[g_stDevicelist.DC_Motor].staticUartType = DC_MOTOR_TYPE;
            LOG(LOG_INFO,"DC_Motor  uart COM is COM%d",g_stDevicelist.DC_Motor);
            
        }
        /* 铅鱼驱动器独立 485：无行车后可用空闲口，降低与水平驱动同总线负载 */
        if(strcasecmp(keyStr,"DC_MOTOR_FISH") == 0)
        {
            g_stDevicelist.DC_Motor_fish = atoi(valueStr) -1;
            if (g_stDevicelist.DC_Motor_fish >= 0
                && g_stDevicelist.DC_Motor_fish < MAX_UART_NUM) {
                g_stDevicelist.UartList[g_stDevicelist.DC_Motor_fish].staticUartType = DC_MOTOR_TYPE;
                LOG(LOG_INFO,"DC_Motor_fish uart COM is COM%d",
                    g_stDevicelist.DC_Motor_fish + 1);
            }
        }
        /* 转子/开关量 DMA5213 直挂 DRIVE（无行车后从 CAR 迁过来） */
        if(strcasecmp(keyStr,"DMA_5213") == 0)
        {
            g_stDevicelist.DMA_5213 = atoi(valueStr) -1;
            g_stDevicelist.UartList[g_stDevicelist.DMA_5213].staticUartType = DMA_5213_TYPE;
            LOG(LOG_INFO,"DMA_5213 uart COM is COM%d", g_stDevicelist.DMA_5213 + 1);
        }

        if(strcasecmp(keyStr,"Encoder") == 0)
        {
            g_stDevicelist.Encoder = atoi(valueStr) -1;
            LOG(LOG_INFO,"Encoder  uart COM is COM%d",g_stDevicelist.Encoder);
            g_stDevicelist.UartList[g_stDevicelist.Encoder].staticUartType = ENCODER_TYPE;
        }

        if(strcasecmp(keyStr,"TouchScreen") == 0)
        {
            g_stDevicelist.touchScreen = atoi(valueStr) -1;
            LOG(LOG_INFO,"touchScreen  uart COM is COM%d",g_stDevicelist.touchScreen);
            g_stDevicelist.UartList[g_stDevicelist.touchScreen].staticUartType = TOUCHSCREEN_TYPE;
            
        }
        if(strcasecmp(keyStr,"RTK_DEVICE") == 0)
        {
            g_stDevicelist.RTK_Device = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"RTK_TYPE  uart COM is COM%d",g_stDevicelist.RTK_Device);
            g_stDevicelist.UartList[g_stDevicelist.RTK_Device].staticUartType = RTK_TYPE;
            
        }

        if(strcasecmp(keyStr,"ZigBee_up") == 0)
        {
            g_stDevicelist.ZigBee_up = atoi(valueStr) -1;
            LOG(LOG_INFO,"ZigBee_up  uart COM is COM%d",g_stDevicelist.ZigBee_up);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_up].staticUartType = ZIGBEE_UP_TYPE;
            

        }

        if(strcasecmp(keyStr,"ZigBee_down") == 0)
        {
            g_stDevicelist.ZigBee_down = atoi(valueStr) -1;
            LOG(LOG_INFO,"ZigBee_down  uart COM is COM%d",g_stDevicelist.ZigBee_down);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_down].staticUartType = ZIGBEE_DOWN_TYPE;
            

        }
        if(strcasecmp(keyStr,"Break_relay") == 0)
        {
            g_stDevicelist.Relay = atoi(valueStr) -1;
            LOG(LOG_INFO,"Break_relay  uart COM is COM%d",g_stDevicelist.Relay);
            g_stDevicelist.UartList[g_stDevicelist.Relay].staticUartType = RELAY_TYPE;
        }
        

        #elif defined(CAR_DEVICE)

        if(strcasecmp(keyStr,"DMA_5213") == 0)
        {
            g_stDevicelist.DMA_5213 = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"DMA_5213  uart COM is COM%d",g_stDevicelist.DMA_5213);
            g_stDevicelist.UartList[g_stDevicelist.DMA_5213].staticUartType = DMA_5213_TYPE;
            
        }

        if(strcasecmp(keyStr,"ZigBee_up") == 0)
        {
            g_stDevicelist.ZigBee_up = atoi(valueStr) -1;
            LOG(LOG_INFO,"ZigBee_up  uart COM is COM%d",g_stDevicelist.ZigBee_up);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_up].staticUartType = ZIGBEE_UP_TYPE;
            
        }

        if(strcasecmp(keyStr,"ZigBee_down") == 0)
        {
            g_stDevicelist.ZigBee_down = atoi(valueStr) -1;
            LOG(LOG_INFO,"ZigBee_down  uart COM is COM%d",g_stDevicelist.ZigBee_down);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_down].staticUartType = ZIGBEE_DOWN_TYPE;
            
        }
         if(strcasecmp(keyStr,"Encoder") == 0)
        {
            g_stDevicelist.Encoder = atoi(valueStr) -1;
            LOG(LOG_INFO,"Encoder  uart COM is COM%d",g_stDevicelist.Encoder);
            g_stDevicelist.UartList[g_stDevicelist.Encoder].staticUartType = ENCODER_TYPE;
        }
        if(strcasecmp(keyStr,"Coulomb") == 0)
        {
            g_stDevicelist.Coulomb = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Coulomb  uart COM is COM%d",g_stDevicelist.Coulomb);
            g_stDevicelist.UartList[g_stDevicelist.Coulomb].staticUartType = COULOMB_TYPE;
            
        }
        if(strcasecmp(keyStr,"Radar_Speed") == 0)
        {
            g_stDevicelist.ncs = atoi(valueStr) -1;
            LOG(LOG_INFO,"ncs  uart COM is COM%d",g_stDevicelist.ncs);
            g_stDevicelist.UartList[g_stDevicelist.ncs].staticUartType = RADAR_TYPR;
            
        }
        if(strcasecmp(keyStr,"chuantong_zhuanzi") == 0)             //传统转子
        {
            g_stDevicelist.Traditional_Rotator = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Traditional_Rotator  uart COM is COM%d",g_stDevicelist.Traditional_Rotator);
            g_stDevicelist.UartList[g_stDevicelist.Traditional_Rotator].staticUartType = TRAITIONAL_ROTATOR_TYPE;
            
        }

        #elif defined(FISH_DEVICE)

        if(strcasecmp(keyStr,"ZigBee_up") == 0)
        {
            g_stDevicelist.ZigBee_up = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"ZigBee_up  uart COM is COM%d",g_stDevicelist.ZigBee_up);
            g_stDevicelist.UartList[g_stDevicelist.ZigBee_up].staticUartType = ZIGBEE_UP_TYPE;
            
        }

		// if(strcasecmp(keyStr,"Relay_DMA") == 0)
        // {
        //     g_stDevicelist.Relay_DMA = atoi(valueStr) -1;
        //     LOG(LOG_DEBUG,"Relay_DMA  uart COM is COM%d",g_stDevicelist.Relay_DMA);
        //     g_stDevicelist.UartList[g_stDevicelist.Relay_DMA].staticUartType = RELAY_DMA_TYPE;
        // }

        if(strcasecmp(keyStr,"DMA_5213") == 0)
        {
            g_stDevicelist.DMA_5213 = atoi(valueStr) -1;
            LOG(LOG_INFO,"DMA_5213  uart COM is COM%d",g_stDevicelist.DMA_5213);
            g_stDevicelist.UartList[g_stDevicelist.DMA_5213].staticUartType = DMA_5213_TYPE;
            
        }

        if(strcasecmp(keyStr,"VE_ADCP") == 0)
        {
            g_stDevicelist.ADCP = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"ADCP  uart COM is COM%d",g_stDevicelist.ADCP);
            g_stDevicelist.UartList[g_stDevicelist.ADCP].staticUartType = ADCP_TYPE;
            init_adcp_raw_data_processor();
           
        }
        if(strcasecmp(keyStr,"Doppler") == 0)
        {
            g_stDevicelist.Doppler = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Doppler  uart COM is COM%d",g_stDevicelist.Doppler);
            g_stDevicelist.UartList[g_stDevicelist.Doppler].staticUartType = DOPPLER_TYPE;
           
        }
        if(strcasecmp(keyStr,"Sediment_Depth_Temp") == 0)   //方型泥沙
        {
            g_stDevicelist.Sediment_Depth_Temp = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Sediment_Depth_Temp  uart COM is COM%d",g_stDevicelist.Sediment_Depth_Temp);
            g_stDevicelist.UartList[g_stDevicelist.Sediment_Depth_Temp].staticUartType = SEDI_DEPTH_TEMP_TYPE;
           
        }
        if(strcasecmp(keyStr,"chuantong_zhuanzi") == 0)     //传统转子
        {
            g_stDevicelist.Traditional_Rotator = atoi(valueStr) -1;
            LOG(LOG_DEBUG,"Traditional_Rotator  uart COM is COM%d",g_stDevicelist.Traditional_Rotator);
            g_stDevicelist.UartList[g_stDevicelist.Traditional_Rotator].staticUartType = TRAITIONAL_ROTATOR_TYPE;
            
        }

        #endif

		
        

        else if(strcasecmp(keyStr,"Baudrate1") == 0)
        {
            g_stDevicelist.UartList[0].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM1 Baudrate is %d",g_stDevicelist.UartList[0].uartpara.Baudrate);
        }
        else if(strcasecmp(keyStr,"Baudrate2") == 0)
        {
            g_stDevicelist.UartList[1].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM2 Baudrate is %d",g_stDevicelist.UartList[1].uartpara.Baudrate);
        }
        else if(strcasecmp(keyStr,"Baudrate3") == 0)
        {
            g_stDevicelist.UartList[2].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM3 Baudrate is %d",g_stDevicelist.UartList[2].uartpara.Baudrate);
        }
        else if(strcasecmp(keyStr,"Baudrate4") == 0)
        {
            g_stDevicelist.UartList[3].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM4 Baudrate is %d",g_stDevicelist.UartList[3].uartpara.Baudrate);
        }
        else if(strcasecmp(keyStr,"Baudrate5") == 0)
        {
            g_stDevicelist.UartList[4].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM5 Baudrate is %d",g_stDevicelist.UartList[4].uartpara.Baudrate);
        }
        else if(strcasecmp(keyStr,"Baudrate6") == 0)
        {
            g_stDevicelist.UartList[5].uartpara.Baudrate = atoi(valueStr);
            LOG(LOG_INFO,"COM6 Baudrate is %d",g_stDevicelist.UartList[5].uartpara.Baudrate);
        }

		if(strcasecmp(keyStr,"StationID") == 0)
		{
            int len = 0;
            //651协议中的站码按照bcd码编写,自定义协议中的站码按照字符串的ASCII码编写
            len = str_to_bcd(valueStr,g_RTUID);
            memcpy(g_aStationID ,valueStr,len * 2);
            
            LOG(LOG_DEBUG,"g_RTUID is");
            LOG_ARRAY(LOG_DEBUG,g_RTUID,sizeof(g_RTUID),"%02x");
            LOG(LOG_DEBUG,"StationID is");
            LOG_ARRAY(LOG_DEBUG,g_aStationID,sizeof(g_aStationID),"%02x"); 
		}


        if(strcasecmp(keyStr,"CenterStationID") == 0)
		{
			g_CenterStationID = atoi(valueStr);
            LOG(LOG_DEBUG,"g_CenterStationID %d",g_CenterStationID);
		}

		if(strcasecmp(keyStr,"Motor_Drive_car_Addr") == 0)
		{
			g_stDeviceAddr.u8Motor_Drive_car = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Motor_Drive_car is %d",g_stDeviceAddr.u8Motor_Drive_car);
		}
		if(strcasecmp(keyStr,"Motor_Drive_fish_Addr") == 0)
		{
			g_stDeviceAddr.u8Motor_Drive_fish = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Motor_Drive_fish is %d",g_stDeviceAddr.u8Motor_Drive_fish);
		}
		if(strcasecmp(keyStr,"Encoder_car_Addr") == 0)
		{
			g_stDeviceAddr.u8Encoder_car = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Encoder_car is %d",g_stDeviceAddr.u8Encoder_car);
		}
		if(strcasecmp(keyStr,"Encoder_fish_Addr") == 0)
		{
			g_stDeviceAddr.u8Encoder_fish = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Encoder_fish is %d",g_stDeviceAddr.u8Encoder_fish);
		}
        if(strcasecmp(keyStr,"Encoder_fish_incar_Addr") == 0)
		{
			g_stDeviceAddr.u8Encoder_fish_incar = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Encoder_fish_incar is %d",g_stDeviceAddr.u8Encoder_fish_incar);
		}
		if(strcasecmp(keyStr,"Relay_2_port_power_Addr") == 0)
		{
			g_stDeviceAddr.u8Relay_2_port_power = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Relay_2_port_power is %d",g_stDeviceAddr.u8Relay_2_port_power);
		}
		if(strcasecmp(keyStr,"Relay_2_port_break_Addr") == 0)
		{
			g_stDeviceAddr.u8Relay_2_port2_break = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Relay_2_port2_break is %d",g_stDeviceAddr.u8Relay_2_port2_break);
		}
		if(strcasecmp(keyStr,"Relay_8_port_Addr") == 0)
		{
			g_stDeviceAddr.u8Relay_8_port = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Relay_8_port is %d",g_stDeviceAddr.u8Relay_8_port);
		}
		if(strcasecmp(keyStr,"DMA_5213_addr") == 0)
		{
			g_stDeviceAddr.u8DMA_5213 = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8DMA_5213 is %d",g_stDeviceAddr.u8DMA_5213);
		}
		if(strcasecmp(keyStr,"WaterLevel_Addr") == 0)
		{
			g_stDeviceAddr.u8WaterLevel = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8WaterLevel is %d",g_stDeviceAddr.u8WaterLevel);
		}
        if(strcasecmp(keyStr,"Coulomb_Addr") == 0)      //库仑计
		{
			g_stDeviceAddr.u8CoulombAddr = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.Coulomb_Addr is %d",g_stDeviceAddr.u8CoulombAddr);
		}
        if(strcasecmp(keyStr,"TouchScreenAddr") == 0)
		{
			g_stDeviceAddr.u8TouchScreenAddr = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8TouchScreenAddr is %d",g_stDeviceAddr.u8TouchScreenAddr);
		}

        if(strcasecmp(keyStr,"SedimentAddr") == 0)
		{
			g_stDeviceAddr.u8SedimentAddr = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8SedimentAddr is %d",g_stDeviceAddr.u8SedimentAddr);
		}

        if(strcasecmp(keyStr,"Deepth_Tempe") == 0)//深度温度
		{
			g_stDeviceAddr.u8deepth_temp = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8deepth_temp is %d",g_stDeviceAddr.u8deepth_temp);
		}

        if(strcasecmp(keyStr,"Doppler_Addr") == 0)//adcp
		{
			g_stDeviceAddr.u8Doppler = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Doppler is %d",g_stDeviceAddr.u8Doppler);
		}
        if(strcasecmp(keyStr,"Radar_Speed_Addr") == 0)//流速仪
		{
			g_stDeviceAddr.u8Radar_Speed = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stDeviceAddr.u8Radar_Speed is %d",g_stDeviceAddr.u8Radar_Speed);
		}


        if(strcasecmp(keyStr,"Fish_type") == 0)
		{
			g_stTyls_config.u8Fish_type = atoi(valueStr) ;
            LOG(LOG_DEBUG,"u8Fish_type  is %d ",g_stTyls_config.u8Fish_type);
		}
        if(strcasecmp(keyStr,"Car_Adjust_Pos") == 0)
		{
			g_stTyls_config.i32CarAdjustPos= atoi(valueStr) ;
            LOG(LOG_DEBUG,"i32CarAdjustPos  is %d cm",g_stTyls_config.i32CarAdjustPos);
		}
        if(strcasecmp(keyStr,"Mount_Rise_Cm") == 0)     //从拉偏位置再上升多少cm(默认300)
        {
            g_stTyls_config.u16MountRiseCm = (uint16_t)atoi(valueStr);
            if(g_stTyls_config.u16MountRiseCm == 0) g_stTyls_config.u16MountRiseCm = 300;
            LOG(LOG_INFO,"g_stTyls_config.u16MountRiseCm is %u cm",g_stTyls_config.u16MountRiseCm);
        }
        if(strcasecmp(keyStr,"Fish_Adjust_Pos") == 0)
		{
			g_stTyls_config.u16FishAdjustPos= atoi(valueStr) ;
            LOG(LOG_DEBUG,"u16FishAdjustPos  is %d cm",g_stTyls_config.u16FishAdjustPos);
		}
        
        if(strcasecmp(keyStr,"WaterBase") == 0)
		{
			g_stTyls_config.stWaterLevelConfig.fWaterBase= atof(valueStr) ;
            LOG(LOG_DEBUG,"WaterBase  is %f cm",g_stTyls_config.stWaterLevelConfig.fWaterBase);
		}

        if(strcasecmp(keyStr,"WaterType") == 0)
		{
			g_stTyls_config.stWaterLevelConfig.u16WaterType= atoi(valueStr) ;
            LOG(LOG_DEBUG,"u16WaterType  is %d ",g_stTyls_config.stWaterLevelConfig.u16WaterType);
		}
        if(strcasecmp(keyStr,"ADCPType") == 0)
		{
			g_stTyls_config.u8ADCP_type = atoi(valueStr) ;
            LOG(LOG_DEBUG,"ADCPType  is %s",g_stTyls_config.u8ADCP_type == LINGKUAI_ADCP ? "LINGKUAI_ADCP" : "RDI_ADCP");
		}
        if(strcasecmp(keyStr,"ADCP_RAW_MODE") == 0)
        {
            g_stTyls_config.u8AdcpRawMode = atoi(valueStr);
            LOG(LOG_DEBUG, "ADCP_RAW_MODE = %d", g_stTyls_config.u8AdcpRawMode);
        }

        if(strcasecmp(keyStr,"Landao_kuadu") == 0)   //缆道跨度
		{
			g_stTyls_config.u32CableSpan = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u32CableSpan  is %d ",g_stTyls_config.u32CableSpan);
		}
        if(strcasecmp(keyStr,"zhuta_gaodu") == 0)   //主塔高度
		{
			g_stTyls_config.u16Main_Tower_high = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16Main_Tower_high  is %d ",g_stTyls_config.u16Main_Tower_high);
		}
        if(strcasecmp(keyStr,"futa_gaodu") == 0)   //副塔高度
		{
			g_stTyls_config.Secondary_Towe_high = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.Secondary_Towe_high  is %d ",g_stTyls_config.Secondary_Towe_high);
		}

        if(strcasecmp(keyStr,"Landao_chuidu") == 0)   //缆道垂度
		{
			g_stTyls_config.u32CableSag = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u32CableSag  is %d ",g_stTyls_config.u32CableSag);
		}
        if(strcasecmp(keyStr,"Lansheng_changdu") == 0)   //缆绳长度
		{
			g_stTyls_config.u32CalbeLong = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u32CalbeLong  is %d ",g_stTyls_config.u32CalbeLong);
		}

        if(strcasecmp(keyStr,"Lansheng_zizong") == 0)   //缆绳自重
		{
			g_stTyls_config.u16CableWeight_per_m = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16CableWeight_per_m  is %d ",g_stTyls_config.u16CableWeight_per_m);
		}

        if(strcasecmp(keyStr,"Qianyu_zhongliang") == 0)   //铅鱼重量(kg)
		{
			g_stTyls_config.u16FishWeight = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16FishWeight  is %d ",g_stTyls_config.u16FishWeight);
		}
        if(strcasecmp(keyStr,"Qianyu_anzhuanggaodu") == 0)   //铅鱼安装高度
		{
			g_stTyls_config.u16Fish_Fit_high = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16Fish_Fit_high  is %d ",g_stTyls_config.u16Fish_Fit_high);
		}


        if(strcasecmp(keyStr,"CarDistenseAdjust") == 0)   //小车运动误差补偿
		{
			g_stTyls_config.u16CarAdjustLen = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16CarAdjustLen  is %d ",g_stTyls_config.u16CarAdjustLen);
		}
        if(strcasecmp(keyStr,"FishDistenseAdjust") == 0)  //铅鱼运动误差补偿
		{
			g_stTyls_config.u16FishAdjustLen = atoi(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.u16FishAdjustLen  is %d ",g_stTyls_config.u16FishAdjustLen);
		}
        if(strcasecmp(keyStr,"Fish_encoder_dm") == 0)  //垂直编码器直径
		{
			g_stTyls_config.fFishEncoderDm = atof(valueStr) ;
            LOG(LOG_DEBUG,"g_stTyls_config.fFishEncoderDm  is %f ",g_stTyls_config.fFishEncoderDm);
		}

        /* ===== RTU<->DRIVE 直连TCP配置 ===== */
        if(strcasecmp(keyStr,"RTU_TCP_HEARTBEAT") == 0)   //RTU<->DRIVE 应用层心跳开关
        {
            g_stTyls_config.u8RtuTcpHeartbeat = (uint8_t)(atoi(valueStr) ? 1 : 0);
            LOG(LOG_DEBUG,"g_stTyls_config.u8RtuTcpHeartbeat  is %u ",g_stTyls_config.u8RtuTcpHeartbeat);
        }
        if(strcasecmp(keyStr,"LOG_LEVEL") == 0)         //日志级别 0=全部 1=DEBUG+ 2=WARNING+ 3=ERROR
        {
            int lv = atoi(valueStr);
            if(lv < 0) lv = 0;
            if(lv > 3) lv = 3;
            g_stTyls_config.u8LogLevel = (uint8_t)lv;
            set_log_level((LogLevel)lv);
            LOG(LOG_INFO,"g_stTyls_config.u8LogLevel is %u",g_stTyls_config.u8LogLevel);
        }
        if(strcasecmp(keyStr,"RTU_TCP_PORT") == 0)      //RTU侧监听端口(DRIVE侧连接端口)
        {
            g_stTyls_config.u16RtuTcpPort = (uint16_t)atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u16RtuTcpPort  is %u ",g_stTyls_config.u16RtuTcpPort);
        }
        if(strcasecmp(keyStr,"RTU_TCP_IP") == 0)        //RTU的IP(DRIVE侧连接RTU用)
        {
            struct in_addr stRtuAddr;
            if (inet_aton(valueStr, &stRtuAddr) != 0)
            {
                g_stTyls_config.u32RtuTcpIP = stRtuAddr.s_addr;
            }
            else
            {
                g_stTyls_config.u32RtuTcpIP = 0;
                LOG(LOG_WARNING, "RTU_TCP_IP format error: %s", valueStr);
            }
            LOG(LOG_DEBUG,"g_stTyls_config.u32RtuTcpIP  is 0x%08X ",g_stTyls_config.u32RtuTcpIP);
        }

        /* ===== 四川 AMS 测流设备操控规约 ===== */
        if(strcasecmp(keyStr,"SICHUAN_ENABLE") == 0)     //是否启用四川协议
        {
            g_stTyls_config.u8SichuanEnable = (uint8_t)(atoi(valueStr) ? 1 : 0);
            LOG(LOG_DEBUG,"g_stTyls_config.u8SichuanEnable  is %u ",g_stTyls_config.u8SichuanEnable);
        }
        if(strcasecmp(keyStr,"SICHUAN_SERVER_IP") == 0)  //四川平台服务器IP
        {
            struct in_addr stSichuanAddr;
            if (inet_aton(valueStr, &stSichuanAddr) != 0)
            {
                /* 点分 IPv4 */
                g_stTyls_config.u32SichuanServerIP = stSichuanAddr.s_addr;
                g_stTyls_config.aSichuanServerHost[0] = '\0';
            }
            else if (strlen(valueStr) > 0 && strlen(valueStr) < sizeof(g_stTyls_config.aSichuanServerHost))
            {
                /* 域名：连接时用 getaddrinfo 解析，例如 swjsc.scswllck.cn */
                g_stTyls_config.u32SichuanServerIP = 0;
                snprintf(g_stTyls_config.aSichuanServerHost,
                         sizeof(g_stTyls_config.aSichuanServerHost), "%s", valueStr);
                LOG(LOG_INFO, "SICHUAN_SERVER_IP 按域名处理: %s", g_stTyls_config.aSichuanServerHost);
            }
            else
            {
                g_stTyls_config.u32SichuanServerIP = 0;
                g_stTyls_config.aSichuanServerHost[0] = '\0';
                LOG(LOG_WARNING, "SICHUAN_SERVER_IP format error: %s", valueStr);
            }
            LOG(LOG_DEBUG,"g_stTyls_config.u32SichuanServerIP  is 0x%08X ",g_stTyls_config.u32SichuanServerIP);
        }
        if(strcasecmp(keyStr,"SICHUAN_SERVER_PORT") == 0) //四川平台服务器端口
        {
            g_stTyls_config.u16SichuanServerPort = (uint16_t)atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u16SichuanServerPort  is %u ",g_stTyls_config.u16SichuanServerPort);
        }
        if(strcasecmp(keyStr,"SICHUAN_STATION") == 0)   //四川规约站码(可含字母)
        {
            /* 四川协议的站码与自定义协议的 StationID 不一定一致，也不一定是纯数字，
               例如 606HF021。所有四川上下行报文统一用这里的站码。 */
            snprintf(g_stTyls_config.aSichuanStation,
                     sizeof(g_stTyls_config.aSichuanStation), "%s", valueStr);
            LOG(LOG_INFO, "SICHUAN_STATION = %s", g_stTyls_config.aSichuanStation);
        }

        if(strcasecmp(keyStr,"SICHUAN_RNP_INTERVAL") == 0) //RNP主动上报间隔(秒)
        {
            g_stTyls_config.u16SichuanRnpInterval = (uint16_t)atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u16SichuanRnpInterval  is %u s ",g_stTyls_config.u16SichuanRnpInterval);
        }

        if(strcasecmp(keyStr,"MEASURE_ENGINE") == 0)   //测流引擎：0=原状态机 1=简化状态机
        {
            g_stTyls_config.u8MeasureEngine = (uint8_t)atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u8MeasureEngine  is %u ",g_stTyls_config.u8MeasureEngine);
        }

        if(strcasecmp(keyStr,"Enable_mount_pos") == 0)       //是否启用拉偏
		{
			g_stTyls_config.u8EnableMount = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u8EnableMount is %d",g_stTyls_config.u8EnableMount);

		}
        if(strcasecmp(keyStr,"Enable_Down_to_platform") == 0)       //是否下降到平台
		{
			g_stTyls_config.u8EnableDownPlatform = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.u8EnableDownPlatform is %d",g_stTyls_config.u8EnableDownPlatform);

		}

        
        if(strcasecmp(keyStr,"StandbyTime") == 0)       //系统进入待机时间
		{
			g_stTyls_config.u16timeout_Intervel = atoi(valueStr);
            LOG(LOG_DEBUG,"StandbyTime  is %d minutes",g_stTyls_config.u16timeout_Intervel  );
            g_stTyls_config.u16timeout_Intervel  = g_stTyls_config.u16timeout_Intervel  * 60  ;
            
		}

        if(strcasecmp(keyStr,"a_value") == 0)       //A值
		{
			g_stTyls_config.stRotatorConfig.fa_value = atof(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.stRotatorConfig.fa_value   is %f",g_stTyls_config.stRotatorConfig.fa_value);
            
   
		}

        if(strcasecmp(keyStr,"b_value") == 0)       //b值
		{
			g_stTyls_config.stRotatorConfig.fb_value = atof(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.stRotatorConfig.fb_value   is %f",g_stTyls_config.stRotatorConfig.fb_value);

		}

        if(strcasecmp(keyStr,"Circel_value") == 0)       //n值
		{
			g_stTyls_config.stRotatorConfig.u16n_value = atoi(valueStr);
            LOG(LOG_DEBUG,"g_stTyls_config.stRotatorConfig.u16n_value   is %d",g_stTyls_config.stRotatorConfig.u16n_value);

		}

        if(strcasecmp(keyStr,"Radar_Duration") == 0)       //雷达测量时间
		{
			g_stMeasureTime.u16Ncs = atoi(valueStr);
            LOG(LOG_DEBUG,"Radar_Duration  is %d s",g_stMeasureTime.u16Ncs  );            
		}
        if(strcasecmp(keyStr,"Rotator_Duration") == 0)       //转子测量时间
		{
			g_stMeasureTime.u16Rotator = atoi(valueStr);
            LOG(LOG_DEBUG,"Rotator_Duration  is %d s",g_stMeasureTime.u16Rotator  );            
		}
        if(strcasecmp(keyStr,"Doppler_Duration") == 0)       //单点ADCP测量时间
		{
			g_stMeasureTime.u16Adcp = atoi(valueStr);
            LOG(LOG_DEBUG,"Doppler_TDuration  is %d s",g_stMeasureTime.u16Adcp  );            
		}
        if(strcasecmp(keyStr,"Sediment_Duration") == 0)       //泥沙测量时间
		{
			g_stMeasureTime.u16Muds = atoi(valueStr);
            LOG(LOG_DEBUG,"Sediment_Duration  is %d s",g_stMeasureTime.u16Muds  );            
		}
        if(strcasecmp(keyStr,"Temperature_Duration") == 0)       //温度测量时间
		{
			g_stMeasureTime.u16temperature = atoi(valueStr);
            LOG(LOG_DEBUG,"Temperature_Duration  is %d s",g_stMeasureTime.u16temperature  );            
		}

        // 与TCP相关的配置
        if(strcasecmp(keyStr,"TCP_MODE") == 0)
        {
            if(strcasecmp(valueStr, "server") == 0) {
                g_stTcpConfig.mode = TCP_MODE_SERVER;
                LOG(LOG_DEBUG, "TCP mode: SERVER");
            } else if(strcasecmp(valueStr, "client") == 0) {
                g_stTcpConfig.mode = TCP_MODE_CLIENT;
                LOG(LOG_DEBUG, "TCP mode: CLIENT");
            } else {
                g_stTcpConfig.mode = TCP_MODE_NONE;
                LOG(LOG_DEBUG, "TCP mode: DISABLED");
            }
        }
        // 在 TCP 相关配置区域添加：
        if(strcasecmp(keyStr,"CONNECT_IP_MODE") == 0)
        {
            g_stTcpConfig.connect_ip_mode = atoi(valueStr);
            LOG(LOG_DEBUG, "CONNECT_IP_MODE: %d (%s)", 
                g_stTcpConfig.connect_ip_mode,
                g_stTcpConfig.connect_ip_mode == 1 ? "IP mode" : "Domain mode");
        }

        if(strcasecmp(keyStr,"TCP_SERVER_IP") == 0)
        {
            snprintf(g_stTcpConfig.server_ip, sizeof(g_stTcpConfig.server_ip), "%s", valueStr);
            LOG(LOG_DEBUG, "TCP server IP: %s", g_stTcpConfig.server_ip);
        }

        if(strcasecmp(keyStr,"TCP_SERVER_PORT") == 0)
        {
            g_stTcpConfig.server_port = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP server port: %d", g_stTcpConfig.server_port);
        }

        if(strcasecmp(keyStr,"TCP_LOCAL_PORT") == 0)
        {
            g_stTcpConfig.local_port = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP local port: %d", g_stTcpConfig.local_port);
        }

        // TCP网桥和超时配置
        if(strcasecmp(keyStr,"TCP_BRIDGE_TIMEOUT") == 0)
        {
            g_stTcpConfig.bridge_timeout_ms = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP bridge timeout: %d ms", g_stTcpConfig.bridge_timeout_ms);
        }

        if(strcasecmp(keyStr,"TCP_MAX_RETRY") == 0)
        {
            g_stTcpConfig.max_retry_count = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP max retry count: %d", g_stTcpConfig.max_retry_count);
        }

        if(strcasecmp(keyStr,"TCP_KEEPALIVE") == 0)
        {
            g_stTcpConfig.enable_keepalive = (atoi(valueStr) != 0);
            LOG(LOG_DEBUG, "TCP keepalive: %s", g_stTcpConfig.enable_keepalive ? "enabled" : "disabled");
        }

        if(strcasecmp(keyStr,"TCP_QUICK_ACK") == 0)
        {
            g_stTcpConfig.enable_quick_ack = (atoi(valueStr) != 0);
            LOG(LOG_DEBUG, "TCP quick ACK: %s", g_stTcpConfig.enable_quick_ack ? "enabled" : "disabled");
        }

        // 5秒超时配置
        if(strcasecmp(keyStr,"TCP_TIMEOUT_SECONDS") == 0)
        {
            g_stTcpConfig.timeout_seconds = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP timeout: %d seconds", g_stTcpConfig.timeout_seconds);
        }

        // 服务端多客户端配置
        if(strcasecmp(keyStr,"TCP_MAX_CLIENTS") == 0)
        {
            g_stTcpConfig.max_clients = atoi(valueStr);
            if (g_stTcpConfig.max_clients == 0) {
                g_stTcpConfig.max_clients = 1; // 单客户端模式：默认1个
            }
            LOG(LOG_DEBUG, "TCP max clients: %d", g_stTcpConfig.max_clients);
        }

        if(strcasecmp(keyStr,"TCP_CLIENT_TIMEOUT") == 0)
        {
            g_stTcpConfig.client_timeout_seconds = atoi(valueStr);
            if (g_stTcpConfig.client_timeout_seconds == 0) {
                g_stTcpConfig.client_timeout_seconds = 30; // 默认5分钟
            }
            LOG(LOG_DEBUG, "TCP client timeout: %d seconds", g_stTcpConfig.client_timeout_seconds);
        }

        if(strcasecmp(keyStr,"TCP_CLIENT_ID") == 0)
        {
            snprintf(g_stTcpConfig.client_id_str, sizeof(g_stTcpConfig.client_id_str), "%s", valueStr);
            LOG(LOG_DEBUG, "TCP client ID: %s", g_stTcpConfig.client_id_str);
        }



   

        if(strcasecmp(keyStr,"TCP_DUAL_MODE") == 0) {
            tcp_dual_mode = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP_DUAL_MODE: %d", tcp_dual_mode);
        }
        if(strcasecmp(keyStr,"TCP_SERVER_IP2") == 0) {
            snprintf(tcp_server_ip2, sizeof(tcp_server_ip2), "%s", valueStr);
            LOG(LOG_DEBUG, "TCP_SERVER_IP2: %s", tcp_server_ip2);
        }
        if(strcasecmp(keyStr,"TCP_SERVER_PORT2") == 0) {
            tcp_server_port2 = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP_SERVER_PORT2: %d", tcp_server_port2);
        }
        if(strcasecmp(keyStr,"TCP_CONNECT_MODE2") == 0) {
            tcp_connect_mode2 = atoi(valueStr);
            LOG(LOG_DEBUG, "TCP_CONNECT_MODE2: %d", tcp_connect_mode2);
        }


        if(strcasecmp(keyStr,"SET_LOG_LEVEL") == 0)
        {
            int lv = atoi(valueStr);
            if(lv < 0) lv = 0;
            if(lv > 3) lv = 3;
            g_stTcpConfig.log_level = lv;
            /* 原来只存进 g_stTcpConfig 却没人调用 set_log_level，配置形同虚设；
               注意 LogLevel 枚举 INFO=0 < DEBUG=1 < WARNING=2 < ERROR=3，
               且 log_write 是 "level < log_filter 丢弃"，所以 0 才是"全部打印"。 */
            set_log_level((LogLevel)lv);
            LOG(LOG_INFO, "SET_LOG_LEVEL: %d (0=全部 1=DEBUG+ 2=WARNING+ 3=ERROR)", lv);
        }


        

        //定位相关配置
        if(strcasecmp(keyStr,"LOCATION_TYPE") == 0)       //定位类型
        {
            g_LocationType = atoi(valueStr);
            LOG(LOG_DEBUG, "LOCATION_TYPE: %s", g_LocationType == RTK_LOCATION_MODE ? "RTK_LOCATION_MODE" : "ENCODER_LOCATION_MODE");  
        }
        
        if(strcasecmp(keyStr,"BASE_POINT_TYPE") == 0)       //基点类型
        {
            g_BasePotinType = atoi(valueStr);
            LOG(LOG_DEBUG, "BASE_POINT_TYPE: %s", g_BasePotinType == BASE_POINT_FROM_CONFIG ? "from config file" : "from device");  
        }
        if(g_BasePotinType == BASE_POINT_FROM_CONFIG)
        {
            if(strcasecmp(keyStr,"BASE_LAT") == 0)          //基点纬度
            {
                g_baselatitude = atof(valueStr);
                LOG(LOG_DEBUG, "BASE_LAT: %f", g_baselatitude);  
            }
            if(strcasecmp(keyStr,"BASE_LON") == 0)          //基点经度
            {
                g_baselongtitude = atof(valueStr);
                LOG(LOG_DEBUG, "BASE_LON: %f", g_baselongtitude);  
            }
            if(strcasecmp(keyStr,"BASE_ATL") == 0)          //基点海拔
            {
                g_basealtitude = atof(valueStr);
                LOG(LOG_DEBUG, "BASE_ATL: %f", g_basealtitude);  
            }
            
        }
        

	
    }
    fclose(pFile);

    // 只在客户端模式下填充目标配置
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) 
    {
        g_stTcpConfig.target_count = 1;  // 至少第一个
        snprintf(g_stTcpConfig.targets[0].server_addr, sizeof(g_stTcpConfig.targets[0].server_addr),
                 "%s", g_stTcpConfig.server_ip);
        g_stTcpConfig.targets[0].server_port = g_stTcpConfig.server_port;
        g_stTcpConfig.targets[0].addr_mode = g_stTcpConfig.connect_ip_mode;
        g_stTcpConfig.targets[0].enabled = 1;

        /* 单客户端模式：只保留一个服务器目标（原双服务器/多目标代码已移除） */
        if (tcp_dual_mode) {
            LOG(LOG_WARNING, "TCP_DUAL_MODE 已废弃：本工程为单客户端模式,仅连接 TCP_SERVER_IP");
        }
    } 
    else 
    {
        g_stTcpConfig.target_count = 0;
    }

    // 安全打印日志（避免越界）
    LOG(LOG_DEBUG, "TCP targets: count=%d", g_stTcpConfig.target_count);
    for (int i = 0; i < g_stTcpConfig.target_count && i < 2; i++) {
        LOG(LOG_DEBUG, "  target[%d]: %s:%d (mode=%d)", i,
            g_stTcpConfig.targets[i].server_addr,
            g_stTcpConfig.targets[i].server_port,
            g_stTcpConfig.targets[i].addr_mode);
    }

    
    return true;
}



/*
*函数名称:OpenUart
*函数功能:打开串口
*输   入:uint8_t u8PortSeri  串口序号   int baudrate    波特率
*输   出:无
*返   回:串口句柄
*/
int OpenUart(uint8_t u8PortSeri,int baudrate)
{
    //struct Uart_Param UartList[6];
#if defined(BOARD_GT6606)
    /* GT660X Ubuntu: COM1..COM5 -> /dev/ttyAMA0..ttyAMA4（见用户手册硬件资源对照表） */
    char * UartName[MAX_UART_NUM] = {
        "/dev/ttyAMA0", "/dev/ttyAMA1", "/dev/ttyAMA2",
        "/dev/ttyAMA3", "/dev/ttyAMA4", "/dev/ttyAMA5"
    };
#else
    char * UartName[MAX_UART_NUM] = {"/dev/ttyS1","/dev/ttyS2","/dev/ttyS3","/dev/ttyS4","/dev/ttyS5","/dev/ttyS6"};
    //char * UartName[MAX_UART_NUM] = {"/dev/ttyS0","/dev/ttyS1","/dev/ttyS2","/dev/ttyS3","/dev/ttyW0","/dev/ttyW1"};
#endif
    int fd = open(UartName[u8PortSeri],O_RDWR | O_NOCTTY);//| O_NDELAY
    if(-1 == fd)
    {
        perror("open uart error");
        LOG(LOG_ERROR,"open uart error",errno);
        return ERROR;
    }
    g_stDevicelist.UartList[u8PortSeri].i32fd = fd;
    	
    return fd;
}

/*
*函数名称:SetUartProperties
*函数功能:设置串口属性
*输   入:uint8_t u8PortSeri  串口序号   int baudrate    波特率
*输   出:无
*返   回:true - 设置成功   false - 设置失败
*/
int SetUartProperties (int32_t fd, uint32_t baudrate)//
{
    int status;
    speed_t Set_speed = 0;
    struct termios option;
    //printf("set fd is %d,baudrate is %d\n",fd,baudrate);
    memset(&option,0,sizeof (option));
    tcgetattr(fd, &option); 
    switch(baudrate)
    {
        case 1200:
        Set_speed = B1200;
        break;
    case 1800:
        Set_speed = B1800;
        break;
    case 2400:
        Set_speed = B2400;
        break;
    case 4800:
        Set_speed = B4800;
        break;
    case 9600:
        Set_speed = B9600;
        break;
    case 19200:
        Set_speed = B19200;
        break;
    case 38400:
        Set_speed = B38400;
        break;
    case 57600:
        Set_speed = B57600;
        break;
    case 115200:
        Set_speed = B115200;
        break;
    case 230400:
        Set_speed = B230400;
        break;
    default: // 默认配置为 9600
        Set_speed = B9600;
        printf("default baud rate: 9600\n");
        break;
    }
	cfsetispeed(&option, Set_speed); // 设置输入波特率
	cfsetospeed(&option, Set_speed); // 设置输出波特率

    option.c_cflag |= CLOCAL;	//本地连接
	option.c_cflag |= CREAD;	// 启用接收器
	option.c_cflag &= ~CRTSCTS; // 禁用硬件流控
    // 关键改进：完全禁用软件流控
    option.c_iflag &= ~(ICRNL | IXON | IXOFF | IXANY);
    option.c_cflag &= ~PARENB;  // 禁用奇偶校验

    if(fd == g_stDevicelist.UartList[g_stDevicelist.DC_Motor].i32fd)
    {
        LOG(LOG_DEBUG, "DC_Motor COM fd is",g_stDevicelist.UartList[g_stDevicelist.DC_Motor].i32fd);
        option.c_cflag |= CSTOPB;   //2位停止位
    }
    else
    {
        option.c_cflag &= ~CSTOPB;  //~1位停止位
    }
    

    option.c_cflag &= ~CSIZE;  //屏蔽字符大小位 

    option.c_cflag |= CS8;   //8个数据位 


	option.c_oflag &= ~OPOST;						   // 设置输出模式
	option.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG); // 设置输入模式

	option.c_cc[VTIME] = 1; /// 100ms
	option.c_cc[VMIN] =  0;	//0 byte wait

    tcflush(fd,TCIOFLUSH);
    status = tcsetattr(fd, TCSANOW, &option);

    if (status < 0)
    {
        LOG(LOG_ERROR,"tcsetattr error:%s", strerror(errno));       
        return ERROR;
 
    }

    status  =  tcgetattr(fd,&option);
    if (status != 0)
    {
        LOG(LOG_ERROR,"tcsetattr error:%s", strerror(errno));
        return ERROR;
 
    } 
    return true;

}



/*
*函数名称:InitAllUart
*函数功能:初始化所有串口,开启串口接收线程
*输   入:无
*输   出:无
*返   回:true - 成功   false - 失败
*/
int InitAllUart()
{
    int i = 0;
    g_stDevicelist.DeviceNum = 0;
    int ret = SUCCESS;
    
    for(i = 0;i< MAX_UART_NUM;i++)
    {
        if (g_stDevicelist.UartList[i].staticUartType != -1) 
        { // 仅初始化已配置的串口
            ret = OpenUart(i,g_stDevicelist.UartList[i].uartpara.Baudrate);
            if(-1 ==  ret)
            {
                LOG(LOG_ERROR,"Uart %d Open Error\n",i);
                return ERROR;
            }
            
            
            SetUartProperties(ret,g_stDevicelist.UartList[i].uartpara.Baudrate);
            g_stDevicelist.UartList[i].ringfifo = kfifo_init(MAX_FIFO_LEN);
            task_queue_init(&g_stUartDataTool[i].taskQueue);     //初始化任务队列,,每个串口一个任务队列
            if (g_stDevicelist.UartList[i].ringfifo == NULL) 
            {
                LOG(LOG_ERROR, "UART %d ringfifo init failed", i);
            }
            init_buffer(&g_stUartDataTool[i].smoothbuffer);        //初始化滑动窗口 
            pthread_mutex_init(&g_stUartDataTool[i].logic_mutex, NULL);
            memset(&g_stUartDataTool[i].smoothstate,0,sizeof(HoltState));
            g_stDevicelist.DeviceNum ++;
            printf("Uart %d open success!,fd is %d,baundate is %d\n",i+1,g_stDevicelist.UartList[i].i32fd,g_stDevicelist.UartList[i].uartpara.Baudrate);
        }
        
    }
    startUartReceiveThread(&g_stDevicelist);
    LOG(LOG_INFO,"InitAllUart Success");
    return ret;
}

/*
*函数名称:InitUartTask
*函数功能:初始化串口任务线程
*输   入:无
*输   出:无
*返   回:true - 成功   false - 失败
*/
/* 无串口 DTU 时：初始化平台软通道（任务队列/互斥），供 TCP 侧 RecCommand/日志上报复用 */
static void InitPlatformSoftChannel(void)
{
#ifdef RTU_DEVICE
    if (g_bDtuSerialEnabled || !IsDtuChannelReady())
        return;
    int i = g_stDevicelist.DTU;
    if (g_stDevicelist.UartList[i].staticUartType != -1)
        return; /* 已被真实串口占用 */
    g_stDevicelist.UartList[i].i32fd = -1;
    task_queue_init(&g_stUartDataTool[i].taskQueue);
    pthread_mutex_init(&g_stUartDataTool[i].logic_mutex, NULL);
    memset(&g_stUartDataTool[i].smoothstate, 0, sizeof(HoltState));
    LOG(LOG_INFO, "Platform soft channel ready (index=%d, no UART DTU)", i);
#endif
}

int InitUartTask()
{
    int i = 0;
    int ret = 0;
    LOG(LOG_DEBUG,"g_stDevicelist.DeviceNum IS %d",g_stDevicelist.DeviceNum);
    /* 按 MAX_UART_NUM 遍历：去掉 DTU(COM1) 后 DeviceNum 不再等于最大下标+1 */
    for( i = 0; i < MAX_UART_NUM; i++)
    {
        // 打印当前串口的初始化状态

        if (g_stDevicelist.UartList[i].ringfifo == NULL) 
        {
            continue; // 跳过未初始化的串口
        }
        if (g_stDevicelist.UartList[i].i32fd < 0) {
            LOG(LOG_DEBUG, "UART %d fd is invalid (%d), skip thread creation", i, g_stDevicelist.UartList[i].i32fd);
            continue;
        }
        
        ret = StartDealTaskThread(&g_stDevicelist.UartList[i]);
        if (ret != SUCCESS) {
            LOG(LOG_ERROR, "Failed to create thread for UART %d", i);
        }
    }
    LOG(LOG_INFO,"InitUartTask Success");
    return ret;
}


int InitWatchDog()
{

    int timeout = 14;  // 超时时间（秒）
    // 打开看门狗设备
    if ((g_WatchDogFd = open(WATCHDOG_DEV, O_RDWR)) < 0) 
    {
        LOG(LOG_ERROR,"Failed to open watchdog");
        g_WatchDogFd = -1;
        return ERROR;
    }

    /* GT660X 部分内核不支持 WDIOC_SETTIMEOUT，但 /dev/watchdog 仍可按默认超时喂狗。
       失败时保持 fd 打开并继续喂狗，不要 close/exit（否则进程直接退出，看门狗反而无人喂）。 */
    if (ioctl(g_WatchDogFd, WDIOC_SETTIMEOUT, &timeout) != 0) 
    {
        LOG(LOG_WARNING,"WDIOC_SETTIMEOUT unsupported, keep default timeout, fd=%d", g_WatchDogFd);
    }
    else
    {
        LOG(LOG_DEBUG,"Watch dog timeout set to %d s, fd=%d", timeout, g_WatchDogFd);
    }
    LOG(LOG_DEBUG,"Watch dog init success,fd is %d",g_WatchDogFd);
    return g_WatchDogFd;

}

void FeedWatchDog(void *arg)
{
    // 检查 g_WatchDogFd 是否有效
    if (g_WatchDogFd < 0) {
        LOG(LOG_ERROR, "Invalid WatchDog file descriptor");
        return;
    }

    char buf = '1';
    ssize_t ret = write(g_WatchDogFd, &buf, 1);

    // 检查 write 是否成功
    if (ret != 1) {
        LOG(LOG_ERROR, "Failed to feed WatchDog: %s", strerror(errno));
        return;
    }

    LOG(LOG_INFO, "WATCH DOG FEED");
}

/**
 * @brief 独立喂狗线程（不经过 timer_manager）
 *
 * 定时器回调是在 timer 线程里持锁同步执行的，只要某个回调阻塞超过看门狗超时（14 秒），
 * 喂狗定时器就不会再执行 → 整机被硬件复位，现场日志也留不下来。
 * 这里用独立线程喂狗，并在 timer 线程停滞后打印告警；停滞超过 30 秒才停止喂狗，
 * 让硬件看门狗兜底复位，避免设备"假活"。
 */
void* WatchdogFeedThread(void* arg)
{
    (void)arg;

    unsigned long last_tick = g_timer_tick_count;
    int  stall_sec = 0;
    char buf = '1';

    LOG(LOG_DEBUG, "独立看门狗喂狗线程已启动");

    while (1)
    {
        sleep(1);

        if (g_WatchDogFd > 0)
        {
            if (write(g_WatchDogFd, &buf, 1) != 1)
            {
                LOG(LOG_ERROR, "喂狗失败: %s", strerror(errno));
            }
        }

        if (g_timer_tick_count == last_tick)
        {
            stall_sec++;
            if (stall_sec == 5)
            {
                LOG(LOG_ERROR, "timer 线程已 %d 秒未推进（某回调阻塞），继续喂狗以便抓现场", stall_sec);
            }
            else if (stall_sec == 10)
            {
                LOG(LOG_ERROR, "timer 线程已卡住 %d 秒，仍继续喂狗；超过 30 秒将交给硬件看门狗", stall_sec);
            }
        }
        else
        {
            if (stall_sec >= 5)
            {
                LOG(LOG_WARNING, "timer 线程已恢复（最长卡顿 %d 秒）", stall_sec);
            }
            stall_sec = 0;
            last_tick = g_timer_tick_count;
        }

        if (stall_sec >= 30)
        {
            LOG(LOG_ERROR, "timer 线程卡死 %d 秒，停止喂狗，等待硬件复位", stall_sec);
            break;
        }
    }

    return NULL;
}










/*
*函数名称:InitDevice
*函数功能:初始化设备
*输   入:无
*输   出:无
*返   回:true - 成功   false - 失败
*/
// 修改 InitDevice 函数,增加网桥环境初始化顺序
int InitDevice()
{
    static bool initialized = false;
    
    if (initialized) {
        LOG(LOG_WARNING, "Device already initialized");
        return SUCCESS;
    }
    
    // 注册信号处理
    RegisterSignalHandlers();
    
    if (!ReadConfig()) {
        return ERROR;
    }
    
    // 初始化发送队列
    if (SendQueue_Init() != SUCCESS) {
        LOG(LOG_ERROR, "Failed to initialize send queue");
        return ERROR;
    }
    
    if (ERROR == InitAllUart()) {
        SendQueue_Destroy();
        return ERROR;
    }

    InitPlatformSoftChannel();
    
    sleep(2);
    
    if (ERROR == InitUartTask()) {
        SendQueue_Destroy();
        return ERROR;
    }
    
    // // 根据设备类型自动设置TCP模式
    // #ifdef CAR_DEVICE
    // // CAR设备作为TCP服务器
    // g_stTcpConfig.mode = TCP_MODE_SERVER;
    // g_stTcpConfig.local_port = 5000; // 默认端口
    // LOG(LOG_INFO, "CAR device: TCP server mode on port %d", g_stTcpConfig.local_port);
    
    // #elif defined(DRIVE_DEVICE)
    // // DRIVE设备作为TCP客户端,连接到CAR
    // g_stTcpConfig.mode = TCP_MODE_CLIENT;
    // strcpy(g_stTcpConfig.server_ip, "192.168.1.233"); // CAR的IP
    // g_stTcpConfig.server_port = 5000;
    // LOG(LOG_INFO, "DRIVE device: TCP client mode, connecting to %s:%d", 
    //     g_stTcpConfig.server_ip, g_stTcpConfig.server_port);
    
    // #elif defined(FISH_DEVICE)
    // // FISH设备作为TCP客户端,连接到CAR
    // g_stTcpConfig.mode = TCP_MODE_CLIENT;
    // strcpy(g_stTcpConfig.server_ip, "192.168.1.233"); // CAR的IP
    // g_stTcpConfig.server_port = 5000;
    // LOG(LOG_INFO, "FISH device: TCP client mode, connecting to %s:%d", 
    //     g_stTcpConfig.server_ip, g_stTcpConfig.server_port);
    
    // #else
    // // RTU或其他设备,不使用TCP
    // g_stTcpConfig.mode = TCP_MODE_NONE;
    // LOG(LOG_INFO, "RTU device: TCP disabled");
    // #endif
    
    // 初始化TCP通信
    if (g_stTcpConfig.mode != TCP_MODE_NONE) 
    {
        if (ERROR == InitTcpCommunication()) 
        {
            LOG(LOG_WARNING, "TCP initialization failed, continuing with UART only");
        } 
        else 
        {
            LOG(LOG_DEBUG, "TCP initialized successfully");
        }
    }
    
    initialized = true;
    LOG(LOG_INFO, "Device initialization completed");
    return SUCCESS;
}

void GlobalInit()
{
    for(int i = 0;i< MAX_UART_NUM;i++)
    {
        g_stDevicelist.UartList[i].staticUartType = -1;
        g_stDevicelist.UartList[i].i32fd = -1;
    }
    g_stDevicelist.DTU = -1;
    g_stDevicelist.DC_Motor = -1;
    g_stDevicelist.DC_Motor_fish = -1;
    g_stDevicelist.DMA_5213 = -1;
    g_bDtuSerialEnabled = false;
    #ifdef DRIVE_DEVICE
    ReadCablewayPara(&g_stSetCableway);
    ReadAutoMeasurePara(&g_stAutoMeasure);
    ReadRotatorConfig(&g_stRotatorConfig);
    ReadSectionPara_new(&g_stSection_new);
    #elif defined(RTU_DEVICE)
    /* RTU 主机屏首页断面图需要本地断面参数 */
    ReadSectionPara_new(&g_stSection_new);
    #endif
	
}
/*
*函数名称:InitMeasureConfig
*函数功能:测量参数初始化,包括断面参数、缆道参数、自动测量参数
*输   入:无
*输   出:无
*返   回:true - 成功   false - 失败
*/
#if defined(FISH_DEVICE) || defined(CAR_DEVICE)
/* simple_sensor_state_machine_poll 是普通轮询函数(void)，而线程入口需要
   void *(*)(void *)；这里用薄包装做转换，避免不兼容的函数指针。 */
static void *sensor_sm_thread(void *arg)
{
    simple_sensor_state_machine_poll(arg);
    return NULL;
}
#endif

int InitMeasureConfig()
{
    int ret = 0;
    
    #ifdef FISH_DEVICE 
    pthread_t tid;
    if (pthread_create(&tid, NULL, sensor_sm_thread, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to create sensor state machine thread for FISH");
        return ERROR;
    }
    pthread_detach(tid);
    LOG(LOG_DEBUG, "Sensor state machine thread created for FISH");
    
    #elif defined CAR_DEVICE
    pthread_t tid;
    if (pthread_create(&tid, NULL, sensor_sm_thread, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to create sensor state machine thread for CAR");
        return ERROR;
    }
    pthread_detach(tid);
    LOG(LOG_DEBUG, "Sensor state machine thread created for CAR");
    #elif defined DRIVE_DEVICE
    if(g_stTyls_config.i32CarAdjustPos == 0)
    {
        g_stTyls_config.i32CarAdjustPos = CAR_ADJUST_POSITION;
    }
    if(g_stTyls_config.u16FishAdjustPos == 0)
    {
        g_stTyls_config.u16FishAdjustPos = FISH_ADJUST_POSITION;
    }
    #endif
    
    return ret;
}



#include <signal.h>
#include <execinfo.h>
#include <setjmp.h>

// 全局清理标志和跳转点
static volatile sig_atomic_t g_cleanup_in_progress = 0;

// 异步信号安全的信号处理函数
void signal_handler(int sig) {
    // 只使用异步信号安全的系统调用
    
    // 立即刷新所有缓冲区
    fflush(stdout);
    fflush(stderr);
    
    // 使用write系统调用输出信号信息
    const char sig_msg[] = "\n=== EMERGENCY SHUTDOWN: Signal ";
    IGNORE_RESULT(write(STDERR_FILENO, sig_msg, sizeof(sig_msg)-1));
    
    // 安全地将信号编号转换为字符串
    char sig_num[16];
    int n = sig;
    int i = 0;
    
    if (n == 0) {
        sig_num[i++] = '0';
    } else {
        // 反转存储数字
        char temp[16];
        int j = 0;
        while (n > 0) {
            temp[j++] = '0' + (n % 10);
            n /= 10;
        }
        // 反转回来
        while (j > 0) {
            sig_num[i++] = temp[--j];
        }
    }
    sig_num[i] = '\0';
    
    IGNORE_RESULT(write(STDERR_FILENO, sig_num, i));
    IGNORE_RESULT(write(STDERR_FILENO, " ===\n", 5));
    
    // 获取堆栈跟踪（仅地址）
    void *array[30];
    size_t size = backtrace(array, 30);
    
    // 输出堆栈地址
    const char trace_msg[] = "Stack trace (addresses only):\n";
    IGNORE_RESULT(write(STDERR_FILENO, trace_msg, sizeof(trace_msg)-1));
    
    for (size_t idx = 0; idx < size; idx++) {
        // 手动格式化地址,避免使用非安全函数
        uintptr_t addr = (uintptr_t)array[idx];
        char hex_buf[20];  // "0x" + 16位十六进制 + 换行符 + 终止符
        int pos = 0;
        
        hex_buf[pos++] = '0';
        hex_buf[pos++] = 'x';
        
        // 转换为十六进制
        for (int j = 28; j >= 0; j -= 4) {  // 32位地址：8个十六进制数字
            uint8_t nibble = (addr >> j) & 0xF;
            hex_buf[pos++] = (nibble < 10) ? ('0' + nibble) : ('a' + nibble - 10);
        }
        
        hex_buf[pos++] = '\n';
        hex_buf[pos] = '\0';
        
        IGNORE_RESULT(write(STDERR_FILENO, "  ", 2));
        IGNORE_RESULT(write(STDERR_FILENO, hex_buf, pos));
    }
    
    // 紧急关闭socket（使用原始系统调用）
    // 注意：这里直接访问全局变量,不获取锁
    if (g_stTcpConfig.sockfd > 0) {
        shutdown(g_stTcpConfig.sockfd, SHUT_RDWR);
        close(g_stTcpConfig.sockfd);
        g_stTcpConfig.sockfd = -1;
    }
    
    // 关闭看门狗文件描述符
    // if (g_WatchDogFd > 0) {
    //     // 向看门狗写入'V'字符来禁用看门狗
    //     char disable_cmd = 'V';
    //     write(g_WatchDogFd, &disable_cmd, 1);
    //     close(g_WatchDogFd);
    //     g_WatchDogFd = -1;
    // }
    
    // 直接退出,避免任何清理操作
    _exit(1);
}


// 简化的信号处理注册
void RegisterSignalHandlers(void) {
    struct sigaction sa;
    
    // 设置信号处理函数
    sa.sa_handler = signal_handler;
    sigemptyset(&sa.sa_mask);
    
    // 添加所有信号到掩码,防止处理信号时被其他信号中断
    sigaddset(&sa.sa_mask, SIGSEGV);
    sigaddset(&sa.sa_mask, SIGPIPE);
    sigaddset(&sa.sa_mask, SIGABRT);
    sigaddset(&sa.sa_mask, SIGINT);
    sigaddset(&sa.sa_mask, SIGTERM);
    
    sa.sa_flags = SA_RESTART;  // 系统调用被信号中断后自动重启
    
    sigaction(SIGSEGV, &sa, NULL); // 段错误
    sigaction(SIGPIPE, &sa, NULL); // 管道破裂
    sigaction(SIGABRT, &sa, NULL); // 断言失败
    sigaction(SIGINT,  &sa, NULL); // Ctrl+C
    sigaction(SIGTERM, &sa, NULL); // 终止信号
    
    // 忽略某些信号
    signal(SIGUSR1, SIG_IGN);  // 任务超时信号
    
    LOG(LOG_INFO, "Signal handlers registered");
}