#ifndef COMMON_H
#define COMMON_H
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <errno.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <signal.h>
#include <linux/watchdog.h>
#include <dirent.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <stdbool.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <limits.h>
#include <ctype.h>

#include "Rotator_config.h"
#include "ringfifo.h"
#include "task_queue.h"
#include "smoothmonitor.h"
#include "log.h"

/* 消化 write/read/fread/system 等 warn_unused_result，不改变原行为 */
#define IGNORE_RESULT(expr) do { if (expr) {} } while (0)
 //#include <asm-generic/siginfo.h>
#define MAX_PATH 260     
#ifdef FISH_DEVICE
#define CONFIG_FILE_PATH   "/tyls.conf_fish"   //配置文件路径
#elif defined(RTU_DEVICE)
#define CONFIG_FILE_PATH   "/tyls.conf_rtu"
#elif defined(DRIVE_DEVICE)
#define CONFIG_FILE_PATH   "/tyls.conf_drive"
#elif defined(CAR_DEVICE)
#define CONFIG_FILE_PATH   "/tyls.conf_car"
#endif
//#define CONFIG_FILE_PATH   "/tyls.conf"   //配置文件路径
#define RECEVIE_BUFFER_LENGTH  1024
#define PORT_NAME_LENGTH 64
#define MAX_UART_NUM    6  //最大串口个数
#define FISH_BODY_HIGHT 20
#define MAX_FILE_LEN   4096  //最大配置文件长度
#define MAX_FIFO_LEN   8192     //环形缓存长度
#define MODBUS_READ_CODE 0x03        //读取数据
#define MODBUS_WRITE_CODE 0x06       //写数据
#define MODBUS_READ_MULTI_CODE 0x0A  //批量读取数据
#define SLEEP_TIME_50_MS (50 * 1000)
#define MAX_DATA_LEN   1024
#define MAX_ITEM_NUM    10   //最大任务数
#define CAR_ADJUST_POSITION 500
#define FISH_ADJUST_POSITION 200
#define MAX_INNER_FRAME_SIZE 8192   // 内部通信最大帧长度,支持4000字节数据包
#define SUCCESS  0
#define ERROR    (-1)    

//#define RTU_DEVICE  1
//#define DRIVE_DEVICE  1
//#define CAR_DEVICE  1
//#define FISH_DEVICE 1

#define DATLA_MOTOR


typedef uint8_t uint8_t;
typedef uint16_t WORD;
typedef uint32_t DWORD;
#pragma pack(push, 1)

typedef enum _WORK_MODE 
{ 
    IDEL_MODE = 0,
    FIND_ORIGINAL_MODE,
    MEASURE_MODE,

}WORK_MODE;
extern uint8_t g_workmode;
typedef enum _FRAME_DIRECTION 
{
    UP_FRAME = 0,
    DOWN_FRAME = 1
} FRAME_DIRECTION;

typedef enum _FISH_TYPE
{
    INTELLIGENT_FISH = 1,
    TRADITION_FISH = 2,
}FISH_TYPE;
typedef struct {
    uint8_t u8SlaveAddr;
    uint8_t u8FunctionCode;
    uint16_t  u16StartAddr;
    uint16_t u16data;
    uint16_t u16CRC; 
} MODBUS_FRAME;

typedef struct {
    uint8_t u8SlaveAddr;
    uint8_t u8FunctionCode;
    uint8_t u8Datalen;
    uint8_t* u8pdata;
    uint16_t u16CRC; 
} MODBUS_RECFRAME;





typedef enum UartType
{
    COMMON_TYPE = 0,
    DTU_TYPE,
    ZIGBEE_DOWN_TYPE,
    ZIGBEE_UP_TYPE,
    DC_MOTOR_TYPE,
    ENCODER_TYPE,
    RELAY_TYPE,
    DMA_5213_TYPE,
    RELAY_DMA_TYPE,     //  继电器和开关量采集小板合并在一个端口（铅鱼盒子里面）
    SEDIMENT_TYPE,
    DEEPTH_TEMP_TYPE,
    SEDI_DEPTH_TEMP_TYPE,   //  sediment和depth_temp合在一起
    ADCP_TYPE,
    DOPPLER_TYPE,
    TOUCHSCREEN_TYPE,
    WATERLEVEL_TYPE,
    RADAR_TYPR,
    COULOMB_TYPE,   //库仑计
    RTK_TYPE,       //  RTK
    TRAITIONAL_ROTATOR_TYPE, // 传统转子
    CENTER_DEVICE,          //中心设备
    ERROR_TYPE
}UartType;



struct Uart_Param
{
	char hName[PORT_NAME_LENGTH];   //串口名称
	int Baudrate;                   //波特率
	int databits;                   //数据位
	int stopbits;                   //停止位
	int parity;                     //校验位
};

struct Uart_Info
{
    int i32fd;                          //串口句柄
    struct Uart_Param uartpara;         //串口参数
    enum UartType staticUartType;       //串口类型（实际接设备的类型）
    enum UartType uType;                //动态类型（实际未使用）
	uint8_t receiveBuffer[MAX_FILE_LEN];//接收缓存
    uint16_t recvdataLength;        //接收缓存长度
    KFIFO_ID ringfifo;              //环形缓存
    //struct ListManagerInfo taskManager;//高老师以前用的任务队列的任务管理信息,代码中不使用
};
typedef struct _Uart_data_tool
{
    TaskQueue taskQueue;            //任务队列
    CircularBuffer smoothbuffer;    //平滑数据任务滑窗
    HoltState smoothstate;
    pthread_mutex_t logic_mutex;     // 任务逻辑锁
}UART_DATA_TOOL;



typedef struct _DEVICE_LIST  //设备列表,需要设备在里面添加
{
    int DC_Motor;                                   //直流电机（水平/原共用总线）
    int DC_Motor_fish;                              //铅鱼电机独立 485（-1=与 DC_Motor 同口）
    int ZigBee_up;                                  //上行ZIGBEE
    int ZigBee_down;                                //下行ZIGBEE
    int DTU;                                        //4Gdtu模块
    int Encoder;                                    //编码器
	int Relay;                                      //继电器
    int Relay_DMA;                                  //继电器和开关量采集小板
	int DMA_5213;                                   //开关量采集小板
    int Sediment;                                   //泥沙
    int Deepth;                                     //深度
    int Sediment_Depth_Temp;                        //泥沙深度温度
    int ADCP;                                       //ADCP
    int Doppler;                                    //多普勒单点   
    int touchScreen;                                //触摸屏
    int WaterLevel;                                 //水位
    int ncs;                                        //非接触式
    int Coulomb;                                    //库仑计   
    int RTK_Device;                                 //RTK 
    int Traditional_Rotator;                        //传统转子
    int Center_Device;                              //中心设备
    struct Uart_Info UartList[MAX_UART_NUM];        //串口需要用到的信息
    int DeviceNum;                                  //设备个数
}DEVICE_LIST;

typedef struct _DEVICE_ADDR//modbus设备地址列表,增加设备在里面添加
{
	uint8_t u8Motor_Drive_car;//水平电机驱动器
	uint8_t u8Motor_Drive_fish;//垂直绞盘驱动器
	uint8_t u8Encoder_car;//水平编码器
	uint8_t u8Encoder_fish;//垂直绞盘编码器
    uint8_t u8Encoder_fish_incar;//小车内垂直编码器
	uint8_t u8Relay_2_port_power;//控制驱动器上电继电器
	uint8_t u8Relay_2_port2_break;//控制驱动器刹车继电器
	uint8_t u8Relay_8_port;//8口继电器
	uint8_t u8DMA_5213;//转子流速仪
	uint8_t u8WaterLevel;//水位计
    uint8_t u8CoulombAddr;//库仑
    uint8_t u8TouchScreenAddr;//触摸屏
    uint8_t u8SedimentAddr;//泥沙
    uint8_t u8deepth_temp;  //深度温度
    uint8_t u8Doppler;         //ADCP
    uint8_t u8Radar_Speed;  //雷达流速仪

}DEVICE_ADDR;



typedef struct _WATER_LEVEL_CONFIG
{
    float fWaterBase; //雷达水位计基值
    uint16_t u16WaterType;
    uint16_t u16waterLevelCount;
}WATER_LEVEL_CONFIG;

typedef enum WATER_TYPE
{
    WATER_TYPE_RADAR = 0, //  雷达水位计
    WATER_TYPE_PASSIVE_YILINENG = 0XA1,             // 被动亿立能
    WATER_TYPE_PASSIVE_SELF_COMPANY = 0XAA,       // 被动自营
    WATER_TYPE_PASSIVE_OTHER_COMPANY = 0xFF,  // 被动第三方


}WATER_TYPE;



typedef struct _MEASURETIME
{
    uint16_t u16Rotator;
    uint16_t u16Ncs;
    uint16_t u16Adcp;
    uint16_t u16Muds;
    uint16_t u16temperature;
    uint16_t u16VE_ADCP;
}MEASURETIME;       //测量时长


typedef struct _TYLS_FILE_CONFIG
{
    WATER_LEVEL_CONFIG stWaterLevelConfig;  // 水位计参数
    ROTATOR_CONFIG stRotatorConfig;         // 转子参数
    uint16_t u16CarAdjustLen;               // 水平车辆校准距离
    uint16_t u16FishAdjustLen;              // 垂直铅鱼校准距离
    uint16_t u16FishWeight;                 // 垂直铅鱼重量
    uint16_t u16Fish_Fit_high;              // 垂直铅鱼安装高度
    uint32_t u32CableSpan;                  // 缆道跨度
    uint32_t u32CableSag;                   // 缆道垂度
    uint16_t u16CableWeight_per_m;          // 缆绳每米重量
    uint16_t u16Main_Tower_high;            // 主塔高
    uint16_t Secondary_Towe_high;           //副塔高
    uint32_t u32CalbeLong;                  // 缆绳长度   
    uint16_t u16timeout_Intervel;           //进入待机时间
    uint8_t u8ADCP_type;                    // ADCP类型：1-灵快,2-RDI
    uint8_t u8AdcpRawMode;                  // ADCP数据发送模式：0-发送结果,1-发送原始数据     
    uint8_t u8EnableMount;                  // 是否挂载拉偏绳
    uint8_t u8EnableDownPlatform;           // 是否启用下降到平台
    uint8_t u8Fish_type;                    // 铅鱼类型：1-智能铅鱼,2-传统铅鱼
    int32_t i32CarAdjustPos;                // 车调整位置
    uint16_t u16FishAdjustPos;              // 铅鱼调整位置
    uint16_t u16MountRiseCm;                // 从拉偏位置再上升多少cm(Mount_Rise_Cm, 默认300)   
    float fFishEncoderDm;                    //垂直编码器直径
    uint16_t u16RtuTcpPort;                 // RTU<->DRIVE 直连TCP端口(RTU_TCP_PORT,缺省5002)
    uint32_t u32RtuTcpIP;                   // RTU的IP(网络序,RTU_TCP_IP,DRIVE侧连接用)
    uint8_t  u8SichuanEnable;               // 是否启用四川 AMS 操控规约(SICHUAN_ENABLE)
    uint32_t u32SichuanServerIP;            // 四川平台服务器IP(网络序,SICHUAN_SERVER_IP)
    uint16_t u16SichuanServerPort;          // 四川平台服务器端口(SICHUAN_SERVER_PORT)
    uint16_t u16SichuanRnpInterval;          // RNP主动上报间隔,单位秒(SICHUAN_RNP_INTERVAL,0=不上报)
    char     aSichuanServerHost[64];        // 四川平台域名(SICHUAN_SERVER_IP 填域名时使用,IP方式为空)
    char     aSichuanStation[16];           // 四川规约站码(SICHUAN_STATION,可含字母,如 606HF021)
    uint8_t  u8MeasureEngine;                // 测流引擎(MEASURE_ENGINE) 0=原状态机 1=简化状态机
    uint8_t  u8RtuTcpHeartbeat;              // RTU<->DRIVE 应用层心跳开关(RTU_TCP_HEARTBEAT) 1=发 0=不发
    uint8_t  u8LogLevel;                     // 日志级别(LOG_LEVEL) 0=全部 1=DEBUG+ 2=WARNING+ 3=ERROR
    uint8_t u8StationID10DigitMode;
}TYLS_FILE_CONFIG;//tyls.conf文件中参数结构体

typedef struct DI_STATUS_FLAG
{

    uint8_t u8Top_limit_flag;           //到顶限位
    uint8_t u8Top_limit_flag_drive;     //到顶限位(驱动器返回)
    uint8_t u8Fish_Emergency_flag;      //垂直紧急停止标志
    uint8_t u8Bottom_limit_flag;        //触底限位
    uint8_t u8Original_flag;            //水平原点限位
    uint8_t u8Farest_flag;              //水平最远限位
    uint8_t u8Car_Emergency_flag;       //水平紧急停止标志
    uint8_t u8UP_WaterSurface_flag;     //上水面标志
    uint8_t u8Down_WaterSurface_flag;   //下水面标志
    uint8_t u8Traditional_Bottom_limit_flag;        //传统铅鱼触底限位
    uint8_t u8OriginalFlagCount ;
}DI_STATUS_FLAG;  //采集端子状态
extern DI_STATUS_FLAG  g_stDIStatusFlag;

typedef enum _ADCP_TYPE_ENUM
{
    LINGKUAI_ADCP = 1,
    RDI_ADCP = 2
}ADCP_TYPE_ENUM;


extern float g_fCarCircumference;


#pragma pack(pop)
extern MEASURETIME g_stMeasureTime;
extern DEVICE_ADDR g_stDeviceAddr; 
extern TYLS_FILE_CONFIG  g_stTyls_config;
extern DEVICE_LIST g_stDevicelist;
extern UART_DATA_TOOL g_stUartDataTool[MAX_UART_NUM];
extern uint8_t g_aStationID[12];
extern uint8_t g_CenterStationID;
extern uint8_t g_RTUID[5];
extern pthread_mutex_t g_lock[MAX_UART_NUM];
/* 串口外置 DTU：DTU=1..N 启用；DTU=0 关闭串口，平台走板载 4G 拨号 + TCP */
extern bool g_bDtuSerialEnabled;

static inline bool IsDtuSerialEnabled(void)
{
    return g_bDtuSerialEnabled
        && g_stDevicelist.DTU >= 0
        && g_stDevicelist.DTU < MAX_UART_NUM
        && g_stDevicelist.UartList[g_stDevicelist.DTU].i32fd >= 0;
}

static inline bool IsDtuChannelReady(void)
{
    return g_stDevicelist.DTU >= 0 && g_stDevicelist.DTU < MAX_UART_NUM;
}

extern int g_EncoderTimer;
extern int g_WatchDogFd;

extern uint32_t g_u32CommansSeri;



bool GetAppDir(char* appDir);
void TrimLeft(char* pString);
void TrimRight(char* pString);
void TrimStr(char* pStr);
bool ReadConfig(void);
int OpenUart(uint8_t u8PortSeri,int baudrate);
int SetUartProperties (int32_t fd, uint32_t baudrate);//
int InitAllUart();
int InitUartTask();

int InitDevice();
int InitMeasureConfig();
void signal_handler(int sig);
void RegisterSignalHandlers(void);
void GlobalInit();
void FeedWatchDog(void *arg);
int InitWatchDog();
void* WatchdogFeedThread(void* arg);




// 互斥锁调试工具
#ifdef DEBUG_MUTEX
#define MUTEX_LOCK(mutex) do { \
    LOG(LOG_DEBUG, "Locking mutex at %s:%d", __FILE__, __LINE__); \
    int result = pthread_mutex_lock(mutex); \
    if (result != 0) { \
        LOG(LOG_ERROR, "Mutex lock failed at %s:%d: %s", __FILE__, __LINE__, strerror(result)); \
    } else { \
        LOG(LOG_DEBUG, "Mutex locked successfully at %s:%d", __FILE__, __LINE__); \
    } \
} while(0)

#define MUTEX_UNLOCK(mutex) do { \
    LOG(LOG_DEBUG, "Unlocking mutex at %s:%d", __FILE__, __LINE__); \
    int result = pthread_mutex_unlock(mutex); \
    if (result != 0) { \
        LOG(LOG_ERROR, "Mutex unlock failed at %s:%d: %s", __FILE__, __LINE__, strerror(result)); \
    } else { \
        LOG(LOG_DEBUG, "Mutex unlocked successfully at %s:%d", __FILE__, __LINE__); \
    } \
} while(0)
#else
#define MUTEX_LOCK(mutex) pthread_mutex_lock(mutex)
#define MUTEX_UNLOCK(mutex) pthread_mutex_unlock(mutex)
#endif



#endif
