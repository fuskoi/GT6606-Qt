#ifndef _WEBSERIVER_H
#define _WEBSERIVER_H

#include "Common.h"
#include "Rotator_config.h"

#define HEAD1  0X7E
#define HEAD2  0X7E
#define STX 0X02  //传输正文起始
#define SYN 0x16  //多包传输正文起始
#define ETB 0x17  //报文结束,后续有报文
#define ETX 0x03  //报文结束,后续无报文
#define ACK 0x06  //肯定确认,继续发送
#define NAK 0x15  //否定应答,反馈重发
#define ENQ 0X05  //询问
#define EOT 0X04  //传输结束,退出
#define ESC 0X1B  //传输结束,终端保持在线


#define MAX_LINE_NUM   100  		//最大测线数量
#define MAX_MODE_NUM   20   		//最大测量模式数量
#define MAX_DETAIL_NUM  128 		//最大详细结果数量
#define MAX_FILE_LEN   4096  		//最大配置文件长度
#define MAX_SUB_DEEP_NUM  128		// 最大子深度个数
#define MAX_ELEMENT_NUM  6   		//最大元素个数
#define DOWN_EXPAND_CODE 0xf1       //下行扩展功能码

#define UP_EXPAND_CODE  0Xf2		//上行扩展功能码
#define UP_SIGNATURE 	0x63		//上报特征码,固定99
#define DOWN_SIGNATURE 	0x1f		//下发特征码,固定31



#define DEEP_PARA_NUM  15					//深度参数个数（定义数组用）
#define MAX_WAITTIME   ( 1* 60 * 1000) 		//最长超时时间  1min
#define MAX_SOFTWARE_SIZE  (2*1024*1024)
#define TMP_FILE      "/xunhuan_temp"
#ifdef RTU_DEVICE

#define TARGET_FILE   "/xunhuan_rtu"
#define BACKUP_FILE   "/xunhuan_rtu_backup"
#elif defined(DRIVE_DEVICE)

#define TARGET_FILE   "/xunhuan_drive"
#define BACKUP_FILE   "/xunhuan_drive_backup"
#elif defined(FISH_DEVICE)

#define TARGET_FILE   "/xunhuan_fish"
#define BACKUP_FILE   "/xunhuan_fish_backup"
#elif defined(CAR_DEVICE)

#define TARGET_FILE   "/xunhuan_car"
#define BACKUP_FILE   "/xunhuan_car_backup"

#endif

/* ===== 远程升级方案A（RTU 缓存整包固件 + busybox httpd,目标机 wget 拉取） =====
 * RTU 把目标机(DRIVE/CAR)的完整固件缓存到 FIRMWARE_CACHE_DIR,
 * 起 busybox httpd(端口 FIRMWARE_HTTP_PORT) 后下发"拉取通知",
 * 目标机 wget http://<RTU_IP>:<端口>/<可执行名> 到 TMP_FILE 再校验替换。
 * 拉取通知包：UPDATE_SOFTWARE + u16Seri=FIRMWARE_FETCH_FLAG + u32FileSize=0 */
#define FIRMWARE_SERVER_IP   "192.168.1.232"   // RTU 局域网 IP（DRIVE/CAR 拉取固件用；DRIVE 侧配置了 RTU_TCP_IP 时以配置为准）
#define FIRMWARE_HTTP_PORT   8080              // RTU busybox httpd 端口
#define FIRMWARE_CACHE_DIR   "/firmware_cache" // RTU 固件缓存目录（httpd 根目录）
#define FIRMWARE_FETCH_FLAG  0xFFFF            // 拉取通知标记(u16Seri)



// 文件配置定义

#define RTU_CONFIG_FILE "/tyls.conf_rtu"

#define DRIVE_CONFIG_FILE "/tyls.conf_drive"

#define CAR_CONFIG_FILE "/tyls.conf_car"

#define FISH_CONFIG_FILE "/tyls.conf_fish"

#define MAX_PACKET_SIZE 8192  // 每包最大字节数

/* ===== 运行日志上报（GTE_LOG / REPORT_LOG / WEB_REPORT_GETLOG） ===== */
#define LOG_SERVE_PORT      8080          // 子设备(DRIVE/CAR)用 busybox httpd 提供 log.lg 的端口
#define LOG_FETCH_FILE      "/tmp/log_fetch.lg"   // RTU 从子设备拉取日志的临时文件
#define LOG_REPORT_PACKET_MAX    3072     // 单包日志数据上限(字节)
#define LOG_REPORT_ACK_TIMEOUT_S 10       // 每包等待 GETLOGREPORT 回执超时(秒)
#define LOG_REPORT_MAX_RETRY     3        // 每包最大发送次数

// 全局变量声明
extern uint32_t g_u32CurrentCommandSerial; // 当前命令序号



// 远程升级状态
// 远程升级状态
typedef struct {
    uint8_t u8SubDevice;
    uint32_t total_size;        // 文件总大小
    uint32_t received_size;     // 已接收大小
    uint16_t packet_sequence;   // 当前包序号
    int file_fd;                // 文件描述符
    char file_path[256];        // 文件路径
    bool is_upgrading;          // 是否正在升级
    time_t last_packet_time;    // 最后一次收到包的时间（整体超时用）
    uint32_t last_ack_seri;      // 最后一次发送响应的命令序号
    time_t last_ack_time;        // 最后一次发送响应的时间
    bool ack_sent;               // 是否有已发送的待重发响应
    uint8_t retry_count;          // 当前包的重发次数
    uint16_t last_packet_seq;     // 最后一次发送响应对应的文件包序号（用于重发ReportUpdateResult）
    /* ===== 方案A：RTU 发完"固件就绪通知"后的拉取确认状态 ===== */
    bool     fetch_pending;       // RTU: 是否在等待目标机拉取确认（目标为DRIVE/CAR/FISH时）
    uint32_t fetch_web_seri;      // RTU: 原始WEB命令序号（兜底回复WEB时使用）
    time_t   fetch_send_time;     // RTU: 通知发出时刻（拉取超时基准）
    int      fetch_inotify_fd;    // RTU: inotify实例fd（监控固件文件被拉取），无则-1
    int      fetch_inotify_wd;    // RTU: inotify watch描述符
    bool     fetch_seen;          // RTU: 是否检测到目标机已拉取固件文件
} UpgradeState;
extern  UpgradeState g_upgradeState;

// 转发升级状态结构体
typedef struct {
    bool is_upgrading;          // 是否正在转发升级
    uint32_t total_size;        // 文件总大小
    uint32_t received_size;     // 已接收大小
    uint16_t packet_sequence;   // 当前期望的包序号
    time_t last_packet_time;    // 最后一次收到包的时间
} PassbyUpgradeState;
extern PassbyUpgradeState g_passbyState;
#define EXE_MAGIC_NUM   0x7F454C46			// elf文件头魔数



#pragma pack(push, 1)

typedef enum _MOTOR_STATE 
{
	IS_ERROR_STATE = 0,		//错误状态
	IS_STOP_STATE = 1,		//停止状态
    IS_RUNNING_STATE = 2,	//运行状态
	IS_PAUSE_STATE = 3,		//暂停状态
	IS_LOW_FIXSTATE_ERROR = 4,//定位精度低
} MOTOR_STATE;				//电机状态

typedef enum _FISH_STATE
{
	ERROR_STATE = 0,//故障
	NORMAL_STATE = 1,//正常
	VOLTAGE_LOW_STATE = 2,//电压低
	TOUCH_BOTTOM_STATE = 3,//触底
	TOUCH_TOP_STATE = 4//到顶
}FISH_STATE;

typedef struct _BCD_TIME
{ 
	uint8_t u8Year;				//年
	uint8_t u8Month;			//月
	uint8_t u8Day;				//日
	uint8_t u8Hour;				//时
	uint8_t u8Minutes;			//分
	uint8_t u8Second;			//秒  
}BCD_TIME;
/**上行报文帧头结构框架*/
typedef struct _UPFrameHead
{
	uint16_t u16SOH;			//帧起始符
	uint8_t u8CentreStaID;		//中心站地址
	uint8_t aRTUID[5];			//遥测站地址
	uint16_t u16Password;		//密码
	uint8_t u8FunctionCode;		//功能码
	uint16_t u16FlagAndLen;		//报文上下行标识
	uint8_t  u8DataStart;		//报文起始符	
	uint16_t u16FrameSeri;		//帧序号
	BCD_TIME  BCD_time;			//时间
	uint8_t u8Signature;			//特征码
}UPFrameHead;   //上行报文帧头结构框架


/**下行报文帧头结构框架*/
typedef struct _DOWNFrameHead
{
	uint16_t u16SOH;			//帧起始符
	
	uint8_t aRTUID[5];			//遥测站地址
	uint8_t u8CentreStaID;		//中心站地址
	uint16_t u16Password;		//密码
	uint8_t u8FunctionCode;		//功能码   F3	设置铅鱼参数
	uint16_t u16FlagAndLen;		//报文上下行标识
	uint8_t  u8DataStart;		//报文起始符
	uint16_t u16FrameSeri;		//帧序号
	BCD_TIME  BCD_time;			//时间
	uint8_t u8Signature;			//特征码

}DOWNFrameHead;//下行报文帧头结构框架

typedef struct {
	uint8_t u8EOF;				//报文结束符
	uint16_t u16CRC;			//报文CRC校验

}DOWNFrametail;//下行报文帧尾结构框架

typedef struct {
    uint16_t Number : 12;  // 高 12 位（占用前 1.5 字节） //总包数 
    uint16_t Serier : 12;  // 低 12 位（占用后 1.5 字节） // 帧序号
} PackedInfo;		// 多包报文总包数及当前包序号信息
//自定协议服务器发送数据统一报文头,包含命令序号、命令长度、命令字、站码
typedef struct _SeriverCommandHead
{
	
	uint32_t u32CommandSeri;		//指令序号
	uint32_t u32CommandLen;			//指令长度
	uint32_t  u32Command; 			//命令字
    uint8_t   au8StationID[12];  	//站码
}SeriverCommandHead;  				//自定协议服务器发送数据统一报文头  24

typedef struct _SeriverCommandTail
{ 
	uint32_t u32CommandTail;
}SeriverCommandTail;

#define SeriverCommandtail 0xffffffff    //报文尾




/****************上行参数结构体****************/
/*上报执行结果指令*/
typedef struct _ReportResult
{
	uint32_t u32CommandSeri;	//指令序号
	uint32_t u32CommandLen;		//指令长度
	uint32_t  u32Command; 		//命令字
	uint32_t u32ExeCommmand;    //执行命令字
	uint32_t u32EceCmandSeri;	//执行指令序号
	uint8_t  au8StationID[12];  //站码
	uint8_t  u8Result;			//执行结果
	uint16_t  u16ResultDetail;	//执行结果详情(非0就报错误码)
}ReportResult;
/*上报基本状态*/
typedef struct _ReportState
{
	SeriverCommandHead stCommandHead;  	  	//自定协议服务器发送数据统一报文头  24
	uint8_t u8Mode;							//模式
	uint16_t u16RTUVol;						//RTU电压
	uint16_t u16CarVol;						//升降车电压
	uint16_t u16FishVol;					//铅鱼电压
	int32_t i32CarHoriDist;					//运行车水平位置
	int16_t i16CarVeriHight;				//运行车向下高度
	int16_t i16FishToCarhight;				//铅鱼距离运行车高度
	uint16_t u16FishInwaterDeep;			//铅鱼入水深度
	uint8_t  u8HoriCtrlState;				//水平控制状态
	uint8_t  u8VeriCtrlState;				//垂直控制状态
	uint8_t  u8FishState;					//铅鱼状态
	uint16_t u16HoriCarSpeed;				//水平小车速度
	uint16_t u16VeriUpSpeed;				//垂直提升速度
	uint32_t u32CurWaterLevel;				//当前水位
	uint16_t u16Current;					//当前电流
	uint8_t u8Soc;							//电量百分比
	uint8_t u8ChargeState;					//充电状态
	int16_t i16CableSag;					//缆道垂度
	uint8_t u8Measuretate;					//测量状态 0-未测量 1-开始测量 2-测量中	
	uint8_t u8Car_driver_state;
	uint8_t u8Fish_driver_state;
}ReportState;		//上报基本状态
extern ReportState g_stReportState;
//extern ReportState_Inner g_stReportStateInner;

typedef enum _MeasureStateEnum
{
	MEASURE_IDLE = 0,		//未测量
	MEASURE_START = 1,		//开始测量
	MEASURE_RUNNING = 2,	//测量中
}MeasureStateEnum;




/*********************************************/
typedef struct _DetailResult
{
	uint8_t u8Hour;			//小时
	uint8_t u8Minute;		//分钟
	uint8_t u8Second;		//秒
	uint32_t u32Result;		//结果

}MudsDetailResult;   //泥沙详细结果

typedef struct _ReportManuMudsBody
{
	uint32_t u32StartDistance;						//起点距
	uint8_t u8Deepth;								//深度
	uint32_t u32AvagMuds;							//平均含沙量
	uint8_t u8detailResultNum;						//详细数据数量
	MudsDetailResult atDtailResult[MAX_DETAIL_NUM];	//详细数据
}ReportManuMudsBody;


/*上报手动测沙*/
typedef struct _ReportManuMuds
{
	SeriverCommandHead stCommandHead;				//自定协议服务器发送数据统一报文头
	ReportManuMudsBody stSedimentBody;
	
}ReportManuMuds;									/*上报手动测沙*/

/*********************************************/

/*********************************************/
typedef struct _ReportManuRotatorBody
{
	uint32_t u32StartDistance;		//起点距
	uint8_t  u8Deepth;				//深度
	uint16_t u16Speed;				//流速
	uint8_t u8Duration;				//时长
	uint16_t u16SignalNum;			//信号数
	
}ReportManuRotatorBody; 			//手动转子结果

typedef struct _ReportManuRotatorSpeed
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	ReportManuRotatorBody stResultBody;	//手动转子结果
}ReportManuRotatorSpeed;				//上报手动转子流速仪测流结果
/*********************************************/


/*********************************************/
typedef struct _ReportManuNoTouchSpeedBody
{ 
	uint32_t u32StartDistance;			//起点距
	uint16_t u16Speed;					//流速
	uint8_t u8SignalForce;				//信号强度
	uint16_t u16Angle;					//角度
}ReportManuNoTouchSpeedBody;

typedef struct _ReportManuNoTouchSpeed
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	ReportManuNoTouchSpeedBody stNCSBody;
}ReportManuNoTouchSpeed;				//上报手动非接触流速测流
/*********************************************/



/*********************************************/

typedef struct _ReportManuDopplerBody
{ 
	uint32_t u32StartDistance;			//起点距
	uint16_t u16Speed;					//流速
	uint8_t  u8Deepth;					//深度
}ReportManuDopplerBody;
typedef struct _ReportManuADCPSpeed
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	ReportManuDopplerBody stResultBody;	
}ReportManuADCPSpeed;					//上报手动单波束流速
/*********************************************/

/*********************************************/
typedef struct _ReportVE_ADCPSpeedBody
{ 
	uint32_t u32StartDistance;			//起点距
	uint16_t u16Speed;					//流速
}ReportVE_ADCPSpeedBody;
typedef struct _ReportveADCPSpeed
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	ReportVE_ADCPSpeedBody stResultBody;
}ReportveADCPSpeed;						//上报走航ADCP流速
/*********************************************/

/*********************************************/
typedef struct _ReportCarconig
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint8_t u8SubDevice;				//子设备编号
	uint16_t u16FileLen;				//文件长度
	uint8_t *fileBuffer;				//文件内容	
}ReportCarconig,ReportRTUConig,ReportDriveConig,ReportFishconig;						//上报子设备本地配置参数
/*********************************************/

/*********************************************/
//  typedef struct _ReportFishconig
// {
// 	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
// 	uint16_t u16FileLen;				//文件长度
// 	uint8_t fileBuffer[MAX_FILE_LEN];	//文件内容	
// }ReportFishconig;						//上报铅鱼本地配置文件
/*********************************************/


/*********************************************/
typedef struct _ReportMesureSeri
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint16_t u16SectionSeri;			//断面序号
	uint16_t u16SpeedSeri;				//测流序号
}ReportMesureSeri;						//上报测流和断面序号
/*********************************************/


/*********************************************/
typedef struct _HEX_DATETIME
{ 
	uint8_t u8Year;						//年
	uint8_t u8Month;					//月
	uint8_t u8Day;						//日
	uint8_t u8Hour;						//时
	uint8_t u8Minutes;					//分
	uint8_t u8Second;					//秒

}HEX_DATETIME;//十六进制时间结构体
/*********************************************/


/*********************************************/
typedef struct _NotouchSpeedData
{
	uint32_t u32StartDistance;			//起点距
	uint32_t u32WaterLevel;				//水位
	HEX_DATETIME   stHexTime;			//时间
	uint16_t u16Speed;					//流速
	uint8_t u8SingalForce;				//信号强度
	uint16_t u16Angle;					//角度
	uint8_t u8CV;						//系数
	
}NotouchSpeedData;//自动非接触测流测线数据

typedef struct _ReportAutoNoTouchSpeed
{
	SeriverCommandHead stCommandHead;			//自定协议服务器发送数据统一报文头
	uint16_t u16SectionSeri;					//断面序号
	uint16_t u16SpeedSeri;						//测流序号
	uint8_t u8LineNum;							//测线数量
	NotouchSpeedData stSpeedData[MAX_LINE_NUM];	//测流数据
}ReportAutoNoTouchSpeed;						//上报自动非接触测流数据
/*********************************************/


/*********************************************/
typedef struct _AutoMudsData
{
	uint32_t u32StartDistance;					//起点距
	uint32_t U32WaterLevel;						//水位
	HEX_DATETIME   stHexTime;					//时间
	uint8_t u8Depth;
	uint32_t u32AvgMuds;						//平均含沙量
	uint8_t u8SubDeepNum;						//子深度数量
	uint32_t SubDeepMuds[MAX_SUB_DEEP_NUM];		//子深度测量数据
	uint8_t u8detailResultNum;						//详细数据数量
	MudsDetailResult atDtailResult[MAX_DETAIL_NUM];	//详细数据		
}AutoMudsData;//测线含沙量信息

typedef struct _ReportAutoMuds
{
	SeriverCommandHead stCommandHead;			//自定协议服务器发送数据统一报文头
    AutoMudsData stMudsData[MAX_LINE_NUM];		//测线测量数据
}ReportAutoMuds;//上报自动测沙数据
/*********************************************/


/*********************************************/
typedef struct _AutoADCPData
{
	uint32_t u32StartDistance;				//起点距
	uint32_t U32WaterLevel;					//水位
	HEX_DATETIME   stHexTime;				//时间
	uint16_t u16Speed;						//流速
	uint8_t u8SignalFroce;					//信号强度
	uint8_t u8CV;							//系数
	uint8_t u8Depth	;						//深度
}AutoADCPData;								//ADCP自动测流相关数据





typedef struct _ReportAtuoADCP
{
	SeriverCommandHead stCommandHead;			//自定协议服务器发送数据统一报文头
	uint16_t u16SectionSeri;					//断面序号
	uint16_t u16SpeedSeri;						//测流序号
	uint8_t u8LineNum;							//测线数量
	AutoADCPData stAutoADCPData[MAX_LINE_NUM];	//单波束ADCP自动流量数据
}ReportAtuoADCP;								//上报单波束ADCP自动流量
/*********************************************/


/*********************************************/

typedef struct _AutoRotatorData
{
	uint32_t u32StartDistance;					//起点距
	uint32_t U32WaterLevel;						//水位
	HEX_DATETIME   stHexTime;					//时间
	uint16_t u16Speed;							//流速
	uint8_t u8Duration;							//历时
	uint16_t u16SignalNum;						//信号数
	uint8_t u8Deepth;							//深度
}AutoRotatorData;								//转子自动流量数据

typedef struct _ReportAutoRotatorSpeed
{
	SeriverCommandHead stCommandHead;			//自定协议服务器发送数据统一报文头	
	uint16_t u16SectionSeri;					//断面序号
	uint16_t u16SpeedSeri;						//测流序号
	uint8_t u8LineNum;							//测线数量
	AutoRotatorData stRotatorData[MAX_LINE_NUM];//转子自动流量数据
}ReportAutoRotatorSpeed;//上报转子自动流量
/*********************************************/


/*********************************************/
typedef struct _CurrMudsData
{
	uint8_t u8Hour;							//时
	uint8_t u8Minteus;						//分
	uint8_t u8Seconds;						//秒
	uint32_t u32Muds;						//即时泥沙量
}CurrMudsData;								//即时泥沙数据
typedef struct _ReportCurrMuds
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头	
	uint16_t CurrDataNum;					//实时泥沙数据数量
	CurrMudsData stMudsData[MAX_LINE_NUM];	//实时泥沙数据
}ReportCurrMuds;							//上报即时泥沙数据
/*********************************************/


/*********************************************/

typedef struct _ReportSensorError
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint32_t u32factorType;					//要素类型
	uint16_t u16ErrorCode;					//错误代码
}ReportSensorError;							//上报传感器出错
/*********************************************/

/*********************************************/
typedef struct _ADCP_DATA_DETAIL
{
	uint32_t u32StartDistance;				//起点距
	uint16_t u16Deepth;						//深度
	uint16_t u16Speed;						//流速	

}ADCP_DATA_DETAIL;							//测线ADCP数据结构体
typedef struct _Report_ADCP_DATA
{
	SeriverCommandHead stCommandHead;
	uint8_t u8HeadFLag;
	uint16_t u16DataNum;
	ADCP_DATA_DETAIL stADCPData[];

}Report_ADCP_DATA;							//上报ADCP数据结构体
/*********************************************/


/*********************************************/
typedef struct _ReportManuSpeedLevel
{
	uint8_t u8SpeedLevel;
}ReportManuSpeedLevel;						//上报手动模式速度等级
/*********************************************/


/*********************************************/
typedef struct _ReportLog
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint8_t u8SubdeviceType;				//日志来源子设备类型 1-rtu 2-drive 3-car
	uint8_t u8LogLevel;						//日志等级
	uint32_t u32FileLen;					///日志文件总长度
	uint16_t u16TotalPacketCount;			///总包数
	uint16_t u16packetSeri;					///当前包序号(从1开始,服务器GETLOGREPORT按此回执)
	uint8_t *pFileData;						//单包数据不超过 LOG_REPORT_PACKET_MAX 字节
}ReportLog;									//上报运行日志

/* 获取设备日志(GTE_LOG)：命令头(24) + 子设备类型 + 日志等级 = 26字节 */
typedef struct _GETDEVICELOG
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint8_t u8SubdeviceType;  				//子设备类型 1-rtu 2-drive 3-car
	uint8_t u8LogLevel;						//日志等级
}GETDEVICELOG;

/* 日志上报回执(WEB_REPORT_GETLOG)：命令头(24) + 子设备类型 + 日志等级 + 包序号 = 28字节 */
typedef struct _GETLOGREPORT
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint32_t u32ReportCommand;				//回复命令字
	uint8_t u8SubdeviceType;  				//日志来源子设备类型
	uint8_t u8LogLevel;						//日志等级
	uint16_t PacketSeri;					//包序号(对应ReportLog的u16packetSeri)
}GETLOGREPORT;

/* 运行日志上报任务参数（ReportLogFileEx / FetchRemoteLogTask 共用） */
typedef struct _GetLogTaskParam
{
	uint8_t u8SubdeviceType;				//日志来源设备 SD_RTU_ID/SD_DRIVE_ID/SD_CAR_ID
	uint8_t u8LogLevel;						//日志等级(透传)
	char    filePath[256];					//待上报的日志文件（本机log.lg 或 拉取到的临时文件）
}GetLogTaskParam;
/*********************************************/


/*********************************************/
typedef struct _ReportAUTOSedimentValueBody
{
	uint32_t u32StartDistance;				//起点距
	uint32_t u32WaterLevel;
	HEX_DATETIME stStartTime;				//开始时间
	uint8_t u8Deepth;
	uint32_t u32AverSedimentValue;				//平均含沙量
	uint8_t u8SubDeepthNum;					//子深度数量
	uint32_t SubDeepMuds[MAX_SUB_DEEP_NUM];	//子深度含沙量
}ReportAUTOSedimentValueBody;
typedef struct _ReportAUTOSedimentValue
{
	SeriverCommandHead stCommandHead;
	uint8_t u8ValueNum;						//结果数量
	ReportAUTOSedimentValueBody stSedimentValue[MAX_LINE_NUM];
}ReportAUTOSedimentValue;					//上报自动测沙数据(带层数)

/*********************************************/

/*********************************************/
typedef struct _ReportAUTODopplerValueBody
{
	uint32_t u32StartDistance;				//起点距
	uint32_t u32WaterLevel;
	HEX_DATETIME stStartTime;				//开始时间
	uint16_t u16Speed;						//流速
	uint8_t u8SignalItensity;				//信号强度
	uint8_t u8CV;							//系数
	uint8_t u8deepth;						//深度
}ReportAUTODopplerValueBody;
typedef struct _ReportAUTODopplerValue
{
	SeriverCommandHead stCommandHead;
	uint16_t u16SecitionSeri;				//断面序号
	uint16_t u16MeasureSeri;				//测流序号
	uint8_t u8ValueNum;						//结果数量
	ReportAUTODopplerValueBody stSedimentValue[MAX_LINE_NUM];
}ReportAUTODopplerValue;					//上报单波束ADCP自动流量（带层数）

/*********************************************/


typedef struct _ReportAUTORotatorValueBody
{
	
	uint32_t u32StartDistance;				//起点距
	uint32_t u32WaterLevel;
	HEX_DATETIME stStartTime;				//开始时间
	uint16_t u16Speed;						//流速
	uint8_t u8duration;						//历时
	uint16_t u16SignalNum;					//信号数
	uint8_t u8deepth;						//深度
}ReportAUTORotatorValueBody;
typedef struct _ReportAUTORotatorValue
{
	SeriverCommandHead stCommandHead;
	uint16_t u16SecitionSeri;				//断面序号
	uint16_t u16MeasureSeri;				//测流序号
	uint8_t u8ValueNum;						//结果数量
	ReportAUTORotatorValueBody stSedimentValue[MAX_LINE_NUM];
}ReportAUTORotatorValue;					//上报转子自动流量（带层数）

/*********************************************/

typedef struct {
    SeriverCommandHead stCommandHead;  // 命令头
    uint8_t u8SubDevice;               // 子设备类型
    uint16_t u16FileLen;               // 配置文件长度
    uint8_t u8pFileData[];             // 配置文件内容（柔性数组）
} ReportSubDeviceConfig;


/*********************************************/
typedef struct _ReportFishWaterStatus_Inner
{
	uint8_t u8Up_surface_status;			//上水面状态
	uint8_t u8Down_surface_status;			//下水面状态
}ReportFishWaterStatus_Inner;				//上下铅鱼水面状态
/*********************************************/


/*********************************************/
typedef struct _ReportFishLimitStatus_Inner
{

	uint8_t u8Top_limit_status;				//上限位状态
	uint8_t u8Bottom_limit_status;			//下限位状态
}ReportFishLimitStatus_Inner;				//上报铅鱼上下限位状态
/*********************************************/

/*********************************************/
typedef struct _ReportState_Inner
{
	
	SeriverCommandHead stCommandHead;  	  	//自定协议服务器发送数据统一报文头  24
	uint8_t u8Mode;							//模式
	uint16_t u16RTUVol;						//RTU电压
	uint16_t u16CarVol;						//升降车电压
	uint16_t u16FishVol;					//铅鱼电压
	int32_t i32CarHoriDist;					//运行车水平位置
	uint16_t i16CarVeriHight;				//运行车向下高度
	uint16_t i16FishToCarhight;				//铅鱼距离运行车高度
	uint16_t u16FishInwaterDeep;			//铅鱼入水深度
	uint8_t  u8HoriCtrlState;				//水平控制状态
	uint8_t  u8VeriCtrlState;				//垂直控制状态
	uint8_t  u8FishState;					//铅鱼状态
	uint16_t u16HoriCarSpeed;				//水平小车速度
	uint16_t u16VeriUpSpeed;				//垂直提升速度
	uint32_t u32CurWaterLevel;				//当前水位
	uint16_t u16Current;					//当前电流
	uint8_t u8Soc;							//电量百分比
	uint8_t u8ChargeState;					//充电状态
	ReportFishWaterStatus_Inner stFishWaterStatus;	// 上下铅鱼水面状态
	ReportFishLimitStatus_Inner stFishLimitStatus;	// 上限位状态
}ReportState_Inner;		//上报基本状态(内部)
/*********************************************/

typedef struct _ReportSubDeviceConfigbody_inner
{
	uint8_t u8SubDevice;               // 子设备类型
    uint16_t u16FileLen;               // 配置文件长度
	uint16_t u16CurrentFrameDataLen;	// 当前帧数据长度
	uint16_t u16TotalFrameCount;		// 总帧数
	uint16_t u16CurrentFrameSeri;		// 当前帧序列号
    
}ReportSubDeviceConfigbody_inner,SetSubDeviceConfig_body_Inner;


typedef struct _ReportSubDeviceConfig_Inner
{
	SeriverCommandHead stCommandHead;  // 命令头
	ReportSubDeviceConfigbody_inner stConfigBody;
    uint8_t *u8pFileData;             // 配置文件内容

}ReportSubDeviceConfig_Inner,SetSubDeviceConfig_Inner;



typedef struct UP_COMMAND_GROUP
{
	ReportState_Inner stReStatus;
	ReportFishLimitStatus_Inner stFishLimitStatus;
	ReportFishWaterStatus_Inner stFishWaterStatus;
	ReportAUTORotatorValue stAutoRotatorValue;
	ReportAUTODopplerValue stAutoDopplerValue;
	ReportAUTOSedimentValue stAutoSedimentValue;
	ReportLog stLog;
	ReportManuSpeedLevel stManuSpeedLevel;
	Report_ADCP_DATA stADCPData;
	ReportSensorError stSensorError;
	ReportCurrMuds stCurrMuds;
	ReportAutoRotatorSpeed stAutoRotatorSpeed;
	ReportAtuoADCP stAutoADCP;
	ReportAutoMuds stAutoMuds;
	ReportAutoNoTouchSpeed stAutoNoTouchSpeed;
	ReportMesureSeri stMesureSeri;
	ReportFishconig stFishconig;
	ReportCarconig	stCarconig;
	ReportveADCPSpeed stveADCPSpeed;
	ReportManuADCPSpeed stManuADCPSpeed;
	ReportManuNoTouchSpeed stManuNoTouchSpeed;
	ReportManuRotatorSpeed stManuRotatorSpeed;
	ReportManuMuds stManuMuds;
	ReportState stBasicState;
	ReportResult stExeResult;

}UP_COMMAND_GROUP;			//上行命令组
extern UP_COMMAND_GROUP g_stUpCommandGroup;  //上行命令组全局变量集合


/******************下行参数结构体******************/

/*********************************************/
typedef struct _DOPPLER_DEPTH_CONFIG
{ 
	uint8_t u8Depth;	//深度
	uint8_t u8SpeedCV;	//系数
} DOPPLER_DEPTH_CONFIG;

typedef struct _MeasureLine
{
	int32_t i32StartDistance;				//起点距
	uint32_t u32MeaElement; 				//测量要素
	uint8_t  u8NoTouchSpeedCV;				//非接触式测流系数
	uint32_t u32RotatorDeepth;				//转子测流深度
	DOPPLER_DEPTH_CONFIG astADCPDeepth[4] ;	//单波束ADCP测流深度
	uint32_t u32MudDeepth;					//泥沙深度
	uint8_t u8WaterTempraDeepth;			//水温深度
	uint32_t u32StartCV;					//起始系数
	uint32_t u32EndCV;						//终点系数
	uint32_t au32Reserved[3];				//预留参数1-3
}MeasureLine;								/*每个测线测量要素结构体*/

typedef struct _MeasureModeHead
{	
	uint32_t u32StartWaterlevel;			//起点水位
	uint32_t u32EndWaterlevel;				//结束水位
	uint8_t u8LevelChange;					//变幅测
	uint16_t au16AutoMeaTime[24]; 			//自动测时间
	uint16_t u16LineNum;					//测线数量
}MeasureModeHead;							//自动测量参数测量模式头部信息

typedef struct  _MeasureMode
{
	MeasureModeHead stMeaModeHead;			//测量模式头部信心
	MeasureLine stLine[MAX_LINE_NUM];		// 每个测线的要素
	
	
}MeasureMode;								/*每个测量模式定义结构体*/

typedef struct _AutoMeaHead
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint16_t  u16ParaSeri;					//自动运行参数序列号
	uint8_t  u8ModeNum;						//模式数量

}AutoMeaHead;								//自动测量参数帧头部信息

typedef struct _AutoMeasure
{
	AutoMeaHead  stAutoMeaHead;				//自动测量参数报头信息
	MeasureMode  stMode[MAX_MODE_NUM];		//模式信息
	   
}AutoMeasure;/*自动测量参数定义结构体*/	
/*********************************************/


/*********************************************/
typedef struct _ResultPara
{
	uint32_t u32StartDistance;				//起点距
	uint32_t u32MeaElement; 				//测量要素
	uint32_t u32RiverBedElevation;			//河底高程
	uint16_t u16LineSeri;					//测线序号
	uint8_t u8Deepth;						//深度
	HEX_DATETIME   stHexTime;				//时间
	uint32_t u32PrevSignalNum;				//上一帧信号数
}*RESULTPARA;
/*********************************************/



/*********************************************/

typedef struct _SectionPara
{
	uint32_t u32StartDestence;			//起点距
	uint32_t u32RiverBedElevation;		//河底高程	
}SectionPara;							/*断面参数*/

typedef struct _SetSection
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint16_t  u16SectionSeri;			//断面序号
	uint16_t  u16SectionNum;			//断面数量
	SectionPara stSection[MAX_LINE_NUM];//断面参数	
}SetSection;							/*设置断面*/
/*********************************************/
typedef struct _SectionPara_new
{
	int32_t u32StartDestence;			//起点距
	int32_t i32CableLength;				//缆长
	int32_t u32RiverBedElevation;		//河底高程	
}SectionPara_new;							/*断面参数*/

typedef struct _SetSection_new
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint16_t  u16SectionSeri;			//断面序号
	uint16_t  u16SectionNum;			//断面数量
	SectionPara_new stSection[MAX_LINE_NUM];//断面参数	
}SetSection_new;							/*设置断面(增加了缆道对应起点距)*/

/*********************************************/
typedef struct  _SetCableWayBody
{
	uint32_t  u32CableHight;			//缆车高度
    uint32_t  u32MaxDistance;			//最远距离
    uint32_t  u32PullForce;				//保证拉力
	uint16_t  u16HoriWheelDm;			//水平轮直径
	uint16_t  u16HoriEncoderDm;			//水平编码器直径
	uint16_t  u16HoriSpeed;				//水平运动速度
	uint16_t  u16VeriWheelDm;			//升降轮直径
	uint16_t  u16VeriEncoderDm;			//升降编码器直径
	uint16_t  u16VeriSpeed;				//垂直运动速度
	uint16_t  u16HoriLowestVol;			//水平运动最低电压
	uint16_t  u16VeriLowestVol;			//垂直运动最低电压
	uint16_t  u16PlatToCableHight; 		// 平台距离主缆高度
	int16_t  i16StartPointDes;			//坐标起点距离
}SetCableWayBody;						//缆道参数结构体

typedef struct _SetCableway
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
    SetCableWayBody stSetCablewayBody;	//缆道参数
	
}SetCableway;							/*设置缆道参数*/
/*********************************************/


/*********************************************/
typedef struct _AddMeasureCtrl
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint32_t u32WaterLevel;					//水位
    uint8_t u8SpeedCtrl;					//测流控制
}AddMeasureCtrl;							//加测控制
/*********************************************/


/*********************************************/
typedef struct _SwitchMode
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint8_t   u8Mode;						//模式
}SwitchMode;//切换控制模式
/*********************************************/


/*********************************************/
typedef struct _Restart
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint8_t   u8Device;						//设备
}Restart;//重启设备
/*********************************************/


/*********************************************/
typedef struct _FishBack
{
    SeriverCommandHead stCommandHead;//自定协议服务器发送数据统一报文头
 	//uint32_t  u32Command; //命令字
    //uint8_t   au8StationID[12];  //站码
}FishBack;//收起铅鱼
/*********************************************/


/*********************************************/
typedef struct _CarBack
{
    SeriverCommandHead stCommandHead;//自定协议服务器发送数据统一报文头
 	//uint32_t  u32Command; //命令字
    //uint8_t   au8StationID[12];  //站码
}CarBack;//召回小车
/*********************************************/


/*********************************************/
typedef struct _SendWaterLevel_INNER
{
    SeriverCommandHead stCommandHead;//自定协议服务器发送数据统一报文头
 	uint32_t u32waterLevel; //命令字
    //uint8_t   au8StationID[12];  //站码
}SendWaterLevel_INNER;//召回小车
/*********************************************/



/*********************************************/

typedef struct _CarMove
{
    SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
    int32_t i32StartDistence;			//起点距
}CarMove;//运行车水平运动
/*********************************************/


/*********************************************/

typedef struct _FishMove
{
    SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
    uint16_t u16FishPos;				//铅鱼位置
}FishMove;//铅鱼垂直运动
/*********************************************/

typedef struct _SETCARCONFIG
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint16_t u16FileLen;				//文件长度
	uint8_t * u8pFileData;				//文件数据

}SETCARCONFIG,SETFISHCONFIG;

/*********************************************/
typedef struct _GETSUBDEVICECONFIG
{
	SeriverCommandHead stCommandHead;	//自定协议服务器发送数据统一报文头
	uint8_t u8SubDevice;
}GETSUBDEVICECONFIG;						//获取子设备配置文件
/*********************************************/



/*********************************************/
typedef struct _TouchGround
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	//uint32_t  u32Command; 				//命令字
    //uint8_t   au8StationID[12];  			//站码
}TouchGround;//触底
/*********************************************/


/*********************************************/
typedef struct _RotatorManuMeasuare
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint32_t u32StartDistence;				//起点距
	uint8_t u8Deepth;						//深度
    
}RotatorManuMeaStart,RotatorManuMeaStop;	//转子手动测量开始/停止
/*********************************************/

/*********************************************/
typedef struct _SetManuSpeed
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint8_t   u8SpeedGrade;					//速度级
}SetManuSpeed;								//设置手动模式速度等级
/*********************************************/


typedef struct _Goto_Mount_pos
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	int32_t i32CarAimPos;					//水平目标位置
	uint16_t u16FishAimPos;					//垂直目标位置
}Goto_Mount_pos;							//跳转到拉偏位置



/*********************************************/
typedef struct _UpdateSoftwareHead
{
	uint16_t u16Seri;							//序号
	uint32_t u32FileSize;						//文件大小
}UpdateSoftwareHead;

extern UpdateSoftwareHead g_stUpdateSoftwareHead;// 升级文件头
typedef struct _UpdateSoftware
{
	SeriverCommandHead stCommandHead;
	uint8_t u8SubDevice;						//子设备
	UpdateSoftwareHead stUpdateSoftwareHead;	//升级文件头
	uint8_t *fileData;							//升级文件数据
}UpdateSoftware;  								//软件升级
/*********************************************/






/*********************************************/
typedef struct _FinalResutlBddy
{
	uint16_t u16Element;						//元素
    uint32_t u32WaterFlow;						//流量
	uint32_t u32AvagerSpeed;					//平均速度
	uint32_t u32Area;							//面积
}FinalResutlBddy;  								//最终结果数据
typedef struct _FinalResutl
{
	SeriverCommandHead stCommandHead;			//自定协议服务器发送数据统一报文头
	FinalResutlBddy stFinalResultBdoy;			//最终结果数据

}FinalResutl;									//下发最终结果
/*********************************************/

typedef struct _REQUESTMEASUREMENTDATA_INNER
{
	SeriverCommandHead stCommandHead;
	uint32_t u32Element;
	uint64_t u64StartTime;
	uint64_t u64EndTime;
    
}REQUESTMEASUREMENTDATA_INNER;	//	请求测量数据

typedef struct _SENSORSTARTRTOPCMD_INNER
{
	SeriverCommandHead stCommandHead;
	uint32_t u32Element;
	uint8_t u8Signal;
}SENSORSTARTSTOPCMD_INNER;	// 传感器启动停止




/*********************************************/

//转子参数结构体
extern ROTATOR_CONFIG g_stRotatorConfig;
/*********************************************/

/*********************************************/
typedef enum _ActionType
{	//0x01 暂停 0x02 继续  0x03 停止
	PAUSE_ACTION = 0x01,
	CONTINUE_ACTION = 0x02,
	STOP_ACTION = 0x03
}ActionType;
typedef	struct _Pause_continue
{
	uint8_t u8ActionType;						//动作类型
}Pause_continue;								//暂停、继续、停止
/*********************************************/


/*********************************************/
typedef struct _RemeasureDetail
{
	uint32_t u32StartDestence;				//起点距
	uint32_t u32Element;					//元素
}RemeasureDetail;
typedef struct _Remeasure
{ 
	uint16_t u16LineNum;					//测量数量
	RemeasureDetail stRemeasureDetail[MAX_DETAIL_NUM];
}Remeasure;									//重测单条参数
/*********************************************/

// 设置子设备本地配置文件命令结构
typedef struct {
    SeriverCommandHead stCommandHead;  // 命令头
    uint8_t u8SubDevice;               // 子设备类型
    uint16_t u16FileLen;               // 配置文件长度
    uint8_t u8pFileData[];             // 配置文件内容（柔性数组）
} SetSubDeviceConfig;


typedef struct _SEARCH_LIGHT_CMD
{
	SeriverCommandHead stCommandHead;
	uint8_t u8LightState;
}SEARCH_LIGHT_CMD;						//探照灯控制

typedef struct _WARNING_SPEEKER_CMD
{
	SeriverCommandHead stCommandHead;
	uint8_t u8SpeakerState;
	uint8_t U8SpeekerPort;
	
}WARNING_SPEAKER_CMD;					//报警喇叭控制

typedef struct _SEND_ORIGINAL_LIMIT_CMD
{ 
	uint8_t u8OriginalLimitState;
}SEND_ORIGINAL_LIMIT_CMD;



/*********************************************/
typedef enum _Start_stop_signal_type
{	
	PAUSE_SIGNAL = 1,		//暂停
	RESUME_SIGNAL,		    //恢复
	STOP_SIGNAL,		 	//停止
	START_SIGNAL ,			//开始
	NO_SIGNAL				//无信号
}Start_stop_signal_type;	

// 修改结构体定义,使用指针
typedef struct _Element_Param {
    uint32_t u32ElementType;      // 要素类型
    uint8_t u8StartStopSignal;    // 启动停止信号 (1-启动, 2-停止)
    uint8_t startTime[6];         // 开始时间 (BCD时间,6字节)
    uint8_t endTime[6];           // 结束时间 (BCD时间,6字节)
    uint16_t u16MeasureTime;      // 测量时长 (秒)
} Element_Param;

typedef struct _Start_stop_signal_inner {
    uint32_t u32StartDistence;    // 起点距 (cm)
    uint8_t u8Deepth;             // 深度 (0.1m)
    uint32_t u32Element;          // 要素位掩码
    uint16_t u16ElementCount;     // 要素数量
    uint8_t u8Start_stop_signal;  // 启动、停止信号
	uint32_t u32WaterLevel;			//水位
    Element_Param * params;       // 每个要素的参数指针
} Start_stop_signal_inner;
/*********************************************/

typedef struct { 
	uint32_t u32Element;          // 要素位掩码
    uint8_t u8Start_stop_signal;  // 启动、停止信号
} Start_stop_Sensor_Signal;	// 传感器启动、停止信号



/*********************************************/
typedef struct _Receive_Response_inner		//	接收应答,上下行都用同样的指令结构,通过命令字区分
{ 
	uint8_t u8Source;						//源站
	uint8_t u8Dest;							//目标站
	uint32_t u32RecCommand;					//接收命令
	uint16_t u16RecSeri;					//接收序号
	uint32_t u32Element;					//元素	
	uint8_t u8Result;       				// 0=校验成功,非0=失败
	
}Receive_Response_inner;					//接收应答(内部通信)
/*********************************************/




typedef struct _Traditional_Rotator_data
{
	SeriverCommandHead stCommandHead;
	uint8_t u8Surface_status;		//水面状态
	uint8_t u8Bottom_status;		//触底状态
	uint32_t u32Rotator_value;		//转子值
}Traditional_Rotator_data;



/*********************************************/
typedef struct _Traditional_Rotator_GetValue
{
    SeriverCommandHead stCommandHead;//自定协议服务器发送数据统一报文头

}Traditional_Rotator_GetValue;//传统转子获取值
/*********************************************/

/*重置传统转子*/
typedef struct _Traditional_Rotator_reset
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
}Traditional_Rotator_reset;	


typedef struct _RadarData
{
	SeriverCommandHead stCommandHead;
	float fSpeed;					//速度
	float fangle;					//角度
	float fSignalIntensity;			//信号强度
}RadarData;


/*********************************************/
//接收数据回复标志
typedef struct _ReceiveDataACK
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint32_t u8DataType;
}ReceiveDataACK_Inner;
//请求发送最终数据标志
typedef struct _AskFinalData_Inner
{
	SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
	uint32_t u32ElementType;
}AskFinalData_Inner;

/*********************************************/

typedef struct _SetDriverPower
{
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
    uint8_t   driverState;						//驱动状态
}SetDriverPower;//驱动电源控制
/*********************************************/
/**
 * @brief VEADCP文件数据任务参数结构体
 */
typedef struct {
    SeriverCommandHead stCommandHead;		//自定协议服务器发送数据统一报文头
} VEADCPFileTaskParam;


/*********************************************/
typedef struct _CommandProcParam
{   
    uint8_t *pData;								//需要处理的数据
    uint16_t u16datalen;						//需要处理的数据长度
    uint8_t u8ActionType;						//动作类型
    uint32_t u32CommandSeri;					//原始下行命令序号（异步任务回执时使用,如升级拉取通知）
} CommandProcParam, *pCommandProcParam_t;		//命令处理参数结构体
/*********************************************/


typedef enum _FRAME_TYPE
{
	SIGNEL_FRAME_START = 0X02,
	SIGNEL_FRAME_END = 0X03,
	MULTI_FRAME_START = 0X04,
	MULTI_FRAME_END = 0X05, 
}FRAME_TYPE;


#define MAX_SINGLE_FRAME_SIZE 512
/*********************************************/
typedef struct _INNER_COMMUNICATION_HEAD
{
	uint16_t  u16Head;   				//帧头
	uint8_t   u8Source;					//源设备ID
	uint8_t   u8Dest;					//目标设备ID
	uint16_t  u16DataLen;				//数据长度
	BCD_TIME stBcdTime;
}INNER_COMMUNICATION_HEAD;

typedef struct _INNER_COMMUNICATION_TAIL
{
	uint16_t u16CRC;					//CRC校验,只是pData部分的CRC校验
	uint16_t u16tail;					//帧尾
}INNER_COMMUNICATION_TAIL;

typedef struct _INNER_CONMUNICATION
{
	INNER_COMMUNICATION_HEAD stInnerHead;//帧头
	//SeriverCommandHead stSeiverHead;		//自定协议服务器发送数据统一报文头
	uint8_t * pData;					//数据
	INNER_COMMUNICATION_TAIL stInnerTail;  //帧尾
}INNER_CONMUNICATION;					//主机之间进行通信的协议
/*********************************************/

typedef struct _ReportUpdateResult
{
	SeriverCommandHead stCommandHead;	// 命令头
	uint8_t u8SubdeviceType;			// 子设备类型
	uint8_t u8UpdateState;				// 更新结果	
	uint16_t u16ReceivedFileSeri;		//接收到的文件序列号
}ReportUpdateResult;

typedef struct _DOWN_COMMAND_GROUP
{ 
	AutoMeasure stAutoMeasure;
	SetSection stSetSection;
	SetCableway stSetCableway;
	AddMeasureCtrl stAddMeasureCtrl;
	SwitchMode	stSwitchMode;
	Restart stRestart;
	FishBack stFishBack;
	CarBack stCarBack;
	CarMove stCarMove;
	FishMove stFishMove;
	TouchGround stTouchGround;
	RotatorManuMeaStart stRotatorManuMeaStart;
	RotatorManuMeaStop stRotatorManuMeaStop;
	SetManuSpeed stSetManuSpeed;
	UpdateSoftware 	stUpdateSoftware;
	FinalResutl stFinalResutl;
	ROTATOR_CONFIG stRotatorConfig;
	Pause_continue stPause_continue;
	Remeasure stRemeasure;
	Start_stop_signal_inner  stStart_stop_signal_inner;
	Receive_Response_inner stReceive_Response_inner;



}DOWN_COMMAND_GROUP;				//下行命令集合

extern DOWN_COMMAND_GROUP g_stDownCommandGroup;







/*********************************************/
typedef enum _SOURCE_DEST_ID
{
	SD_WEB_ID = 0x00,					//WEB ID
	SD_RTU_ID = 0x01,		 			//RTU 主机ID
	SD_DRIVE_ID = 0x02,					//驱动控制主机ID
	SD_CAR_ID = 0x03,					//车内主机ID
	SD_FISH_ID = 0x04					//铅鱼主机ID
}SOURCE_DEST_ID;						//主机之间通信源和目的设备ID
/*********************************************/

typedef enum _ReportUpdateState  // 更新结果
{
	UPDATE_WAINTING = 0,		//升级中
	UPDATE_ERROR= 1				//升级出错
}ReportUpdateState;




/*********************************************/
/*深度参数*/
typedef struct _DeepthPara
{
	uint32_t u32Element;//要素
	uint8_t u8Deepth;//深度
	
}DeepthPara;

/*要素深度*/
typedef struct _ElemDeepth
{
	DeepthPara NCSDeepth;//depth
	DeepthPara VE_ADCPDeepth;
	DeepthPara RotatorDeepth[4];//转子深度
	DeepthPara ADCPDeepth[4];//ADCP深度
	DeepthPara MudsDeepth[4];//泥沙深度
	DeepthPara WaterDeepth;//水温深度
}ElemDeepth;
/*********************************************/



#define INNER_HEAD1  0XBB  				//主机之间内部协议头
#define INNER_HEAD2  0XAA    			//主机之间内部协议头
#define INNER_TAIL  0XFFEE    			//主机之间内部协议尾


//下行命令字
typedef enum _DOWN_COMMAND_CODE
{
	
	SET_SECTION = 1,						//设置断面
	SET_CALBEWAY,							//设置缆道参数
	SET_AUTO_MEASURE,						//设置自动测量参数
	SWICH_CTRL_MODE,						//切换控制模式
	RESTART = 5,							//重启
	UP_FISH,								//收起铅鱼
	VERI_CTRI_BACK_NOW,						//水平立即回仓
	CURR_POS_NCS_SPEED,						//当前位置非接触式测流
	CURR_POS_MUDS_START,					//当前位置开始测沙
	CURR_POS_MUDS_END = 10,					//当前位置结束测沙
	CURR_POS_RATATOR_START,					//当前位置转子流速仪开始测流
	CURR_POS_RATATOR_END,					//当前位置转子流速仪结束测流
	CURR_POS_ADCP_SPEED,					//当前位置单波束测流
	CAR_VERI_MOVE,							//运行车水平运动
	FISH_HERO_MOVE = 15,					//铅鱼垂直运动
	SET_CAR_CONFIG,							//设置运行车本地配置文件
	SET_FISH_CONFIG,						//设置铅鱼本地配置文件
	GET_CAR_CONFIG,							//获取运行车本地配置文件
	GET_FISH_CONFIG,						//获取铅鱼本地配置文件
	GET_STAMPLE_CTRL = 20,					//取样控制
	ADD_MEASURE,							//加测控制
	TOUCH_GROUND,							//触底
	SET_MANU_MODE_SPEED,					//设置手动模式速度
	GET_MANU_MODE_SPEED = 24,				//获取手动模式速度	
	EMERGENCE_STOP = 25,					//紧急停止
	UPDATE_SOFTWARE,						//软件升级
	SEND_FINAL_DATA,						//发送最终数据
	GTE_LOG,								//获取日志
	SET_ROTATOR_PARA,						//设置转子参数
	GOTO_ORIGINAL_POS = 30,					//回原点
	PAUSE_CONTINUE_MEASURE,					//暂停、继续测量
	REMESURE_SINGLE_LINE,					//重新单条测量	
	GET_SUB_DEVICE_CONFIG,					//获取子设备配置文件
	SET_SUB_DEVICE_CONFIG,					//设置子设备配置文件
	CTRL_SEARCH_LIGHT = 35,					//控制探照灯
	CTRL_WARNING_SPEEKER = 36,				//控制警告喇叭
	
	SET_SECTION_NEW = 37,					//设置断面参数(新)
	GOTO_MOUNT_POS = 38,					//前往拉偏点
	SET_VE_ADCP_SPEED = 39,					//设置走航ADCP速度
	SET_DRIVER_STATE  = 40,					//控制驱动状态
	WEB_REPORT_GETLOG = 41,					//日志上报回执(GETLOGREPORT,服务器对REPORT_LOG每包的确认)
	/* 42~44 与借用断面工程预留的走航ADCP手动指令对齐,本工程暂未使用 */
	ASK_VEADCP_FILE_DATA = 45,				//获取adcp存储文件
	INNER_START_STOP = 65,					//主机内部开始、停止
	INNER_RECEIVE_RESPONSE_DOWN,			//往下发接收回复,比如获取本地配置文件,获取铅鱼配置文件,每发送一包数据后,小车主机向下发接收标志
	ROTATOR_MANU_MEA_START = 67,
	INNER_SET_SUB_DEVICE_CONFIG,			//设置子设备配置文件(内部通信使用)
	SEND_WATER_LEVEL_INNER,					//发送水位
	SEND_REC_DATA_ACK_INNER = 70,			//发送数据接收确认
	SEND_ASK_FINAL_DATA_INNER,				//发送最终数据请求(不是发流量,是发自动测流结果)
	REQUEST_MEASUREMENT_DATA_INNER,			//请求测量数据
	SENSOR_START_STOP_INNER,				//传感器启动停止
	SEND_ORIGINAL_POINT_LIMIT_INNER,		//发送原点限位
	TRADITIONAL_ROTATOR_GET_VALUE_INNER = 75,		//传统转子获取值
	TRADITIONAL_ROTATOR_RESET_INNER,				//传统转子复位
	
}DOWN_COMMAND_CODE;

typedef enum _UP_COMMAND_CODE
{
	REPORT_UPDATE_SOFTWARE_STATE = 0xFFFFFFE4,	//软件升级状态
	REPORT_VE_ADCP_DISCHARGE = 0xFFFFFFE5,   	// ADCP走航最终流量结果
	REPORT_VE_ADCP_ENSEMBLE = 0xFFFFFFE6,   	// ADCP走航实时帧数据
	REPORT_ADCP_RAW_DATA = 0xFFFFFFE7,   		// ADCP原始数据上报
	REPORT_SUB_DEVICE_CONFIG = 0xFFFFFFE8,		//上报子设备配置文件
	REPORT_AUTO_ROTATOR_VLUE = 0XFFFFFFE9,		//上报自动转子测流值(带层数)
	REPORT_AUTO_DOPPLER_VALUE = 0XFFFFFFEA,		//上报自动单波束ADCP值(带层数)
	REPORT_AUTO_SEDIMENT_VALUE = 0XFFFFFFEB,	//上报泥沙值(带层数)
	REPORT_LOG = 0XFFFFFFEC,					//上报日志
	REQUEST_FINAL_RESULT = 0XFFFFFFED,			//请求最终结果
	REPORT_MANU_MODE_SPEED = 0XFFFFFFEE,		//上报手动模式速度
	REPORT_ADCP_DATA,							//上报ADCP数据
	REPORT_SENSOR_ERROR,						//上报传感器出错
	REPORT_MUDS_CURR_DATA,						//上报泥沙即时数据
	REPORT_AUTO_ROTATOR_DATA = 0XFFFFFFF2,		//上报转子自动流量
	REPORT_AUTO_ADCP_DATA,						//上报单波束ADCP自动流量
	REPORT_AUTO_MUDS_DATA,						//上报自动测沙数据
	REPORT_AUTO_NCS_DATA,						//上报自动非接触测流数据
	REPORT_MEASUREANDSECTION_SERI,				//上报测流和断面序号
	REPORT_FISH_CONFIG = 0XFFFFFFF7,			//上报铅鱼本地配置文件
	REPORT_CAR_CONFIG,							//上报运行车本地配置参数
	REPORT_VE_ADCP_SPEED,						//上报走航ADCP流速
	REPORT_MANU_ADCP_SPEED,						//上报手动单波束流速
	REPORT_MANU_NCS_DATA,						//上报手动非接触流速测流
	REPORT_MANU_ROTATOR_DATA = 0XFFFFFFFC,		//上报手动转子流速仪测流结果
	REPORT_MANU_MUDS_DATA,						//上报手动测沙结果
	REPORT_STATE = 0xFFFFFFFe,					//上报基本状态
	REPORT_RESULT = 0XFFFFFFFF,					//上报执行结果指令
	REPORT_FISH_SURFACE_POS = 0xFFFFAAAA,  		//上报铅鱼水面位置
	REPORT_FISH_LIMIT_POS = 0XFFFFAAA9 , 		//上报铅鱼限位位置	
	REPORT_SUB_DEVICE_CONFIG_INNER = 0xffffaaa8,//内部上报子设备配置文件
	INNER_RECEIVE_RESPONSE_UP = 0xffffaaa7,		//往上发接收回复，比如设置本地配置文件，设置铅鱼配置文件，小车每发送一包数据后，铅鱼主机向上发接收标志
	CMD_REPORT_SENSOR_DATA = 0xFFFFAAA6,		//上报传感器数据
	REPORT_TRADITIONAL_ROTATOR_DATA_INNER = 0xFFFFAAA5,//上报传统转子数据
	REPORT_MULTI_POINT_RIVER_BED_HIGH= 0xFFFFAAA4,	//上报多段河床高程
	REPORT_SIGNAL_POINT_RIVER_BED_HIGH = 0xFFFFAAA3,//上报单个点位河底高程
	REPORT_RADAR_DATA_INNER = 0xFFFFAAA2,			//上报雷达数据
	REPORT_ROTATOR_FLOWRATE_INNER = 0XFFFFAAA1,		//上报转子自动流量
	REPORT_NCS_FLOWRATE_INNER = 0XFFFFAAA0,			//上报雷达自动流量
	/* ===== 四川 AMS 简化测流状态机内部命令 ===== */
	SICHUAN_MEA_PLAN_INNER = 0xFFFFAA9f,			//RTU->DRIVE 四川测流方案
	SICHUAN_MEA_POINT_INNER = 0xFFFFAA9e,			//DRIVE->RTU 单测点结果(实时V帧)
	SICHUAN_MEA_DONE_INNER = 0xFFFFAA9d,			//DRIVE->RTU 测流结束(汇总VTD)
	SICHUAN_MEA_SM_INNER   = 0xFFFFAA9c,			//RTU->DRIVE 测流要素(SM:1转子/2雷达/3一起)

}UP_COMMAND_CODE;


typedef enum _ERROR_CODE
{
	NO_ERROR = 0,			//没有错误
	DEVICE_NOT_EXIST,		//设备不存在
	DEVICE_NOT_CONNECTED,	//设备未连接
	SECTION_NUM_OVER_MAX,	//段数超出最大段数
	CAR_VOLTAGE_LOW,		//车电压过低
	FISH_VOLTAGE_LOW,		//垂线电压过低
	NOT_MANU_MODE,			//非手动模式
	NOT_STOP,				//未停止
	IS_RUNNING,				//正在运行
	DEAL_TIMEOUT,			//处理超时
	PARAM_ERROR	,			//参数错误
	FILE_OPEN_ERROR,		//文件打开错误
	FILE_WRITE_ERROR,		//文件写入错误
	FILE_READ_ERROR,		//文件读取错误
	FILE_CREATE_ERROR,		//文件创建错误
	FRAME_SERI_ERROR,		//帧序号错误
	DATA_LENGTH_ERROR,		//数据长度错误
	RESPONSE_ERROR,			//响应结果错误
	RESPONSE_TIMEOUT,		//响应超时
	START_SENSOR_ERROR,		//启动传感器出错	
	WATER_LEVEL_ERROR,		//水位与模式不匹配
	UPDATE_SUCCESS,			//软件升级成功
	UPDATE_FILE_FETCH_ERROR,//方案A：目标机从RTU拉取固件失败
}ERROR_CODE;		//全量程错误码



/*设备序号*/
typedef enum _ELEMENT_SERI
{
	
	NCS         = 0x00000001,//非接触式测流
	ROTATOR     = 0x00000002,//转子测流
	ADCP        = 0x00000004,//单波束ADCP
	VE_ADCP     = 0x00000008,//走航ADCP
	MUDS        = 0x00000010,//泥沙
	TEMPRATURE  = 0x00000020,//水温
	ALLDEVICE   = 0x0000003f,//全量程
	 
}ELEMENT_SERI;

typedef enum _EQUIPTYPE		//设备类型
{
	RTU = 0,				//RTU
	CAR = 1,				//车
	FISH = 2				//铅鱼
}EQUIPTYPE;




typedef struct _WaterFlowPara  			//水流量计算参数
{
	uint32_t u32StartDestence;			//起点距
	uint32_t u32RiverBedElevation;		//河底高程
	uint16_t u16Speed;					//速度
}WaterFlowPara;

typedef struct _INNER_COMMUNICATION_PARA
{
	uint8_t u8Source;
	uint8_t u8Dest;
	uint8_t u8FunctionCode;
}INNER_COMMUNICATION_PARA;


extern WaterFlowPara g_stWaterFLowPara[MAX_LINE_NUM];
#pragma pack(pop)


extern struct _ResultPara g_stResultPara;
extern SetSection g_stSection;//断面参数
extern SetSection_new g_stSection_new; 
extern SetCableway g_stSetCableway;//缆道参数
extern AutoMeasure g_stAutoMeasure;//自动测量参数
extern uint32_t g_u32waterLevel;
extern MeasureMode g_ChoosedMode;//选择的测量模式
extern AutoMudsData g_stAutoMudsArray[MAX_LINE_NUM];
extern float g_CarEncoderDistence ;
extern float g_FishEncoderDistence ;
extern uint8_t g_TimeoutFlag;
extern uint8_t g_GetResultFlag ;

extern uint32_t g_WebSendWaterLevel ;//服务器发送的水位
extern float g_fAirHight;  //空气高度
extern int32_t g_i32GetWaterFrameCount;
extern int32_t g_i32GetfishLimitFrameCount ;
extern NotouchSpeedData g_stAutoNCSArray[MAX_LINE_NUM];//自动非接触测流数据
extern AutoMudsData g_stAutoMudsArray[MAX_LINE_NUM];//自动测沙数据
extern AutoADCPData g_stAutoADCPArray[MAX_LINE_NUM];//单波束ADCP自动流量
extern AutoRotatorData g_stAutoRotatorArray[MAX_LINE_NUM];//转子自动流量
extern CurrMudsData g_stCurrMudsArray[MAX_LINE_NUM];//泥沙即时数据
extern uint8_t g_u8Mode;
extern ReportManuRotatorBody g_stManuRotatorResultBody;
extern bool g_FinalDataisSending;	//是否正在发送最终数据
extern int16_t g_i16CarReportEncoderFishHigh;//小车上报编码器垂线高度
extern int16_t g_i16FishHeightBase;   // 铅鱼高度基准偏移（触顶时记录）
extern  bool g_b8IsmeasureingFlag; //是否正在测量
extern uint32_t  g_final_u32WaterFlow;		//最终水流量
extern float g_fCarManualZeroOffset;		//小车手动零位


float GenerateEncodercircumference(float encoderDm);

int SetSectionPara(uint8_t *pData, SetSection *pstSection, uint16_t u16datalen);

int ReadSectionPara(SetSection *pstSection);

int SetSectionPara_new(uint8_t *pData, SetSection_new *pstSection, uint16_t u16datalen);

int ReadSectionPara_new(SetSection_new *pstSection);

int SetCablewayPara(uint8_t *pData, SetCableway *pstSetCableway, uint16_t u16datalen);

int ReadCablewayPara(SetCableway *pstSetCableway);

int SetAutoMeasurePara(uint8_t *pData,AutoMeasure  *pstAutoMeasure,uint16_t u16datalen);

int ReadAutoMeasurePara(AutoMeasure  *pstAutoMeasure);

void sendSpeedAndSectionSeir(void *arg);

void SendStatusFrame(void *arg);

void SendStatusFrame_fish(void *arg);

void SendStatusFrame_car(void *arg);

void SendStatusFrame_drive(void *arg);

void ReadMotorDIStatusTask(void *arg);

int SwitchoperaMode(void *arg);

void Goto_Mount_posHandler(void *arg);

uint8_t GetCurrentMode();

void Fish_up();

void Car_Goback_Home();

void up_go_home(void *arg);


int CarMovetoAim(void *arg);

int PIDCarMovetoAim(void *arg);

int FishMovetoAim(void * arg);



MeasureMode GetMaeasureMode(AutoMeasure AutoMeasurePara);

void QuickSort(DeepthPara arr[], int low, int high);

int GenerateinWaterDeepth(uint32_t RiverBedHigh,uint32_t WaterLevel,uint8_t DeepPercent);

int GetCurrentPosRiverbedHigh(SetSection *pSetsection,uint32_t u32Startdentence);

int GetCurrentPosRiverbedHigh_new(SetSection_new *pSetsection, uint32_t u32Startdentence);

void ReStart(uint8_t *pData);

int Rotator_manuMeasureStart(void * arg);

int Rotator_manuMeasureStop(void *arg);

float GenerateWaterFlow(WaterFlowPara* sections, int num_lines);

void  ProcFinalResult(uint8_t *pData,uint16_t u16datalen);

Start_stop_signal_inner Get_Start_stopPara(uint32_t u32StartDistence, uint8_t u8Depth, uint32_t u32Element, uint8_t u8Start_stop_signal);

void SendSensorStartStopSignal(uint8_t u8Source, uint8_t u8Dest, Start_stop_Sensor_Signal stStart_stop);

void send_startFlag_inner(uint8_t u8Source, uint8_t u8Dest, Start_stop_signal_inner stStart_stop);

int SetRotatorpara(uint8_t *pData, ROTATOR_CONFIG *pstRotator,uint16_t u16datalen);

int ReadRotatorConfig(ROTATOR_CONFIG *pstRotatorconfig);

void *emergency_stop_handler(void *arg);

void SendSubDeviceConfigFile(uint8_t subDeviceType, const char *filename, uint32_t command_seri);

void GetSubDeviceConfigHandler(void *arg);

void SetSubDeviceConfigHandler(void *arg);

void SetSubDeviceConfigInnerProc(void *arg);

void ReportLogFile();

/* ===== 运行日志上报（分包 + 服务器 GETLOGREPORT 逐包回执） ===== */
void ReportLogFileEx(void *arg);            // 日志分包上送任务(本机或RTU统一发送给WEB)
void ServeLogFile(void *arg);               // 目标设备(DRIVE/CAR)起httpd向RTU提供log.lg
void LogReportHandleAck(uint16_t packetSeri);   // 收到GETLOGREPORT回执时唤醒上报线程
void FetchRemoteLogTask(void *arg);         // RTU侧：从目标机wget拉取log.lg后统一上送

void SetCarConfig(void *arg);

void SetFishConfig(void *arg);

void ProcessUpgradePacket(void *arg);

void SendUpdateState(uint16_t u16FileSeri, uint8_t state, uint8_t subDeviceType, uint8_t u8Source, uint8_t u8Dest);

void ProcessPassByUpgradePacket(void *arg);

/* 方案A：目标机(DRIVE/CAR)收到"固件就绪"通知后,从 RTU 的 httpd wget 固件并升级 */
void FetchAndUpgradeTask(void *arg);

int SendFilePacket(uint8_t subdevice, uint32_t command, const char *filename);

int BackupConfigFile(const char *filename);

int SaveConfigFile(const char *filename, uint16_t file_len, uint8_t *file_data);

void SendExecutionResult(uint32_t command, uint32_t command_seri, uint8_t result, uint16_t resultDetail, uint8_t u8Source, uint8_t u8Dest);
void SendExecutionResultEx(uint32_t command, uint32_t frame_seri, uint32_t command_seri,
                           uint8_t result, uint16_t resultDetail, uint8_t u8Source, uint8_t u8Dest);


void SendWeb_ICD_Data(uint8_t u8FunctionCode, uint8_t *pData, uint16_t datalen, uint8_t u8Source, uint8_t u8Destination);

int VerifyUpgradeFile();

void findOriginalPoint(void *arg);

void carMovetopoint(int32_t i32Aimpoint);

void fishMovetoPoint(int16_t i16Aimpoint);


int32_t startDistanceToCableLength(const SetSection_new *section, int32_t startDistance);

int32_t cableLengthToStartDistance(const SetSection_new *section, int32_t cableLength);

float calculate_sag(float main_height, float second_height, float span, float drop, float position);

void CurrPosNcsSpeedTask(void *arg);

#endif
