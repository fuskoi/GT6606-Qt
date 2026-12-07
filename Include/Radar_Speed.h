#ifndef _RADAR_SPEED_H
#define _RADAR_SPEED_H 

#include "Common.h"
#include "WebSeriver.h"
#define MAX_ADDR   36

typedef enum {
    MEASURE_MODE_INTERVAL = 1,  // 间隔测量模式
    MEASURE_MODE_CONTINUOUS = 2, // 连续测量模式
    MEASURE_MODE_QUERY = 3      // 查询测量模式
} RADAR_MeasureMode;      // 测量模式


typedef enum {
    OUTPUT_MODE_MIN_LENGTH = 0,  // 最小字长模式
    OUTPUT_MODE_ALIGN = 1        // 对齐模式
} OutputMode;       // 输出模式

typedef enum {
    RADAR_BAUDRATE_4800 = 1,    // 4800bps
    RADAR_BAUDRATE_9600 = 2,    // 9600bps（默认）
    RADAR_BAUDRATE_14400 = 3,   // 14400bps
    RADAR_BAUDRATE_19200 = 4,   // 19200bps
    RADAR_BAUDRATE_38400 = 5,   // 38400bps
    RADAR_BAUDRATE_56000 = 6,   // 56000bps
    RADAR_BAUDRATE_57600 = 7,   // 57600bps
    RADAR_BAUDRATE_115200 = 8,  // 115200bps
    RADAR_BAUDRATE_128000 = 9   // 128000bps
} BaudRate;     // 波特率

typedef enum {
    PROTOCOL_HR = 1,       // 自定义协议HR
    PROTOCOL_MODBUS = 3    // MODBUS-RTU协议
} ProtocolType;     // 通讯协议


typedef enum {
    INTERFACE_RS485 = 1,   // RS485接口
    INTERFACE_RS232 = 2    // RS232接口
} CommunicationInterface;       // 通讯接口


typedef enum {
    DATA_SELECT_AVERAGE = 1,    // 单独输出平均数据
    DATA_SELECT_REAL_TIME = 2,  // 单独输出实时数据
    DATA_SELECT_BOTH = 3        // 同时输出平均和实时数据（默认）
} OutputDataSelect;             // 输出数据选择

typedef enum {
    ALGORITHM_NORMAL = 1,   // 正常输出算法（默认）
    ALGORITHM_FAST = 2      // 快速输出算法
} AlgorithmType;            // 算法选择

typedef enum {
    CURRENT_INTERFACE_OFF = 0,  // 关闭4～20mA接口（默认）
    CURRENT_INTERFACE_ON = 1    // 开启4～20mA接口
} CurrentInterfaceCtrl;         // 4～20mA接口控制

// 非接触式水位数据结构体
typedef struct {
    int address;         // 设备地址 (如7)
    float avg_value;     // 平均值 (如05.82)
    float instant_value; // 瞬时值 (如00.00)
    int signal_strength; // 信号强度 (如11)
    int angle;           // 角度 (如90)
} NCSWaterData;
typedef struct _RadarDatamanager
{
    float fSpeed;					//速度
	float fangle;					//角度
	float fSignalIntensity;			//信号强度

}RadarDatamanager;
extern  RadarDatamanager g_stRadar_Manager;





int SendQueryCmd(uint8_t addr);

int QueryAddrCmd(void);



bool parse_ncs_water_data(const char *data, NCSWaterData *result, int *consumed_len);

int NCS_data_RecProc(KFIFO_ID fifo);

void reportRadarData(float fSpeed, float fAngle, float fSignalIntensity);

int Handle_Radar_data_Receive(RadarData stRadar_Data, RadarDatamanager *pstRadar_Manager);

#endif


