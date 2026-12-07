#ifndef _UM982_H
#define _UM982_H 

#include <string.h>
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <pthread.h>  // 添加线程支持
#include "Relay.h"
#include "ringfifo.h"

// 地球半径（米）
#define EARTH_RADIUS 6378137.0

// 基准点类型定义
#define BASE_POINT_FROM_CONFIG 1  // 从配置文件读取
#define BASE_POINT_FROM_DEVICE 2  // 从设备获取
#define RTK_LOCATION_MODE 1         // RTK定位模式
#define ENCODER_LOCATION_MODE 2     // 编码器定位模式

// 定位故障判断时间（秒）
#define POSITION_FAULT_TIMEOUT 5

// NMEA数据结构
typedef struct {
    // GGA数据
    int utc_hour;       //UTC 小时
    int utc_min;        //UTC 分钟
    int utc_sec;        //UTC 秒
    double latitude;      // 十进制度
    double longitude;     // 十进制度
    float altitude;      // 米
    int fix_status;      // 定位状态: 
                         // 0=未定位, 1=单点定位, 2=差分定位, 
                         // 4=RTK固定解, 5=RTK浮点解
    int satellites;      // 卫星数
    float hdop;          // 水平精度因子
    float geoid_sep;     // 大地水准面差距
    
    // VTG数据
    float track_true;    // 真北航迹角 (度)
    float track_magnetic; // 磁北航迹角 (度)
    float speed_knots;   // 速度 (节)
    float speed_kmh;     // 速度 (km/h)
    float speed_mps;     // 速度 (m/s)
    char mode;           // A=自主定位, D=差分, E=估算, N=数据无效
    
    // 位移数据（相对于基准点）
    float north_displacement;  // 北向位移（米）
    float east_displacement;   // 东向位移（米）
    float total_displacement;  // 总位移（米）
    float azimuth;             // 方位角（度,相对于正北）
    
    // ===== 新增：相对于基准点的海拔差（米）=====
    float altitude_diff;
    
    // 数据有效性标志
    int has_gga;
    int has_vtg;
    int timestamp_ms;    // 毫秒时间戳（用于速度计算）
    int last_update_time; // 最后更新时间（秒,用于故障判断）
} NMEA_DATA;

// 基准点数据结构
typedef struct {
    double latitude;      // 基准点纬度
    double longitude;     // 基准点经度
    double altitude;      // 基准点海拔
    int type;           // 基准点类型: 1=配置文件, 2=设备获取
    int is_valid;       // 基准点是否有效: 0=无效, 1=有效
    char source[64];    // 基准点来源描述
    time_t setup_time;  // 基准点设置时间
} BASE_POINT_DATA;

// 定位状态枚举
typedef enum {
    FIX_STATUS_NONE = 0,        // 未定位
    FIX_STATUS_SINGLE = 1,      // 单点定位
    FIX_STATUS_DIFFERENTIAL = 2, // 差分定位
    FIX_STATUS_FLOAT = 3,       // RTK浮点解
    FIX_STATUS_FIXED = 4,       // RTK固定解
    FIX_STATUS_FIXED_INS = 5    // RTK固定解+惯性导航
} FIX_STATUS;

// 定位故障状态
typedef enum {
    POSITION_NORMAL = 0,        // 定位正常
    POSITION_NO_DATA = 1,       // 无数据（超过5秒无更新）
    POSITION_LOW_QUALITY = 2,   // 定位质量低（低于RTK固定解）
    POSITION_FAULT = 3          // 定位故障
} POSITION_FAULT_STATUS;

// 位移数据回调函数类型
typedef void (*DISPLACEMENT_CALLBACK)(float north, float east, float total, float azimuth);

// 线程安全的数据管理器
typedef struct {
    NMEA_DATA nmea_data;        // NMEA数据
    BASE_POINT_DATA base_point; // 基准点数据
    pthread_mutex_t nmea_mutex; // NMEA数据互斥锁
    pthread_mutex_t base_mutex; // 基准点数据互斥锁
    
    // 设备采集基准点相关
    double lat_buffer[60];       // 1分钟纬度缓冲区
    double lon_buffer[60];       // 1分钟经度缓冲区
    int buffer_index;          // 缓冲区索引
    int buffer_filled;         // 缓冲区是否已填充
    time_t last_gga_time;      // 最后收到GGA数据的时间
    int position_fault;        // 定位故障状态
    
    // 位移计算相关
    DISPLACEMENT_CALLBACK displacement_callback; // 位移变化回调
    double last_latitude;       // 上一个有效的纬度
    double last_longitude;      // 上一个有效的经度
    time_t last_calc_time;     // 上一次计算位移的时间
    float cumulative_distance; // 累计移动距离
    
    // 配置相关
    uint8_t base_point_type;   // 基准点类型（从全局变量同步）
    double last_total_displacement;   // 上一次有效总位移（用于跳点检测）

    // ===== 新增：跳变检测状态机字段 =====
    int jump_detected_flag;              // 0:正常, 1:正在验证跳变
    double candidate_displacements[3];     // 候选位移值（最多3个）
    int candidate_count;                  // 当前收集的候选数量
    double candidate_displacements_sum;     // 候选总和（便于计算均值）

} UM982_DATA_MANAGER;

// 外部全局变量声明（在配置文件中定义）
extern uint8_t g_LocationType;          // 定位类型
extern uint8_t g_BasePotinType;        // 基点类型
extern double g_baselatitude;           // 基点纬度
extern double g_baselongtitude;         // 基点经度
extern float g_basealtitude;           // 基点高度

// 函数声明
float calculate_distance(float lat1, float lon1, float lat2, float lon2);
int GetFixStatusDescription(void);
int UM982DataProc(KFIFO_ID pData); // 主数据处理函数
void get_nmea_data_threadsafe(NMEA_DATA *out_data);  // 线程安全版本

// 新增函数声明
void um982_init(void);
void um982_init_base_point(void);  // 从全局变量初始化基准点

// 线程安全的基准点操作
int is_base_point_valid_threadsafe(void);

// 位移计算相关

// 基准点采集状态
int get_base_point_collection_progress(void);  // 获取采集进度百分比

// 数据管理器操作



// UM982.h 末尾添加
/**
 * @brief 获取当前最新的 GPGGA 格式 NMEA 字符串（包含校验和、\r\n）
 * @param buffer 输出缓冲区,至少 128 字节
 * @param buffer_size 缓冲区大小
 * @return 成功返回字符串长度,失败返回 0
 */
int get_current_gpgga_string(char *buffer, size_t buffer_size);
#endif