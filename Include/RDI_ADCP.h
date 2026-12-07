#ifndef RDI_ADCP_H
#define RDI_ADCP_H

#include "Common.h"
#include <arpa/inet.h>
#include <pthread.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// 缓冲区大小定义
#define RDI_MAX_PACKET_SIZE 8192
#define RDI_CMD_BUFFER_SIZE 1024      // 命令缓冲区大小
#define RDI_DATA_BUFFER_SIZE 16384    // 数据缓冲区大小（32KB）
#define RDI_PACKET_QUEUE_SIZE 10      // 数据包队列大小
#define RDI_CONFIG_RETRY_COUNT 5      // 参数重试次数
// 数据类型ID定义
typedef enum {
    RDI_DATA_ID_HEADER = 0x7F7F,
    RDI_DATA_ID_FIXED_LEAD = 0x0000,                                // 固定导线数据
    RDI_DATA_ID_VARIABLE_LEAD = 0x0080,                             // 变导线数据
    RDI_DATA_ID_VELOCITY_PROFILE = 0x0100,                          // 速度数据
    RDI_DATA_ID_CORRELATION_PROFILE = 0x0200,                       // 相位数据
    RDI_DATA_ID_ECHO_INTENSITY_PROFILE = 0x0300,                    // 强度数据
    RDI_DATA_ID_GOOD_PERCENTAGE_PROFILE = 0x0400,                   // 占比数据
    RDI_DATA_ID_BOTTOM_TRACK = 0x0600,                              // 底部跟踪数据
    RDI_DATA_ID_VERTICAL_BEAM_RANGE = 0x4100,                       // 垂直声源数据
    RDI_DATA_ID_VERTICAL_BEAM_PROFILE_LEAD = 0x0F01,                // 垂直声源剖面领导数据
    RDI_DATA_ID_VERTICAL_BEAM_VELOCITY_PROFILE = 0x0A00,            // 垂直声源剖面数据
    RDI_DATA_ID_VERTICAL_BEAM_CORRELATION_PROFILE = 0x0B00,
    RDI_DATA_ID_VERTICAL_BEAM_ECHO_INTENSITY_PROFILE = 0x0C00,
    RDI_DATA_ID_VERTICAL_BEAM_GOOD_PERCENTAGE_PROFILE = 0x0D00,
    RDI_DATA_ID_VERTICAL_BEAM_STATUS_PROFILE = 0x0E00,
    RDI_DATA_ID_SURFACE_VELOCITY_LEAD = 0x0010,
    RDI_DATA_ID_SURFACE_VELOCITY = 0x0110,                          //    
    RDI_DATA_ID_SURFACE_CORRELATION_PROFILE = 0x0210,               
    RDI_DATA_ID_SURFACE_ECHO_INTENSITY_PROFILE = 0x0310,            
    RDI_DATA_ID_SURFACE_GOOD_PERCENTAGE_PROFILE = 0x0410,           //
    RDI_DATA_ID_AUTO_MODE_SETUP = 0x4401,                           //自动模式设置
    RDI_DATA_ID_FIRMWARE_STATUS = 0x4400,                           //固件状态
    RDI_DATA_ID_NMEA_GPS_DATA = 0x2022,                             //NMEA GPS数据
    RDI_DATA_ID_TRANSFORMATION_MATRIX = 0x3200,                     //变换矩阵
    RDI_DATA_ID_MAX             
} RDI_DATA_ID;

// 数据结构定义（保持不变）
#pragma pack(push, 1)

typedef struct {
    uint8_t header[2];
    uint16_t bytes_in_ensemble;
    uint8_t spare;
    uint8_t u8num_data_types;
} rdi_header_t;

typedef struct {
    uint16_t id;
    uint8_t firmware_version_major;
    uint8_t firmware_version_minor;
    uint16_t system_config;
    uint8_t real_sim_flag;
    uint8_t lag_length;
    uint8_t num_beams;
    uint8_t num_cells;
    uint16_t pings_per_ensemble;
    uint16_t cell_size;
    uint16_t blank;
    uint8_t profiling_mode;
    uint8_t low_corr_threshold;
    uint8_t num_code_reps;
    uint8_t percent_good_min;
    uint16_t error_vel_threshold;
    uint8_t minutes;
    uint8_t seconds;
    uint8_t hundredths;
    uint8_t coord_transform;
    uint16_t heading_alignment;
    uint16_t heading_bias;
    uint8_t sensor_source;
    uint8_t sensors_available;
    uint16_t bin1_distance;
    uint16_t transmit_pulse_length;
    uint16_t spare1[2];
    uint8_t false_target_threshold;
    uint16_t spare2;
    uint16_t transmit_lag_distance;
    uint8_t cpu_board_serial[8];
    uint16_t system_bandwidth;
    uint8_t system_power;
    uint8_t spare3;
    uint8_t serial_number[4];
    uint8_t beam_angle;
} rdi_fixed_leader_t;

typedef struct {
    uint16_t id;
    uint16_t ensemble_number;
    uint8_t rtc_year;
    uint8_t rtc_month;
    uint8_t rtc_day;
    uint8_t rtc_hour;
    uint8_t rtc_minute;
    uint8_t rtc_second;
    uint8_t rtc_hundredths;
    uint8_t ensemble_number_msb;
    uint8_t bit_error;
    uint8_t bit_count;
    uint16_t speed_of_sound;
    uint16_t depth_of_transducer;
    uint16_t heading;
    uint16_t pitch;
    uint16_t roll;
    uint16_t salinity;
    uint16_t temperature;
    uint8_t mpt_minutes;
    uint8_t mpt_seconds;
    uint8_t mpt_hundredths;
    uint8_t heading_std;
    uint8_t pitch_std;
    uint8_t roll_std;
    uint8_t adc_channels[8];
    uint8_t reserved[15];
    uint8_t rtc_century;
    uint8_t rtc_year2;
    uint8_t rtc_month2;
    uint8_t rtc_day2;
    uint8_t rtc_hour2;
    uint8_t rtc_minute2;
    uint8_t rtc_second2;
    uint8_t rtc_hundredths2;
    uint8_t lag_alongship;
} rdi_variable_leader_t;

typedef struct {
    uint16_t id;
} rdi_velocity_t;

typedef struct {
    uint16_t id;
    uint16_t pings_per_ensemble;
    uint16_t delay_before_reacquire;
    uint8_t corr_mag_min;
    uint8_t eval_amp_min;
    uint8_t percent_good_min;
    uint8_t mode;
    uint16_t error_vel_max;
    uint8_t reserved1[12];
    int16_t beam_vel[4];
    uint8_t beam_corr[4];
    uint8_t beam_eval_amp[4];
    uint8_t beam_percent_good[4];
    uint8_t reserved2[26];
    uint16_t max_depth;
    uint8_t beam_rssi_amp[4];
    uint8_t gain_grade;
    uint8_t reserved3[8];
    uint16_t beam_range[4];
} rdi_bottom_track_t;

typedef struct {
    float east_vel;                 //东向速度
    float north_vel;                //北向速度
    float vertical_vel;             //垂直速度
    float magnitude;                //速度
    float direction;                //方向
    bool valid;                     //是否有效
} VelocityResult;

typedef struct {
    int cell_number;
    float depth;
    VelocityResult velocity;    //速度
    uint8_t correlation;        //相关性
    uint8_t echo_intensity;     //回声强度
    uint8_t percent_good;       //良好百分比
} RDI_LayerVelocity;



// GPS信息结构体
typedef struct {
    uint16_t message_id;            // 消息ID
    double delta_time;              // Delta时间
    bool valid;                     // 数据是否有效
    bool checksum_valid;            // 校验和是否有效
    
    // 位置信息
    double latitude;                // 纬度（度）
    double longitude;               // 经度（度）
    
    // 时间信息
    int utc_hour;                   // UTC小时
    int utc_minute;                 // UTC分钟
    double utc_second;              // UTC秒
    double utc_time;                // UTC时间（hhmmss.ss格式）
    
    // 定位质量
    int fix_quality;                // 定位质量指示器
    int satellites_used;            // 使用卫星数量
    double hdop;                    // 水平精度因子
    
    // 高度信息
    double altitude;                // 海拔高度
    char altitude_units;            // 高度单位
    double geoid_height;            // 大地水准面高度
    
    // 航向信息
    double true_track;              // 真航向（度）
    double magnetic_track;          // 磁航向（度）
    double heading;                 // 船头方向
    bool heading_available;         // 船头方向是否可用
    
    // 速度信息
    double speed_knots;             // 速度（节）
    double speed_kph;               // 速度（公里/小时）
    
    // 水深信息
    double water_depth;             // 水深（米）
    bool depth_available;           // 水深是否可用
} GPS_Info;

// // NMEA语句类型枚举
// typedef enum {
//     NMEA_TYPE_UNKNOWN = 0,          // 未知类型
//     NMEA_TYPE_GGA,                  // 全球定位系统定位数据
//     NMEA_TYPE_GLL,                  // 地理位置-经纬度
//     NMEA_TYPE_VTG,                  // 地面速度航向
//     NMEA_TYPE_HDT,                  // 船头方向
//     NMEA_TYPE_DBT,                  // 水深
//     NMEA_TYPE_RMC,                  // 推荐最小定位信息
//     NMEA_TYPE_GSA,                  // 当前卫星信息
//     NMEA_TYPE_GSV,                  // 可见卫星信息
// } NMEA_Sentence_Type;

typedef enum _RDI_NMEA_type {
    RDI_NMEA_TYPE_UNKNOWN = 0,
    RDI_NMEA_TYPE_GGA_IN = 4,
    RDI_NMEA_TYPE_VTG_IN = 5,
    RDI_NMEA_TYPE_OTHER  = 200,
    RDI_NMEA_TYPE_GGA_OUT= 204,
    RDI_NMEA_TYPE_VTG_OUT= 205,
    RDI_NMEA_TYPE_DBT_OUT = 206,
    RDI_NMEA_TYPE_HDT_OUT = 207,
}RDI_NMEA_type;


typedef struct {
    uint32_t timestamp;
    int num_layers;
    RDI_LayerVelocity *layers;
    VelocityResult average_velocity;
    float water_depth;
    bool bottom_track_valid;
    VelocityResult bottom_velocity;
    GPS_Info* gps_info;             // GPS信息指针
    float bottom_range;

    // 自动模式设置相关字段
    bool auto_mode_available;         // 自动模式数据是否可用
    uint16_t auto_mode_depth_cm;      // 自动模式深度（厘米）
    float auto_mode_depth_m;          // 自动模式深度（米）
    uint8_t auto_mode_beams;          // 自动模式光束数
    uint8_t auto_mode_type;           // 自动模式类型
    uint8_t auto_mode_valid_depths;   // 有效深度数量
    uint16_t auto_mode_depths_cm[4];  // 4个深度值（厘米）



     // 流量计算相关
     bool flow_calculated;             // 流量是否已计算
     float flow_rate;                  // 流量（立方米/秒）
     float flow_rate_lps;              // 流量（升/秒）
     float flow_rate_m3h;              // 流量（立方米/小时）
     float mean_velocity;              // 断面平均流速（米/秒）
     float cross_sectional_area;       // 断面面积（平方米）
     
     // 配置参数
     float channel_width;              // 河道宽度（米）
     float adcp_installation_depth;    // ADCP安装深度（米）
} ADCPMeasurement;

#pragma pack(pop)

// 状态定义
typedef enum {
    RDI_STATE_IDLE,
    RDI_STATE_SEND_DEFAULT_PARA,
    RDI_STATE_WAIT_DEFAULT_PARA_REC,
    RDI_STATE_SEND_EARTH_COORD,
    RDI_STATE_WAIT_EARTH_COORD_REC,
    RDI_STATE_SEND_START_MEASURE,
    RDI_STATE_WAIT_START_MEASURE_REC,
    RDI_STATE_MEASURING,
    RDI_STATE_SEND_STOP_MEASURE,
    RDI_STATE_WAIT_STOP_MEASURE_REC,
    RDI_STATE_STOP_END,
    RDI_STATE_ERROR
} RDI_State;

// 环形缓冲区结构
typedef struct {
    uint8_t buffer[RDI_DATA_BUFFER_SIZE];
    int read_pos;
    int write_pos;
    int size;
    pthread_mutex_t mutex;
} RDI_RingBuffer;

// 数据包队列结构
typedef struct {
    uint8_t *packets[RDI_PACKET_QUEUE_SIZE];
    int packet_sizes[RDI_PACKET_QUEUE_SIZE];
    int read_index;
    int write_index;
    int count;
    pthread_mutex_t mutex;
} RDI_PacketQueue;

// 状态机结构体
typedef struct {
    // 状态控制
    RDI_State state;
    int defaultParaRetryCount;
    int earthCoordRetryCount;
    int startMeasureRetryCount;
    int stopMeasureRetryCount;
    uint64_t timerStart;
    
    // 命令缓冲区（用于命令响应）
    uint8_t cmdBuffer[RDI_CMD_BUFFER_SIZE];
    int cmdIndex;
    
    // 数据缓冲区（用于测量数据）
    RDI_RingBuffer dataBuffer;
    bool dataPacketReady;
    
    // 数据包队列
    RDI_PacketQueue packetQueue;
    
    // 控制信号
    bool startSignal;
    bool stopSignal;
    bool isMeasuring;
    
    // 响应标志
    bool defaultParaAckReceived;
    bool earthCoordAckReceived;
    bool startMeasureAckReceived;
    bool stopMeasureAckReceived;
    
    // 新增标志
    bool measurementDataDetected;
    uint64_t startMeasureTime;
    
} RDI_StateMachine;

// 声明全局变量
extern RDI_StateMachine g_rdiSM;

// ========== 环形缓冲区操作函数 ==========
void rdi_ringbuffer_init(RDI_RingBuffer *rb);
int rdi_ringbuffer_write(RDI_RingBuffer *rb, const uint8_t *data, int len);
int rdi_ringbuffer_peek(RDI_RingBuffer *rb, uint8_t *buffer, int offset, int len);
void rdi_ringbuffer_consume(RDI_RingBuffer *rb, int len);
int rdi_ringbuffer_available(RDI_RingBuffer *rb);
void rdi_ringbuffer_clear(RDI_RingBuffer *rb);

// ========== 数据包队列操作函数 ==========
void rdi_packetqueue_init(RDI_PacketQueue *pq);
bool rdi_packetqueue_push(RDI_PacketQueue *pq, const uint8_t *packet, int size);
bool rdi_packetqueue_pop(RDI_PacketQueue *pq, uint8_t **packet, int *size);
int rdi_packetqueue_count(RDI_PacketQueue *pq);
void rdi_packetqueue_clear(RDI_PacketQueue *pq);

// ========== RDI设备控制函数 ==========
int send_rdi_set_default_para(void);
int send_rdi_export_earth_coordinates(void);
int send_rdi_start_measure(void);
int send_rdi_stop_measure(void);
void set_rdi_start_signal(bool signal);
void set_rdi_stop_signal(bool signal);

// ========== 状态机操作函数 ==========
void rdi_state_machine_init(void);
int RDI_StateMachine_Process(uint8_t* newData, int newDataLen);
void RDI_StateMachine_TimerProcess(void);
void force_reset_rdi_state_machine(void);
void reset_rdi_state_machine(void);

// ========== 数据处理函数 ==========
int rdi_adcp_recData_Proc(KFIFO_ID pData);
void check_for_response(RDI_StateMachine *sm, const uint8_t *expected, size_t expected_len, bool *flag, const char *name);
void process_command_responses(RDI_StateMachine* sm);
bool check_data_packet_complete(RDI_StateMachine* sm);
int process_measurement_data(RDI_StateMachine* sm);

// ========== 数据解析函数 ==========
int parse_rdi_data(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement);
int handle_large_packet(RDI_StateMachine *sm, KFIFO_ID pData, ADCPMeasurement *measurement);
void calculate_bottom_track_velocity(const rdi_bottom_track_t *bottom_track, const rdi_variable_leader_t *variable_leader, ADCPMeasurement *measurement);
void rdi_calculate_layer_velocities(const rdi_fixed_leader_t *fixed_leader, const rdi_variable_leader_t *variable_leader, const int16_t *velocity_data, const uint8_t *correlation_data, const uint8_t *echo_intensity_data, const uint8_t *percent_good_data, uint16_t num_cells, uint16_t num_beams, ADCPMeasurement *measurement);
void calculate_earth_coordinates(const rdi_fixed_leader_t *fixed_leader, const rdi_variable_leader_t *variable_leader, const int16_t *beam_velocities, int num_cells, float *east_vel, float *north_vel, float *vertical_vel);
float calculate_magnitude(float east, float north);
float calculate_direction(float east, float north);

// ========== 输出函数 ==========
void output_measurement_results(const ADCPMeasurement *measurement);
void output_layer_velocities(const ADCPMeasurement *measurement);
void rdi_module_init(void);
void parse_nmea_gga(const char *gga_data, GPS_Info *gps_info);
void parse_nmea_vtg(const char *vtg_data, GPS_Info *gps_info);
void parse_nmea_dbt(const char *dbt_data, GPS_Info *gps_info);
void parse_nmea_hdt(const char *hdt_data, GPS_Info *gps_info);
void dump_rdi_packet_debug(const uint8_t *data, size_t data_len, const char *context);

// ========== NMEA GPS函数 ==========
void parse_nmea_gps_data(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement);
double parse_ieee_double(const uint8_t *data);

// ========== 校验和函数 ==========
uint16_t rdi_adcp_checksum(const uint8_t *data, size_t len);
bool verify_rdi_adcp_checksum(const uint8_t *data, size_t data_len);



bool verify_nmea_checksum(const char *nmea_data);

//NMEA_Sentence_Type get_nmea_sentence_type(const char *nmea_data);

void output_gps_info(const GPS_Info *gps_info, uint16_t message_id);


// 自动模式解析函数的声明
void parse_auto_mode_setup(const uint8_t *data, size_t data_len, ADCPMeasurement *measurement);
void print_auto_mode_info(const ADCPMeasurement *measurement);

int send_adcp_raw_data(uint8_t *packet_data, int packet_size);


/**
 * @brief 替换 RDI 数据包中的所有内部 GGA 块,自动调整数据包大小和偏移量
 * @param orig_packet 原始 RDI 数据包（不含外部协议头）
 * @param orig_size 原始大小
 * @param new_packet 输出新分配的数据包指针（调用者 free）
 * @param new_size 输出新大小
 * @param new_gga_str 新 GPGGA 字符串（以 $ 开头,以 \r\n 结尾）
 * @param new_gga_len 新字符串长度
 * @return 成功返回 0,失败返回 -1
 */
int replace_and_adjust_gga_in_rdi_packet(const uint8_t *orig_packet, size_t orig_size,
    uint8_t **new_packet, size_t *new_size,
    const char *new_gga_str, size_t new_gga_len);
#endif // RDI_ADCP_H
