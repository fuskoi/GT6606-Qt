#ifndef _MEASUREMENT_DATA_STORE_H
#define _MEASUREMENT_DATA_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include <pthread.h>
#include <time.h>
#include "WebSeriver.h"
#include "timer_manager.h"
#include "task_queue.h"
#include <sys/time.h>
// 文件路径定义
#define ADCP_GO_DATA_FILE    "/adcp_go_data.csv"
#define ADCP_BACK_DATA_FILE  "/adcp_back_data.csv"
#define MUDS_DATA_FILE        "/muds_data.csv"
#define ROTATOR_DATA_FILE     "/rotator_data.csv"
#define DOPPLOR_DATA_FILE     "/dopplor_data.csv"
#define MAX_CSV_LINE_SIZE    8192

#pragma pack(push, 1)

// 自动测量数据类型枚举
typedef enum _AUTO_MEASUREMENT_TYPE {
    AUTO_MEASUREMENT_NCS = 0,      // 非接触测流数据
    AUTO_MEASUREMENT_MUDS,         // 自动测沙数据  
    AUTO_MEASUREMENT_ROTATOR,      // 转子自动流量数据
    AUTO_MEASUREMENT_DOPPLOR,      // 单波束ADCP自动流量数据
    AUTO_MEASUREMENT_VE_ADCP,      // 走航ADCP数据
    AUTO_MEASUREMENT_TEMPRATURE,   // 温度数据
    AUTO_MEASUREMENT_TYPE_COUNT,   // 测量类型总数
    AUTO_MEASUREMENT_TYPE_ALL = 0xff // 所有数据
} AUTO_MEASUREMENT_TYPE;

// 测量数据结构定义
typedef struct _NCSSpeedData {
    uint64_t u64GetDataTime;       // 获取数据时间(ms)
    float fSpeed;                   // 流速
    uint8_t u8SingalForce;         // 信号强度
    uint16_t u16Angle;             // 角度
} NCSSpeedData;

typedef struct _SedimentResult {
    uint64_t u64GetDataTime;       // 获取数据时间(ms)
    float fResult;                 // 结果
} SedimentResult;

typedef struct _RotatorResult {
    uint64_t u64GetDataTime;       // 获取数据时间(ms)
    uint32_t u32SignalNum;         // 信号数量
} RotatorResult;

typedef struct _DopplorResult {
    uint64_t u64GetDataTime;       // 获取数据时间(ms)
    float fSpeed;                  // 流速
} DopplorResult;

typedef struct _VE_ADCPResult {
    uint64_t u64GetDataTime;       // 获取数据时间(ms)
    float fAvageDepth;             // 平均深度
    float fAbsoluteSpeed;          // 绝对流速
} VE_ADCPResult;

typedef struct _TemperatureResult {
    uint64_t u64GetDataTime;       // 获取数据时间
    float ftemperature;            // 温度
} TemperatureResult;

// 自动测量数据头
typedef struct _AutoMeasurementHeader {
    AUTO_MEASUREMENT_TYPE type;    // 测量数据类型
    HEX_DATETIME measurementTime;  // 测量时间
    time_t timestamp;              // 时间戳（用于排序）
    time_t acquisitionTime;        // 数据采集时间
} AutoMeasurementHeader;

// 自动测量数据联合体
typedef union _MeasurementData {
    NCSSpeedData ncsData;           // 非接触测流数据
    SedimentResult mudsData;        // 测沙数据
    RotatorResult rotatorData;      // 转子数据
    DopplorResult dopplorData;      // 单波束ADCP数据
    VE_ADCPResult veAdcpData;       // 走航ADCP数据
    TemperatureResult tempData;     // 温度数据
} MeasurementData;

// 链表节点结构
typedef struct _AutoMeasurementNode {
    AutoMeasurementHeader header;  // 数据头信息
    MeasurementData data;          // 具体测量数据
    struct _AutoMeasurementNode* next; // 下一个节点指针
    struct _AutoMeasurementNode* prev; // 上一个节点指针
} AutoMeasurementNode;

// 自动测量数据链表
typedef struct _AutoMeasurementList {
    AutoMeasurementNode* head;     // 链表头
    AutoMeasurementNode* tail;     // 链表尾  
    uint32_t count;               // 节点数量
    AUTO_MEASUREMENT_TYPE type;   // 链表类型
    time_t latestAcquisitionTime; // 最新采集时间
} AutoMeasurementList;

// 全局自动测量数据存储管理器
typedef struct _AutoMeasurementStore {
    AutoMeasurementList lists[AUTO_MEASUREMENT_TYPE_COUNT]; // 各种类型的链表
    pthread_mutex_t mutex;        // 线程安全锁
} AutoMeasurementStore;

// 全局变量声明
extern AutoMeasurementStore g_autoMeasurementStore;



//以下为添加测试记录用
// 测量记录结构（使用AUTO_MEASUREMENT_TYPE）
// 修改 MeasurementRecord 结构体
typedef struct _MeasurementRecord {
    uint32_t record_id;                   // 记录ID
    float horizontal_position;            // 水平位置
    uint8_t depth;                        // 深度
    AUTO_MEASUREMENT_TYPE measurement_type; // 测量类型
    uint32_t start_distance;              // 起点距
    uint32_t water_level;                 // 水位
    uint64_t start_time;                  // 开始时间（毫秒）
    uint64_t end_time;                    // 结束时间（毫秒）
    uint64_t expected_end_time;           // 预期结束时间（毫秒）
    bool data_requested;      // 临时请求标记
    bool data_received;       // 数据是否确认接收
    bool final_data_sent;     // 最终数据是否已发送
    uint8_t request_count;    // 请求次数（防重复）
    struct _MeasurementRecord* next;      // 链表指针
} MeasurementRecord;

// 测量记录管理器
typedef struct _MeasurementRecordManager {
    MeasurementRecord* head;              // 链表头
    MeasurementRecord* tail;              // 链表尾
    uint32_t record_count;                // 记录数量
    uint32_t next_record_id;              // 下一个记录ID
    pthread_mutex_t lock;                 // 线程锁


    // 用于暂存最后一包数据
    struct {
        uint8_t* data_array;              // 暂存的数据数组
        uint32_t data_count;              // 暂存的数据个数
        MeasurementRecord** records;      // 暂存的记录数组
        uint16_t single_data_length;      // 单条数据长度
        uint32_t target_start_distance;   // 目标起点距（最大或最小）
        bool has_cached_data;             // 是否有暂存数据
    } cached_last_packet;
    bool bRequestfinal_data_NCS;            // 请求非接触式最终数据
    bool bRequestfinal_data_MUDS;           // 请求泥沙最终数据
    bool bRequestfinal_data_ROTATOR;        // 请求转子最终数据
    bool bRequestfinal_data_VE_ADCP_GO;     // 请求走航往测量最终数据
    bool bRequestfinal_data_VE_ADCP_BACK;   // 请求走航返测量最终数据
    bool bRequestfinal_data_DOPPLER;        // 请求单点最终数据
    bool bRequestfinal_data_TEMP;           // 请求温度最终数据

    bool bGet_final_data_NCS;               // 获取非接触式最终数据
    bool bGet_final_data_MUDS;              // 获取泥沙最终数据
    bool bGet_final_data_ROTATOR;           // 获取转子最终数据
    bool bGet_final_data_VE_ADCP_GO;        // 获取走航往测量最终数据
    bool bGet_final_data_VE_ADCP_BACK;      // 获取走航返测量最终数据
    bool bGet_final_data_DOPPLER;           // 获取单点最终数据
    bool bGet_final_data_TEMP;              // 获取温度最终数据    
    bool btime_out_flag;                     // 测量数据超
} MeasurementRecordManager;

// 新增命令字
//#define REQUEST_MEASUREMENT_DATA_INNER 0xFFFFAAAB

// 请求测量数据结构
typedef struct _RequestMeasurementData {
    SeriverCommandHead stCommandHead;     // 命令头
    AUTO_MEASUREMENT_TYPE measurement_type; // 测量类型
    uint32_t start_distance;              // 起点距
    uint32_t water_level;                 // 水位
    time_t start_time;                    // 开始时间
    time_t end_time;                      // 结束时间
    float horizontal_position;            // 水平位置
    uint8_t depth;                        // 深度
} RequestMeasurementData;

extern MeasurementRecordManager g_measurementRecordManager;


// 在 ReportSensorData 结构中添加包序号信息
typedef struct _ReportSensorData {
    uint8_t u8Source;
    uint8_t u8Dest;
    uint32_t u32SensorType;            // 传感器类型
    uint32_t u32DataCount;             // 数据个数
    uint16_t u16SingleDataLength;      // 单个数据长度
    uint8_t isTotalData;               // 是否为总数据
    uint16_t u16TotalPackets;          // 总包数 - 新增
    uint16_t u16CurrentPacketIndex;    // 当前包序号 - 新增 (从1开始)
    // 数据1-数据n 变长部分
} ReportSensorData;

// 上报传感器数据函数声明
// ADCP文件读取上下文
typedef struct _ADCPFileReadContext {
    FILE* file;                     // 文件指针
    bool is_go_measurement;         // 是否是往测量
    uint32_t total_lines;           // 总行数
    uint32_t current_line;          // 当前读取到的行号
    uint32_t total_packets;         // 总包数
    uint32_t current_packet;        // 当前包序号（从1开始）
} ADCPFileReadContext;




// 断面流量计算结果
// 断面流量计算结果
typedef struct _ADCPDischargeResult {
    float total_discharge;        // 总流量（m³/s）
    float average_velocity;       // 断面平均流速（cm/s）
    uint32_t max_velocity;           // 最大流速（cm/s）- 新增
    float cross_sectional_area;   // 过水断面面积（m²）
    uint32_t measurement_count;      // 测点数
    uint32_t start_distance_min;     // 最小起点距
    uint32_t start_distance_max;     // 最大起点距
    float water_depth_min;        // 最小水深
    float water_depth_max;        // 最大水深
    float water_depth_average;    // 平均水深（m）
    bool is_go_measurement;          // 是否是往测量
    uint64_t calculation_time;       // 计算时间

    double blind_zone_start_discharge;  // 起点盲区流量（m³/s）
    double blind_zone_end_discharge;    // 终点盲区流量（m³/s）
    double blind_zone_total_discharge;  // 盲区总流量（m³/s）
} ADCPDischargeResult;

// 测点数据（用于流量计算）
typedef struct _MeasurementPoint {
    uint32_t start_distance;        // 起点距（cm）
    uint32_t water_depth;           // 水深（cm）
    uint32_t velocity;              // 流速（cm/s）
} MeasurementPoint;

/**
 * ADCP数据集合结构体
 */
typedef struct {
    ADCP_DATA_DETAIL* data;
    uint32_t count;
    uint32_t capacity;
    uint32_t corrected_depth_count;
    uint32_t corrected_velocity_count;
} ADCPDataCollection;



extern ADCPDischargeResult g_discharge_result_GO  ;
extern ADCPDischargeResult g_discharge_result_BACK ;


// 在文件开头添加


// 添加ADCP超时管理器结构体
typedef struct {
    pthread_t timeout_thread_id;
    bool timeout_active;
    bool is_go_measurement;
    uint32_t timeout_seconds;
    uint32_t received_packets;
    uint32_t expected_packets;
    pthread_mutex_t timeout_mutex;
} ADCPTimeoutManager;

// 通用的超时管理器结构体
typedef struct {
    pthread_t timeout_thread_id;
    bool timeout_active;
    AUTO_MEASUREMENT_TYPE measurement_type;  // 测量类型
    uint32_t timeout_seconds;                // 超时时间（秒）
    uint32_t received_packets;               // 已接收包数
    uint32_t expected_packets;               // 期望总包数
    uint64_t last_received_time;             // 最后接收时间
    pthread_mutex_t timeout_mutex;
} TimeoutManager;


// 添加数据结构用于文件存储
typedef struct {
    uint32_t start_distance;   // 起点距
    uint32_t water_level;      // 水位
    HEX_DATETIME start_time;   // 开始时间
    uint8_t depth;            // 深度
    uint32_t value;           // 测量值（含沙量、流速等）
    uint64_t timestamp;       // 时间戳
} MUDSFileData;

typedef struct {
    uint32_t start_distance;   // 起点距
    uint32_t water_level;      // 水位
    HEX_DATETIME start_time;   // 开始时间
    uint16_t speed;           // 流速
    uint8_t signal_intensity; // 信号强度
    uint8_t cv;               // 系数
    uint8_t depth;            // 深度
    uint64_t timestamp;       // 时间戳
} DOPPLORFileData;

typedef struct {
    uint32_t start_distance;   // 起点距
    uint32_t water_level;      // 水位
    HEX_DATETIME start_time;   // 开始时间
    uint16_t speed;           // 流速
    uint8_t duration;         // 历时
    uint16_t signal_num;      // 信号数
    uint8_t depth;            // 深度
    uint64_t timestamp;       // 时间戳
} ROTATORFileData;






#pragma pack(pop)



struct tm timestamp_to_tm(uint64_t u64time_ms);

/**
 * @brief 初始化自动测量数据存储系统
 * @return 成功返回0,失败返回-1
 */
int InitAutoMeasurementStore(void);

/**
 * @brief 清理自动测量数据存储系统
 */
void CleanupAutoMeasurementStore(void);

// 添加测量数据函数
int AddNCSMeasurement(const NCSSpeedData *pData, const HEX_DATETIME *stTime);

int AddMudsMeasurement(const SedimentResult* pData,const HEX_DATETIME* stTime);

int AddRotatorMeasurement(const RotatorResult* pData,const HEX_DATETIME* stTime);

int AddADCPMeasurement(const DopplorResult* pData,const HEX_DATETIME* stTime);

int AddVEADCPMeasurement(const VE_ADCPResult* pData,const HEX_DATETIME* stTime);

int AddTemperatureMeasurement(const TemperatureResult* pData,const HEX_DATETIME* stTime);

// 查询函数
int GetAllAutoMeasurementsByType(AUTO_MEASUREMENT_TYPE type, AutoMeasurementNode** ppDataArray, uint32_t* pCount);

int GetAutoMeasurementsByTimeRange(AUTO_MEASUREMENT_TYPE type, time_t startTime,time_t endTime,AutoMeasurementNode** ppDataArray,uint32_t* pCount);





// 删除函数
int DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_TYPE type);

// 工具函数

// 测量记录管理函数
int init_measurement_record_manager(void);
MeasurementRecord* create_measurement_record(float horizontal_pos, uint8_t depth, AUTO_MEASUREMENT_TYPE measurement_type,uint32_t start_distance, uint32_t water_level);
int add_measurement_record(MeasurementRecord* record);
int create_measurement_records_from_element_mask(float horizontal_pos, uint8_t depth,uint32_t element_mask, uint32_t start_distance, uint32_t water_level, const MEASURETIME* measure_time);

int set_measurement_expected_end_time(AUTO_MEASUREMENT_TYPE measurement_type, uint64_t measure_time_ms);



// 工具函数
AUTO_MEASUREMENT_TYPE element_to_measurement_type(uint32_t element);
uint32_t measurement_type_to_element(AUTO_MEASUREMENT_TYPE measurement_type);
uint32_t get_measure_time_by_type(AUTO_MEASUREMENT_TYPE measurement_type, const MEASURETIME* measure_time);

// 测量记录管理函数（新增）
int update_measurement_end_time_by_element_mask(uint32_t element_mask, uint64_t end_time);

// 数据查询函数（返回特定类型的数据数组）
void* GetMeasurementsDataByTimeRange(AUTO_MEASUREMENT_TYPE type, uint64_t start_time_ms, uint64_t end_time_ms, uint32_t* count);

void* GetAllMeasurementsDataByType(AUTO_MEASUREMENT_TYPE type, uint32_t* count);

// 数据释放函数
void FreeMeasurementsData(AUTO_MEASUREMENT_TYPE type, void* data_array);

// 内部工具函数



ELEMENT_SERI measurement_type_to_sensor_type(AUTO_MEASUREMENT_TYPE measurement_type);

uint16_t get_single_data_length(AUTO_MEASUREMENT_TYPE measurement_type);
int send_sensor_data_packet(const ReportSensorData *report_data, const void *data_array, uint8_t source, uint8_t dest);

int ReportSensorDataByTimeRange(AUTO_MEASUREMENT_TYPE measurement_type,uint64_t start_time_ms,uint64_t end_time_ms);

void reportSensorbyTimerangeTask(void *arg);



int ReportAllSensorDataByType(uint32_t element_type);

void ReportAllSensorDataTask(void *arg);

void ProcessFinalSensorData(AUTO_MEASUREMENT_TYPE measurement_type, uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

MeasurementRecord *FindMeasurementRecordByStartDistance(AUTO_MEASUREMENT_TYPE type, uint32_t start_distance);

void ProcessSingleSensorData(AUTO_MEASUREMENT_TYPE measurement_type, uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);


void ProcessFinalNCSData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

void ProcessFinalMudsData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

void ProcessFinalRotatorData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

void ProcessFinalDopplerData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

void ProcessFinalVEADCPData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length, uint8_t head_flag);


void StopADCPTimeoutTimer(bool is_go_measurement);

void ProcessADCPTimeout(bool is_go_measurement);

int InitADCPTimeoutManager(void);

void HandleReceivedSensorData(uint8_t *packet_data, uint32_t packet_length);

MeasurementRecord *FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_TYPE type, uint64_t u64GetDataTime);

int MarkMeasurementRecordAsRequested(MeasurementRecord *record);

int SendSingleMeasurementData(MeasurementRecord *record, void *single_data, AUTO_MEASUREMENT_TYPE type);

int ReadADCPDataFromFileToMemory(bool is_go_measurement, ADCPDataCollection *collection);

void ValidateADCPDataInMemory(ADCPDataCollection *collection);

int compare_adcp_data_by_distance_asc(const void *a, const void *b);

int compare_adcp_data_by_distance_desc(const void *a, const void *b);

int SendADCPDataFromMemory(ADCPDataCollection *collection, bool is_go_measurement);

void FreeADCPDataFromMemory(ADCPDataCollection *collection);

void CleanupAllRequestedRecordsAfterCompletion(void);

void verify_struct_sizes(void);


int InitADCPFileStorage(void);
int SaveADCPDataToFile(bool is_go_measurement, uint32_t start_distance, uint16_t depth, uint16_t speed);
int ClearADCPDataFile(bool is_go_measurement);
int ProcessAndSaveVEADCPFinalData(uint8_t* data_array, uint32_t data_count, 
                                  uint16_t single_data_length, bool is_go_measurement);
int ReadNextADCPDataPacketWithValidation(ADCPFileReadContext *context, ADCP_DATA_DETAIL *buffer, uint32_t max_count, uint32_t *corrected_depth_count, uint32_t *corrected_velocity_count);
//int SendADCPDataFromFileWithValidation(bool is_go_measurement);
int SendAllADCPDataFromFiles(void);
ADCPFileReadContext* OpenADCPFileForSending(bool is_go_measurement);
void CloseADCPFile(ADCPFileReadContext* context);
uint8_t GetHeadFlagForPacket(uint32_t current_packet, uint32_t total_packets);

int compare_uint16(const uint16_t *a, const uint16_t *b);

// 流量计算相关函数
ADCPDischargeResult CalculateADCPDischarge(bool is_go_measurement);
int CalculateDischargeFromFile(bool is_go_measurement, ADCPDischargeResult* result);
uint16_t find_nearby_velocity(MeasurementPoint *points, uint32_t count, uint32_t index, uint32_t window);
uint16_t calculate_weighted_velocity(MeasurementPoint *points, uint32_t count, uint32_t index);
bool is_low_velocity_outlier(MeasurementPoint *points, uint32_t count, uint32_t index, double avg_velocity);
double CalculateSectionalFlow(uint32_t start_distance1, uint32_t start_distance2,
                              uint32_t depth1, uint32_t depth2,
                              uint32_t velocity1, uint32_t velocity2);
void PrintDischargeResult(const ADCPDischargeResult* result);

void ProcessVEADCPFileDataTask(void *arg);


#endif /* _MEASUREMENT_DATA_STORE_H */

int SaveMudsDataToFile(uint32_t start_distance, uint32_t water_level, HEX_DATETIME *start_time, uint8_t depth, uint32_t value, uint64_t timestamp);

int SaveDopplorDataToFile(uint32_t start_distance, uint32_t water_level, HEX_DATETIME *start_time, uint16_t speed, uint8_t signal_intensity, uint8_t cv, uint8_t depth, uint64_t timestamp);

int SaveRotatorDataToFile(uint32_t start_distance, uint32_t water_level, HEX_DATETIME *start_time, uint16_t speed, uint8_t duration, uint16_t signal_num, uint8_t depth, uint64_t timestamp);

int ProcessAndSaveMudsFinalData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

int ProcessAndSaveDopplorFinalData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

int ProcessAndSaveRotatorFinalData(uint8_t *data_array, uint32_t data_count, uint16_t single_data_length);

int SendMudsDataFromFile(void);

int SendDopplorDataFromFile(void);

int SendRotatorDataFromFile(void);

int ClearDataFile(const char *filename);

void StartGenericTimeoutTimer(TimeoutManager *manager, AUTO_MEASUREMENT_TYPE type);

void StopGenericTimeoutTimer(TimeoutManager *manager);

void UpdateGenericTimeoutTimer(TimeoutManager *manager, uint16_t current_packet, uint16_t total_packets);
