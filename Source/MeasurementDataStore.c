#include "MeasurementDataStore.h"
#include <stdlib.h>
// 在文件开头添加必要的头文件
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>
#include <string.h>
#include <stdio.h>
#include "zigbee_Data_proc.h"
#include "sensor_proc.h"
#include "CRC.h"
#include "send_queue.h"
#include "WebSeriver.h"
// 全局自动测量数据存储
AutoMeasurementStore g_autoMeasurementStore;


static ADCPTimeoutManager g_adcp_timeout_manager_go = {0};
static ADCPTimeoutManager g_adcp_timeout_manager_back = {0};
static TimeoutManager g_muds_timeout_manager = {0};
static TimeoutManager g_rotator_timeout_manager = {0};
static TimeoutManager g_dopplor_timeout_manager = {0};

// 全局互斥锁保护文件访问
static pthread_mutex_t g_adcp_file_mutex = PTHREAD_MUTEX_INITIALIZER;
char * pDataTypeName[] = {"AUTO_MEASUREMENT_NCS", "MEASUREMENT_MUDS", "MEASUREMENT_ROTATOR", "MEASUREMENT_DOPPLOR", "MEASUREMENT_VE_ADCP", "MEASUREMENT_TEMPRATURE"};
ADCPDischargeResult g_discharge_result_GO  = {0};
ADCPDischargeResult g_discharge_result_BACK = {0};
// HEX时间转换为time_t
static time_t HEXTimeToTimeT(const HEX_DATETIME* hexTime) {
    struct tm timeInfo;
    memset(&timeInfo, 0, sizeof(timeInfo));
    
    // HEX时间转换
    timeInfo.tm_year = hexTime->u8Year + 100; // 从2000年开始
    timeInfo.tm_mon = hexTime->u8Month - 1;
    timeInfo.tm_mday = hexTime->u8Day;
    timeInfo.tm_hour = hexTime->u8Hour;
    timeInfo.tm_min = hexTime->u8Minutes;
    timeInfo.tm_sec = hexTime->u8Second;
    
    return mktime(&timeInfo);
}
/**
 * @brief 将clock_gettime获取的时间戳转换为struct tm结构体
 * @param u64time_ms 毫秒级时间戳（从clock_gettime(CLOCK_REALTIME)获取）
 * @return 成功返回对应的struct tm结构体,失败返回全0的结构体
 */
struct tm timestamp_to_tm(uint64_t u64time_ms) {
    struct tm result = {0};
    
    if (u64time_ms == 0) {
        return result; // 返回全0结构体表示错误
    }
    
    // 将毫秒转换为秒
    time_t seconds = (time_t)(u64time_ms / 1000);
    
    // 转换为本地时间
    struct tm *timeinfo = localtime(&seconds);
    if (timeinfo == NULL) {
        return result; // 返回全0结构体表示错误
    }
    
    // 复制时间信息到结果结构体
    result = *timeinfo;
    
    return result;
}

// 创建新节点
static AutoMeasurementNode* CreateAutoMeasurementNode(AUTO_MEASUREMENT_TYPE type,const HEX_DATETIME* stTime) {
    AutoMeasurementNode* newNode = (AutoMeasurementNode*)malloc(sizeof(AutoMeasurementNode));
    if (!newNode) {
        return NULL;
    }
    
    memset(newNode, 0, sizeof(AutoMeasurementNode));
    
    newNode->header.type = type;

    newNode->header.acquisitionTime = time(NULL); // 设置采集时间为当前时间
    
    // 复制时间信息
    if (stTime) 
    {
        memcpy(&newNode->header.measurementTime, stTime, sizeof(HEX_DATETIME));
        newNode->header.timestamp = HEXTimeToTimeT(stTime);
    } 
    else 
    {
        // 如果没有提供时间,使用当前时间
        newNode->header.timestamp = time(NULL);
    }
    
    newNode->next = NULL;
    newNode->prev = NULL;
    
    return newNode;
}

// 向链表添加节点
static int AddNodeToAutoList(AutoMeasurementList* list, AutoMeasurementNode* newNode) {
    if (!list || !newNode) {
        return -1;
    }
    
    if (list->head == NULL) {
        // 空链表
        list->head = newNode;
        list->tail = newNode;
    } else {
        // 添加到链表尾部
        list->tail->next = newNode;
        newNode->prev = list->tail;
        list->tail = newNode;
    }
    
    list->count++;
    
    // 更新最新采集时间
    if (newNode->header.acquisitionTime > list->latestAcquisitionTime) 
    {
        list->latestAcquisitionTime = newNode->header.acquisitionTime;
    }
    
    return 0;
}


int InitAutoMeasurementStore(void) {
    // 清零整个自动测量存储结构体
    memset(&g_autoMeasurementStore, 0, sizeof(g_autoMeasurementStore));
    
    // 初始化各个链表
    for (int i = 0; i < AUTO_MEASUREMENT_TYPE_COUNT; i++) {
        g_autoMeasurementStore.lists[i].type = (AUTO_MEASUREMENT_TYPE)i;
        g_autoMeasurementStore.lists[i].head = NULL;
        g_autoMeasurementStore.lists[i].tail = NULL;
        g_autoMeasurementStore.lists[i].count = 0;
        g_autoMeasurementStore.lists[i].latestAcquisitionTime = 0;
    }
    
    // 初始化互斥锁
    if (pthread_mutex_init(&g_autoMeasurementStore.mutex, NULL) != 0) {
        return -1;
    }
    // 初始化ADCP超时管理器
    if (InitADCPTimeoutManager() != 0) {
        LOG(LOG_ERROR, "Failed to initialize ADCP timeout manager");
        return -1;
    }
    
    return 0;
}

void CleanupAutoMeasurementStore(void) {
    pthread_mutex_lock(&g_autoMeasurementStore.mutex);
    
    // 清理所有链表
    for (int i = 0; i < AUTO_MEASUREMENT_TYPE_COUNT; i++) {
        AutoMeasurementNode* current = g_autoMeasurementStore.lists[i].head;
        while (current) {
            AutoMeasurementNode* next = current->next;
            free(current);
            current = next;
        }
        g_autoMeasurementStore.lists[i].head = NULL;
        g_autoMeasurementStore.lists[i].tail = NULL;
        g_autoMeasurementStore.lists[i].count = 0;
        g_autoMeasurementStore.lists[i].latestAcquisitionTime = 0;
    }


     // 停止所有超时定时器
     StopADCPTimeoutTimer(true);
     StopADCPTimeoutTimer(false);


    LOG(LOG_DEBUG, "CleanupAutoMeasurementStore");
    pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
    pthread_mutex_destroy(&g_autoMeasurementStore.mutex);
}



// 通用的添加自动测量数据函数
// 通用的添加自动测量数据函数
static int AddAutoMeasurementData(AUTO_MEASUREMENT_TYPE type,const void* pData,size_t dataSize,const HEX_DATETIME* stTime) {
    if (!pData) {
        return -1;
    }
    
    pthread_mutex_lock(&g_autoMeasurementStore.mutex);
    
    // 创建新节点
    AutoMeasurementNode* newNode = CreateAutoMeasurementNode(type, stTime);
    if (!newNode) {
        pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
        return -1;
    }
    
    // 复制数据
    memcpy(&newNode->data, pData, dataSize);
    
    // 添加到对应类型的链表
    int result = AddNodeToAutoList(&g_autoMeasurementStore.lists[type], newNode);
    if(result == 0)
    {
        
        LOG(LOG_DEBUG, "After add, type=%s, list count=%u", pDataTypeName[type], g_autoMeasurementStore.lists[type].count);

        // 将时间戳转换为年月日时分秒格式
        time_t timestamp = newNode->header.timestamp;
        struct tm *timeinfo = localtime(&timestamp);
        if (timeinfo) 
        {
            LOG(LOG_DEBUG, "AddAutoMeasurementData: type=%s, time=%04d-%02d-%02d %02d:%02d:%02d", 
                pDataTypeName[type], 
                timeinfo->tm_year + 1900,  // 年份从1900开始
                timeinfo->tm_mon + 1,      // 月份从0开始
                timeinfo->tm_mday,         // 日
                timeinfo->tm_hour,         // 时
                timeinfo->tm_min,          // 分
                timeinfo->tm_sec);         // 秒
        } 
        else {
            LOG(LOG_DEBUG, "AddAutoMeasurementData: type=%s, timestamp=%llu", pDataTypeName[type],  newNode->header.timestamp);
        }

    }
    pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
    return result;
}
// 使用新数据结构的添加函数
int AddNCSMeasurement(const NCSSpeedData* pData, const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_NCS, pData, sizeof(NCSSpeedData),stTime);
}

int AddMudsMeasurement(const SedimentResult* pData,const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_MUDS, pData, sizeof(SedimentResult),stTime);
}

int AddRotatorMeasurement(const RotatorResult* pData,const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_ROTATOR, pData, sizeof(RotatorResult),stTime);
}

int AddADCPMeasurement(const DopplorResult* pData,const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_DOPPLOR, pData, sizeof(DopplorResult),stTime);
}

int AddVEADCPMeasurement(const VE_ADCPResult* pData,const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_VE_ADCP, pData, sizeof(VE_ADCPResult),stTime);
}

int AddTemperatureMeasurement(const TemperatureResult* pData,const HEX_DATETIME* stTime) {
    return AddAutoMeasurementData(AUTO_MEASUREMENT_TEMPRATURE, pData, sizeof(TemperatureResult),stTime);
}

int GetAllAutoMeasurementsByType(AUTO_MEASUREMENT_TYPE type, 
                                AutoMeasurementNode** ppDataArray, 
                                uint32_t* pCount) {
    // 检查输入参数有效性
    if (!ppDataArray || !pCount) {
        return -1;
    }
    
    // 加锁保护共享数据访问
    pthread_mutex_lock(&g_autoMeasurementStore.mutex);
    
    // 获取指定类型的测量数据列表
    AutoMeasurementList* list = &g_autoMeasurementStore.lists[type];
    *pCount = list->count;
    
    // 如果列表为空,直接返回成功
    if (list->count == 0) 
    {
        *ppDataArray = NULL;
        pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
        LOG(LOG_DEBUG, "GetAllAutoMeasurementsByType: type=%s, count=0", pDataTypeName[type]);
        return 0;
    }
    LOG(LOG_DEBUG, "GetAllAutoMeasurementsByType: type=%s, list head=%p, tail=%p, count=%u",
        pDataTypeName[type], list->head, list->tail, list->count);
    
    // 分配内存存储所有节点
    AutoMeasurementNode* dataArray = (AutoMeasurementNode*)malloc(sizeof(AutoMeasurementNode) * list->count);
    if (!dataArray) {
        pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
        return -1;
    }
    
    // 复制节点数据
    AutoMeasurementNode* current = list->head;
    uint32_t index = 0;
    while (current) {
        LOG(LOG_DEBUG, "Node %p, next=%p, timestamp=%ld", current, current->next, current->header.timestamp);
        memcpy(&dataArray[index], current, sizeof(AutoMeasurementNode));
        // 清空指针,避免外部误操作
        dataArray[index].next = NULL;
        dataArray[index].prev = NULL;
        current = current->next;
        index++;
    }
    
    *ppDataArray = dataArray;
    // 解锁并返回成功
    pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
    return 0;
}

int GetAutoMeasurementsByTimeRange(AUTO_MEASUREMENT_TYPE type,time_t startTime,time_t endTime,AutoMeasurementNode** ppDataArray,uint32_t* pCount) {
    if (!ppDataArray || !pCount) {
        return -1;
    }
    
    pthread_mutex_lock(&g_autoMeasurementStore.mutex);
    
    AutoMeasurementList* list = &g_autoMeasurementStore.lists[type];
    uint32_t matchCount = 0;
    
    // 第一次遍历计算匹配数量
    AutoMeasurementNode* current = list->head;
    while (current) {
        if (current->header.timestamp >= startTime && current->header.timestamp <= endTime) {
            matchCount++;
        }
        current = current->next;
    }
    
    *pCount = matchCount;
    
    if (matchCount == 0) {
        *ppDataArray = NULL;
        pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
        return 0;
    }
    
    // 分配内存
    AutoMeasurementNode* dataArray = (AutoMeasurementNode*)malloc(sizeof(AutoMeasurementNode) * matchCount);
    if (!dataArray) {
        pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
        return -1;
    }
    
    // 第二次遍历复制数据
    current = list->head;
    uint32_t index = 0;
    while (current) {
        if (current->header.timestamp >= startTime && current->header.timestamp <= endTime) {
            memcpy(&dataArray[index], current, sizeof(AutoMeasurementNode));
            dataArray[index].next = NULL;
            dataArray[index].prev = NULL;
            index++;
        }
        current = current->next;
    }
    
    *ppDataArray = dataArray;
    pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
    return 0;
}





int DeleteAllAutoMeasurementsByType(AUTO_MEASUREMENT_TYPE type) {
    pthread_mutex_lock(&g_autoMeasurementStore.mutex);
    
    AutoMeasurementList* list = &g_autoMeasurementStore.lists[type];
    uint32_t deletedCount = list->count;
    
    AutoMeasurementNode* current = list->head;
    while (current) 
    {
        AutoMeasurementNode* next = current->next;
        free(current);
        current = next;
    }
    
    list->head = NULL;
    list->tail = NULL;
    list->count = 0;
    list->latestAcquisitionTime = 0;
    
    pthread_mutex_unlock(&g_autoMeasurementStore.mutex);
    LOG(LOG_DEBUG,"Deleted %d measurements of type %s", deletedCount, pDataTypeName[type]);
    return deletedCount;
}









//以下为添加测试记录用

// 全局测量记录管理器
MeasurementRecordManager g_measurementRecordManager = {
    .head = NULL,
    .tail = NULL,
    .record_count = 0,
    .next_record_id = 1,
    .btime_out_flag = false
};


/**
 * 要素类型到测量类型的映射
 */
AUTO_MEASUREMENT_TYPE element_to_measurement_type(uint32_t element) 

{
    if (element & NCS) 
    {
        return AUTO_MEASUREMENT_NCS;
    } 
    else if (element & ROTATOR) 
    {
        return AUTO_MEASUREMENT_ROTATOR;
    } 
    else if (element & ADCP) 
    {
        return AUTO_MEASUREMENT_DOPPLOR;
    } 
    else if (element & MUDS) 
    {
        return AUTO_MEASUREMENT_MUDS;
    } 
    else if (element & VE_ADCP) 
    {
        // VE_ADCP 映射到 ADCP 或者根据需要单独处理
        return AUTO_MEASUREMENT_VE_ADCP;
    } 
    else if(element & TEMPRATURE)
    {
        return AUTO_MEASUREMENT_TEMPRATURE;
    }
    else 
    {
        LOG(LOG_WARNING, "Unknown element type: 0x%08X, default to NCS", element);
        return AUTO_MEASUREMENT_NCS;
    }
}

/**
 * 测量类型到要素类型的反向映射
 */
uint32_t measurement_type_to_element(AUTO_MEASUREMENT_TYPE measurement_type) {
    switch (measurement_type) {
        case AUTO_MEASUREMENT_NCS:
            return NCS;
        case AUTO_MEASUREMENT_ROTATOR:
            return ROTATOR;
        case AUTO_MEASUREMENT_DOPPLOR:
            return ADCP;
        case AUTO_MEASUREMENT_MUDS:
            return MUDS;
        case AUTO_MEASUREMENT_VE_ADCP:
            return VE_ADCP;
        default:
            LOG(LOG_WARNING, "Unknown measurement type: %d, default to NCS", measurement_type);
            return NCS;
    }
}


/**
 * 获取测量时间的配置值
 */
uint32_t get_measure_time_by_type(AUTO_MEASUREMENT_TYPE measurement_type, const MEASURETIME* measure_time) {
    switch (measurement_type) {
        case AUTO_MEASUREMENT_NCS:
            return measure_time->u16Ncs;
        case AUTO_MEASUREMENT_ROTATOR:
            return measure_time->u16Rotator;
        case AUTO_MEASUREMENT_DOPPLOR:
            return measure_time->u16Adcp;
        case AUTO_MEASUREMENT_MUDS:
            return measure_time->u16Muds;
        case AUTO_MEASUREMENT_TEMPRATURE:
            return measure_time->u16temperature;
        default:
            LOG(LOG_WARNING, "Unknown measurement type for time: %d, using default", measurement_type);
            return 60; // 默认60秒
    }
}


/**
 * 初始化测量记录管理器
 */
int init_measurement_record_manager(void) {
    if (pthread_mutex_init(&g_measurementRecordManager.lock, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize measurement record manager mutex");
        return -1;
    }
    verify_struct_sizes();  // 添加验证
    return 0;
}

/**
 * 创建新的测量记录
 */
// MeasurementDataStore.c 中的 create_measurement_record 函数
MeasurementRecord* create_measurement_record(float horizontal_pos, uint8_t depth, AUTO_MEASUREMENT_TYPE measurement_type,uint32_t start_distance, uint32_t water_level) 
{
    // 使用 calloc 分配内存并清零
    MeasurementRecord* record = (MeasurementRecord*)calloc(1, sizeof(MeasurementRecord));
    if (!record) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for measurement record");
        return NULL;
    }

    record->record_id = g_measurementRecordManager.next_record_id++;
    record->horizontal_position = horizontal_pos;
    record->depth = depth;
    record->measurement_type = measurement_type;
    record->start_distance = start_distance;
    record->water_level = water_level;
    record->start_time = getCurrentTimeMs();

    // 以下字段已被 calloc 初始化为 0,但为了清晰可以显式设置
    record->end_time = 0;
    record->expected_end_time = 0;
    record->data_requested = false;
    record->data_received = false;
    record->final_data_sent = false;
    record->request_count = 0;
    record->next = NULL;

    // 将开始时间转换为可读格式
    char start_time_str[32];
    FormatTimeMsToString(record->start_time, start_time_str, sizeof(start_time_str));

    LOG(LOG_DEBUG, "Created measurement record ID: %u, Type: %s, StartDist: %u, WaterLevel: %u,depth: %u, StartTime: %s", 
    record->record_id, pDataTypeName[measurement_type], start_distance, water_level,depth, start_time_str);

    return record;
}

/**
 * 添加测量记录到管理器
 */
int add_measurement_record(MeasurementRecord* record) {
    if (!record) return -1;
    
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    if (g_measurementRecordManager.head == NULL) {
        g_measurementRecordManager.head = record;
        g_measurementRecordManager.tail = record;
    } else {
        g_measurementRecordManager.tail->next = record;
        g_measurementRecordManager.tail = record;
    }
    
    g_measurementRecordManager.record_count++;
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    //LOG(LOG_DEBUG, "Added measurement record ID: %u, Type: %s", record->record_id, pDataTypeName[record->measurement_type] );
    
    return 0;
}

/**
 * 更新测量记录的结束时间
 */

/**
 * 设置测量记录的预期结束时间
 */
int set_measurement_expected_end_time(AUTO_MEASUREMENT_TYPE measurement_type, uint64_t measure_time_ms) {
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    MeasurementRecord* current = g_measurementRecordManager.head;
    bool found = false;
    
    // 查找最近一个相同测量类型且未设置结束时间的记录
    while (current) {
        if (current->measurement_type == measurement_type && current->end_time == 0) {
            current->expected_end_time = current->start_time + measure_time_ms;
            found = true;
            
            // 将预期结束时间转换为可读格式
            char expected_end_time_str[32];
            FormatTimeMsToString(current->expected_end_time, expected_end_time_str, sizeof(expected_end_time_str));
            
            LOG(LOG_DEBUG, "Set expected end time for record ID: %u,type :%s, expected end time: %s", 
                current->record_id, pDataTypeName[measurement_type],expected_end_time_str);
            break;
        }
        current = current->next;
    }
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    if (!found) {
        LOG(LOG_WARNING, "No active measurement record found for type: %d", measurement_type);
        return -1;
    }
    
    return 0;
}
/**
 * 根据要素掩码创建多个测量记录
 */
/**
 * 根据要素掩码创建多个测量记录
 */
int create_measurement_records_from_element_mask(float horizontal_pos, uint8_t depth, uint32_t element_mask, uint32_t start_distance, uint32_t water_level, const MEASURETIME* measure_time) 
{
    int record_count = 0;

    // 检查每个要素位并创建对应的记录
    if (element_mask & NCS) 
    {
        MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_NCS, start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            // 将秒转换为毫秒
            uint64_t measure_time_ms = get_measure_time_by_type(AUTO_MEASUREMENT_NCS, measure_time) * 1500;
            set_measurement_expected_end_time(AUTO_MEASUREMENT_NCS, measure_time_ms);
            record_count++;
        }
    }

    if (element_mask & ROTATOR) 
    {
        MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_ROTATOR, start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            uint64_t measure_time_ms = get_measure_time_by_type(AUTO_MEASUREMENT_ROTATOR, measure_time) * 1500;
            set_measurement_expected_end_time(AUTO_MEASUREMENT_ROTATOR, measure_time_ms);
            record_count++;
        }
    }

    if (element_mask & ADCP) 
    {
    MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_DOPPLOR,  start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            uint64_t measure_time_ms = get_measure_time_by_type(AUTO_MEASUREMENT_DOPPLOR, measure_time) * 1500;
            set_measurement_expected_end_time(AUTO_MEASUREMENT_DOPPLOR, measure_time_ms);
            record_count++;
        }
    }

    if (element_mask & MUDS) 
    {
        MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_MUDS, start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            uint64_t measure_time_ms = get_measure_time_by_type(AUTO_MEASUREMENT_MUDS, measure_time) * 1500;
            set_measurement_expected_end_time(AUTO_MEASUREMENT_MUDS, measure_time_ms);
            record_count++;
        }
    }

    if (element_mask & TEMPRATURE) 
    {
        MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_TEMPRATURE, start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            uint64_t measure_time_ms = get_measure_time_by_type(AUTO_MEASUREMENT_TEMPRATURE, measure_time) * 1500;
            set_measurement_expected_end_time(AUTO_MEASUREMENT_TEMPRATURE, measure_time_ms);
            record_count++;
        }
    }

    if (element_mask & VE_ADCP) {
        MeasurementRecord* record = create_measurement_record(horizontal_pos, depth, AUTO_MEASUREMENT_VE_ADCP,  start_distance, water_level);
        if (record) 
        {
            add_measurement_record(record);
            record_count++;
        }
    }

    LOG(LOG_DEBUG, "Created %d measurement records from element mask: 0x%08X", 
    record_count, element_mask);

    return record_count;
}



/**
 * 根据要素掩码更新测量记录的结束时间
 */
int update_measurement_end_time_by_element_mask(uint32_t element_mask, uint64_t end_time_ms) {
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    MeasurementRecord* current = g_measurementRecordManager.head;
    int updated_count = 0;
    
    // 查找所有匹配要素掩码且未设置结束时间的记录
    while (current) 
    {
        uint32_t record_element = measurement_type_to_element(current->measurement_type);
        if ((element_mask & record_element) && current->end_time == 0) 
        {
            current->end_time = end_time_ms;
            updated_count++;
            
            // 将结束时间转换为可读格式
            char end_time_str[32];
            FormatTimeMsToString(current->end_time, end_time_str, sizeof(end_time_str));
            
            LOG(LOG_DEBUG, "Updated measurement record ID: %u with end time: %s", 
                current->record_id, end_time_str);
        }
        current = current->next;
    }
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    if (updated_count == 0) {
        LOG(LOG_WARNING, "No active measurement records found for element mask: 0x%08X", element_mask);
        return -1;
    }
    
    LOG(LOG_DEBUG, "Updated %d measurement records with end time", updated_count);
    return updated_count;
}


/**
 * 根据时间段获取测量数据
 * 返回特定类型的数据数组,调用者需要负责释放内存
 */
/**
 * 根据时间段获取测量数据
 * 返回特定类型的数据数组,调用者需要负责释放内存
 */
// 修改 GetMeasurementsDataByTimeRange 函数支持毫秒级
void* GetMeasurementsDataByTimeRange(AUTO_MEASUREMENT_TYPE type, uint64_t start_time_ms, uint64_t end_time_ms, uint32_t* count) {
    AutoMeasurementNode* node_array = NULL;
    uint32_t node_count = 0;
    
    // 将毫秒转换为秒
    time_t start_time_sec = start_time_ms / 1000;
    time_t end_time_sec = end_time_ms / 1000;
    // 将毫秒级时间戳转换为可读格式
    char start_time_str[32], end_time_str[32];
    FormatTimeMsToString(start_time_ms, start_time_str, sizeof(start_time_str));
    FormatTimeMsToString(end_time_ms, end_time_str, sizeof(end_time_str));
    LOG(LOG_DEBUG,"START TIME SEC: %ld,END TIME SEC: %ld,time range: %s - %s",start_time_sec,end_time_sec,start_time_str, end_time_str);
    // 获取时间段内的节点数据
    int result = GetAutoMeasurementsByTimeRange(type, start_time_sec, end_time_sec, &node_array, &node_count);
    if (result != 0 || node_count == 0) 
    {
        // 将毫秒级时间戳转换为可读格式
        char start_time_str[32], end_time_str[32];
        FormatTimeMsToString(start_time_ms, start_time_str, sizeof(start_time_str));
        FormatTimeMsToString(end_time_ms, end_time_str, sizeof(end_time_str));
        
        LOG(LOG_DEBUG, "No measurement data found for type: %d, time range: %s - %s", 
            type, start_time_str, end_time_str);
        
        *count = 0;
        return NULL;
    }

    
    // 根据类型分配和复制具体的数据数组
    void* data_array = NULL;
    
    switch (type) {
        case AUTO_MEASUREMENT_NCS: {
            NCSSpeedData* ncs_array = (NCSSpeedData*)malloc(node_count * sizeof(NCSSpeedData));
            if (ncs_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    ncs_array[i] = node_array[i].data.ncsData;
                }
                data_array = ncs_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_MUDS: {
            SedimentResult* muds_array = (SedimentResult*)malloc(node_count * sizeof(SedimentResult));
            if (muds_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    muds_array[i] = node_array[i].data.mudsData;
                }
                data_array = muds_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_ROTATOR: {
            RotatorResult* rotator_array = (RotatorResult*)malloc(node_count * sizeof(RotatorResult));
            if (rotator_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    rotator_array[i] = node_array[i].data.rotatorData;
                }
                data_array = rotator_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_DOPPLOR: {
            DopplorResult* adcp_array = (DopplorResult*)malloc(node_count * sizeof(DopplorResult));
            if (adcp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    adcp_array[i] = node_array[i].data.dopplorData;
                }
                data_array = adcp_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_VE_ADCP: {
            VE_ADCPResult* ve_adcp_array = (VE_ADCPResult*)malloc(node_count * sizeof(VE_ADCPResult));
            if (ve_adcp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    ve_adcp_array[i] = node_array[i].data.veAdcpData;
                }
                data_array = ve_adcp_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_TEMPRATURE: {
            TemperatureResult* temp_array = (TemperatureResult*)malloc(node_count * sizeof(TemperatureResult));
            if (temp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    temp_array[i] = node_array[i].data.tempData;
                }
                data_array = temp_array;
            }
            break;
        }
        default:
            LOG(LOG_WARNING, "Unknown measurement type: %d", type);
            break;
    }
    
    // 释放节点数组
    free(node_array);
    
    if (data_array) {
        *count = node_count;
        LOG(LOG_DEBUG, "Returning %u data records for type: %s", node_count, pDataTypeName[type]);
    } else {
        *count = 0;
        LOG(LOG_ERROR, "Failed to allocate memory for data array of type: %d", type);
    }
    
    return data_array;
}
/**
 * 获取指定类型的所有测量数据
 * 返回特定类型的数据数组,调用者需要负责释放内存
 */
void* GetAllMeasurementsDataByType(AUTO_MEASUREMENT_TYPE type,  uint32_t* count) {
    AutoMeasurementNode* node_array = NULL;
    uint32_t node_count = 0;
    
    // 获取所有节点数据
    int result = GetAllAutoMeasurementsByType(type, &node_array, &node_count);
    if (result != 0 || node_count == 0) 
    {
        LOG(LOG_DEBUG, "No measurement data found for type: %d", type);
        *count = 0;
        return NULL;
    }
    
    // 根据类型分配和复制具体的数据数组
    void* data_array = NULL;
    
    switch (type) {
        case AUTO_MEASUREMENT_NCS: {
            NCSSpeedData* ncs_array = (NCSSpeedData*)malloc(node_count * sizeof(NCSSpeedData));
            if (ncs_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    ncs_array[i] = node_array[i].data.ncsData;
                }
                data_array = ncs_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_MUDS: {
            SedimentResult* muds_array = (SedimentResult*)malloc(node_count * sizeof(SedimentResult));
            if (muds_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    muds_array[i] = node_array[i].data.mudsData;
                }
                data_array = muds_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_ROTATOR: {
            RotatorResult* rotator_array = (RotatorResult*)malloc(node_count * sizeof(RotatorResult));
            if (rotator_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    rotator_array[i] = node_array[i].data.rotatorData;
                }
                data_array = rotator_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_DOPPLOR: {
            DopplorResult* adcp_array = (DopplorResult*)malloc(node_count * sizeof(DopplorResult));
            if (adcp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    adcp_array[i] = node_array[i].data.dopplorData;
                }
                data_array = adcp_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_VE_ADCP: {
            VE_ADCPResult* ve_adcp_array = (VE_ADCPResult*)malloc(node_count * sizeof(VE_ADCPResult));
            if (ve_adcp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    ve_adcp_array[i] = node_array[i].data.veAdcpData;
                }
                data_array = ve_adcp_array;
            }
            break;
        }
        case AUTO_MEASUREMENT_TEMPRATURE: {
            TemperatureResult* temp_array = (TemperatureResult*)malloc(node_count * sizeof(TemperatureResult));
            if (temp_array) {
                for (uint32_t i = 0; i < node_count; i++) {
                    temp_array[i] = node_array[i].data.tempData;
                }
                data_array = temp_array;
            }
            break;
        }
        default:
            LOG(LOG_WARNING, "Unknown measurement type: %d", type);
            break;
    }
    
    // 释放节点数组
    free(node_array);
    
    if (data_array) {
        *count = node_count;
        LOG(LOG_DEBUG, "Returning %u data records for type: %s", node_count, pDataTypeName[type]  );
    } else {
        *count = 0;
        LOG(LOG_ERROR, "Failed to allocate memory for data array of type: %s", pDataTypeName[type]);
    }
    
    return data_array;
}

/**
 * 释放测量数据数组
 */
void FreeMeasurementsData(AUTO_MEASUREMENT_TYPE type, void* data_array) {
    if (!data_array) {
        return;
    }
    
    free(data_array);
    LOG(LOG_DEBUG, "Freed measurement data array for type: %d", type);
}











/**
 * 将测量类型转换为传感器类型
 */
ELEMENT_SERI measurement_type_to_sensor_type(AUTO_MEASUREMENT_TYPE measurement_type) {
    switch (measurement_type) {
        case AUTO_MEASUREMENT_NCS:
            return NCS;
        case AUTO_MEASUREMENT_ROTATOR:
            return ROTATOR;
        case AUTO_MEASUREMENT_DOPPLOR:
            return ADCP;
        case AUTO_MEASUREMENT_VE_ADCP:
            return VE_ADCP;
        case AUTO_MEASUREMENT_MUDS:
            return MUDS;
        case AUTO_MEASUREMENT_TEMPRATURE:
            return TEMPRATURE;
        default:
            LOG(LOG_WARNING, "Unknown measurement type: %d, default to NCS", measurement_type);
            return NCS;
    }
}

/**
 * 获取单个数据的长度
 */
uint16_t get_single_data_length(AUTO_MEASUREMENT_TYPE measurement_type) {
    switch (measurement_type) {
        case AUTO_MEASUREMENT_NCS:
            return sizeof(NCSSpeedData);
        case AUTO_MEASUREMENT_MUDS:
            return sizeof(SedimentResult);
        case AUTO_MEASUREMENT_ROTATOR:
            return sizeof(RotatorResult);
        case AUTO_MEASUREMENT_DOPPLOR:
            return sizeof(DopplorResult);
        case AUTO_MEASUREMENT_VE_ADCP:
            return sizeof(VE_ADCPResult);
        case AUTO_MEASUREMENT_TEMPRATURE:
            return sizeof(TemperatureResult);
        default:
            LOG(LOG_WARNING, "Unknown measurement type: %d, using default length", measurement_type);
            return sizeof(NCSSpeedData);
    }
}

/**
 * 发送传感器数据包
 */
/**
 * 发送传感器数据包 - 修改为支持包序号
 */
int send_sensor_data_packet(const ReportSensorData* report_data, const void* data_array, uint8_t source, uint8_t dest) 
{
    if (!report_data || !data_array || report_data->u32DataCount == 0) 
    {
        LOG(LOG_ERROR, "Invalid parameters for sending sensor data packet");
        return -1;
    }

    SeriverCommandHead stCommandHead;

    // 计算总数据包长度
    uint32_t total_data_length = report_data->u32DataCount * report_data->u16SingleDataLength;
    uint32_t packet_length = sizeof(SeriverCommandHead) + sizeof(ReportSensorData) + total_data_length + sizeof(SeriverCommandTail);

    // 分配数据包内存
    uint8_t* packet_buffer = (uint8_t*)malloc(packet_length);
    if (!packet_buffer) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for sensor data packet");
        return -1;
    }

    stCommandHead.u32Command = CMD_REPORT_SENSOR_DATA;
    stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    stCommandHead.u32CommandLen = packet_length;
    memcpy(&stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
    memcpy(packet_buffer, &stCommandHead, sizeof(SeriverCommandHead));

    // 复制ReportSensorData部分（包含包序号信息）
    memcpy(packet_buffer + sizeof(SeriverCommandHead), report_data, sizeof(ReportSensorData));

    // 复制数据部分
    memcpy(packet_buffer + sizeof(SeriverCommandHead) + sizeof(ReportSensorData), data_array, total_data_length);

    // 发送数据
    SendDataToDes(packet_buffer, packet_length - sizeof(SeriverCommandTail), source, dest);

    LOG(LOG_DEBUG, "Sent sensor data packet: type=%u, count=%u, packet=%u/%u, total_len=%u",
    report_data->u32SensorType, report_data->u32DataCount, 
    report_data->u16CurrentPacketIndex, report_data->u16TotalPackets,
    packet_length);

    free(packet_buffer);
    return 0;
}

/**
 * 上报指定时间段的传感器数据 - 分批发送版本
 * 每包最多发送5个数据
 */
/**
 * 上报指定时间段的传感器数据 - 分批发送版本
 * 每包最多发送5个数据,设置包序号
 */
int ReportSensorDataByTimeRange(AUTO_MEASUREMENT_TYPE measurement_type, uint64_t start_time_ms, uint64_t end_time_ms) 
{
    uint64_t start_timesec = start_time_ms / 1000;

    LOG(LOG_DEBUG, "Reporting sensor data for type: %d, time range: %llu - %llu, start_timesec is %lld", 
    measurement_type, start_time_ms, end_time_ms, start_timesec);

    uint32_t total_data_count = 0;
    void* data_array = GetMeasurementsDataByTimeRange(measurement_type, start_time_ms, end_time_ms, &total_data_count);

    if (!data_array || total_data_count == 0) 
    {
        char start_time_str[32], end_time_str[32];
        FormatTimeMsToString(start_time_ms, start_time_str, sizeof(start_time_str));
        FormatTimeMsToString(end_time_ms, end_time_str, sizeof(end_time_str));

        LOG(LOG_DEBUG, "No data to report for type: %d, time range: %s - %s",measurement_type, start_time_str, end_time_str);
        return 0;
    }

    LOG(LOG_DEBUG, "Total data count for type %d: %u, will send in batches of 5", 
    measurement_type, total_data_count);

    // 计算需要发送的包数
    uint32_t total_packets = (total_data_count + 4) / 5; // 向上取整
    uint32_t sent_packets = 0;
    uint32_t sent_data_count = 0;

    // 分批发送数据
    for (uint32_t packet_index = 0; packet_index < total_packets; packet_index++) 
    {
        // 计算当前包的数据起始位置和数量
        uint32_t start_index = packet_index * 5;
        uint32_t current_packet_count = total_data_count - start_index;
        if (current_packet_count > 5) 
        {
            current_packet_count = 5;
        }

        // 准备上报数据结构,包含包序号信息
        ReportSensorData report_data;
        report_data.isTotalData = false;
        report_data.u32SensorType = measurement_type_to_sensor_type(measurement_type);
        report_data.u16SingleDataLength = get_single_data_length(measurement_type);
        report_data.u16TotalPackets = total_packets;
        report_data.u16CurrentPacketIndex = packet_index + 1; // 从1开始

        // 设置当前包的数据数量
        report_data.u32DataCount = current_packet_count;

        // 计算当前包数据的起始指针
        void* current_packet_data = (uint8_t*)data_array + (start_index * report_data.u16SingleDataLength);

        // 发送当前数据包
        int result = 0;
        if (report_data.u32SensorType == NCS) 
        {
            report_data.u8Source = SD_CAR_ID;
            report_data.u8Dest = SD_DRIVE_ID;
            result = send_sensor_data_packet(&report_data, current_packet_data, SD_CAR_ID, SD_DRIVE_ID);
        } 
        else 
        {
            report_data.u8Source = SD_FISH_ID;
            report_data.u8Dest = SD_CAR_ID;
            result = send_sensor_data_packet(&report_data, current_packet_data, SD_FISH_ID, SD_CAR_ID);
        }

        if (result == 0) 
        {
            sent_packets++;
            sent_data_count += current_packet_count;
            LOG(LOG_DEBUG, "Sent packet %u/%u for type: %d, data count: %u", packet_index + 1, total_packets, measurement_type, current_packet_count);

            // 添加小延迟,避免发送过快
            usleep(50000); // 100ms延迟
        } 
        else 
        {
            LOG(LOG_ERROR, "Failed to send packet %u/%u for type: %d", 
            packet_index + 1, total_packets, measurement_type);
            break;
        }
    }

    // 释放数据数组
    FreeMeasurementsData(measurement_type, data_array);

    if (sent_packets > 0) 
    {
        LOG(LOG_INFO, "Reported sensor data for type: %d, time range: %ld - %ld, "
        "sent %u packets containing %u/%u total data records",
        measurement_type, start_time_ms, end_time_ms, 
        sent_packets, sent_data_count, total_data_count);
    } 
    else 
    {
        LOG(LOG_ERROR, "Failed to report any sensor data for type: %d", measurement_type);
    }

    return (sent_packets > 0) ? 0 : -1;
}

void reportSensorbyTimerangeTask(void *arg)
{
    // 记录任务开始时间（调试用）
    long task_start_time = get_current_time_ms();
    LOG(LOG_DEBUG, ">>> ENTER reportSensorbyTimerangeTask, arg=%p", arg);
    
    if (arg == NULL) {
        LOG(LOG_ERROR, "reportSensorbyTimerangeTask: NULL argument");
        return;
    }
    
    // 将参数转换为 CommandProcParam
    CommandProcParam *stParam = (CommandProcParam*)arg;
    
    LOG(LOG_DEBUG, "Task function received: stParam=%p, pData=%p, datalen=%u", 
        stParam, stParam->pData, stParam->u16datalen);
    
    // ========== 参数完整性检查 ==========
    
    // 检查 pData 指针
    if (stParam->pData == NULL) {
        LOG(LOG_ERROR, "reportSensorbyTimerangeTask: pData is NULL");
        // 只释放结构体,因为 pData 为 NULL
        free(stParam);
        LOG(LOG_DEBUG, "<<< EXIT reportSensorbyTimerangeTask (pData NULL)");
        return;
    }
    
    // 检查数据长度
    if (stParam->u16datalen < sizeof(REQUESTMEASUREMENTDATA_INNER)) {
        LOG(LOG_ERROR, "reportSensorbyTimerangeTask: datalen %u < required %zu", 
            stParam->u16datalen, sizeof(REQUESTMEASUREMENTDATA_INNER));
        // 释放所有分配的内存
        free(stParam->pData);
        free(stParam);
        LOG(LOG_DEBUG, "<<< EXIT reportSensorbyTimerangeTask (datalen error)");
        return;
    }
    
    // ========== 复制数据到局部变量 ==========
    
    REQUESTMEASUREMENTDATA_INNER stRequest;
    memcpy(&stRequest, stParam->pData, sizeof(REQUESTMEASUREMENTDATA_INNER));
    
    LOG(LOG_DEBUG, "Processing request: element=0x%08X, start=%llu, end=%llu", 
        stRequest.u32Element, stRequest.u64StartTime, stRequest.u64EndTime);
    
    // ========== 关键步骤：立即释放传入的内存 ==========
    // 这样做可以避免：
    // 1. 内存泄漏（如果任务后续代码异常退出）
    // 2. 调度线程被阻塞（减少锁持有时间）
    
    LOG(LOG_DEBUG, "Freeing task parameter memory: pData=%p, stParam=%p", 
        stParam->pData, stParam);
    
    free(stParam->pData);
    stParam->pData = NULL;  // 设为NULL防止重复释放
    free(stParam);
    stParam = NULL;  // 设为NULL防止重复释放
    
    // ========== 备份数据,用于后续处理 ==========
    
    uint32_t element = stRequest.u32Element;
    uint64_t start_time = stRequest.u64StartTime;
    uint64_t end_time = stRequest.u64EndTime;
    
    // ========== 执行任务逻辑 ==========
    
    // 按位检查并处理每个要素
    if (element & MUDS) {
        LOG(LOG_DEBUG, "Reporting MUDS data from %llu to %llu", start_time, end_time);
        ReportSensorDataByTimeRange(AUTO_MEASUREMENT_MUDS, start_time, end_time);
    }
    
    if (element & ROTATOR) {
        LOG(LOG_DEBUG, "Reporting ROTATOR data from %llu to %llu", start_time, end_time);
        ReportSensorDataByTimeRange(AUTO_MEASUREMENT_ROTATOR, start_time, end_time);
    }
    
    if (element & ADCP) {
        LOG(LOG_DEBUG, "Reporting ADCP data from %llu to %llu", start_time, end_time);
        ReportSensorDataByTimeRange(AUTO_MEASUREMENT_DOPPLOR, start_time, end_time);
    }
    
    if (element & VE_ADCP) {
        LOG(LOG_DEBUG, "Reporting VE_ADCP data from %llu to %llu", start_time, end_time);
        ReportSensorDataByTimeRange(AUTO_MEASUREMENT_VE_ADCP, start_time, end_time);
    }
    
    if (element & TEMPRATURE) {
        LOG(LOG_DEBUG, "Reporting TEMPERATURE data from %llu to %llu", start_time, end_time);
        ReportSensorDataByTimeRange(AUTO_MEASUREMENT_TEMPRATURE, start_time, end_time);
    }
    
    // 计算任务执行时间
    long task_end_time = get_current_time_ms();
    LOG(LOG_DEBUG, "reportSensorbyTimerangeTask: completed in %ld ms", 
        task_end_time - task_start_time);
    LOG(LOG_DEBUG, "<<< EXIT reportSensorbyTimerangeTask");
}




/**
 * 上报指定类型的所有传感器数据 - 分批发送版本
 * 每包最多发送5个数据
 */
int ReportAllSensorDataByType(uint32_t element_type) 
{
    g_FinalDataisSending = true;
    
    uint32_t total_data_count = 0;
    AUTO_MEASUREMENT_TYPE measurement_type =  element_to_measurement_type(element_type);
    void* data_array = GetAllMeasurementsDataByType(measurement_type, &total_data_count);
    
    if (!data_array || total_data_count == 0) 
    {
        LOG(LOG_DEBUG, "No data to report for type: %s", pDataTypeName[measurement_type]);
        g_FinalDataisSending = false;
        return 0;
    }
    LOG(LOG_DEBUG, "Total data count for type %d: %u, will send in batches of 5", 
        measurement_type, total_data_count);
    
    // 计算需要发送的包数
    uint32_t total_packets = (total_data_count + 4) / 5; // 向上取整
    uint32_t sent_packets = 0;
    uint32_t sent_data_count = 0;
    
    // 准备上报数据结构
    ReportSensorData report_data;
    report_data.u32SensorType = measurement_type_to_sensor_type(measurement_type);
    report_data.u16SingleDataLength = get_single_data_length(measurement_type);
    report_data.isTotalData = true;
    
    // 分批发送数据
    for (uint32_t packet_index = 0; packet_index < total_packets; packet_index++) {
        // 计算当前包的数据起始位置和数量
        uint32_t start_index = packet_index * 5;
        uint32_t current_packet_count = total_data_count - start_index;
        if (current_packet_count > 5) 
        {
            current_packet_count = 5;
        }
        
        // 设置当前包的数据数量
        report_data.u32DataCount = current_packet_count;
        report_data.u16TotalPackets = total_packets;
        report_data.u16CurrentPacketIndex = packet_index + 1;
        // 计算当前包数据的起始指针
        void* current_packet_data = (uint8_t*)data_array + (start_index * report_data.u16SingleDataLength);
        
        // 发送当前数据包
        int result = 0;
        if (report_data.u32SensorType == NCS) {
            report_data.u8Source = SD_CAR_ID;
            report_data.u8Dest = SD_DRIVE_ID;
            result = send_sensor_data_packet(&report_data, current_packet_data, SD_CAR_ID, SD_DRIVE_ID);
        } 
        else {
            report_data.u8Source = SD_FISH_ID;
            report_data.u8Dest = SD_CAR_ID;
            result = send_sensor_data_packet(&report_data, current_packet_data, SD_FISH_ID, SD_CAR_ID);
        }
        
        if (result == 0) 
        {
            sent_packets++;
            sent_data_count += current_packet_count;
            LOG(LOG_DEBUG, "Sent packet %u/%u for type: %d, data count: %u", 
                packet_index + 1, total_packets, measurement_type, current_packet_count);
            
            // 添加小延迟,避免发送过快
            usleep(300000); // 300ms延迟
        } 
        else {
            LOG(LOG_ERROR, "Failed to send packet %u/%u for type: %d", 
                packet_index + 1, total_packets, measurement_type);
            break;
        }
    }
    
    // 释放数据数组
    FreeMeasurementsData(measurement_type, data_array);
    
    if (sent_packets > 0) {
        LOG(LOG_INFO, "Reported all sensor data for type: %d, "
            "sent %u packets containing %u/%u total data records",
            measurement_type, sent_packets, sent_data_count, total_data_count);
    } else {
        LOG(LOG_ERROR, "Failed to report any sensor data for type: %d", measurement_type);
    }
    g_FinalDataisSending = false;
    return (sent_packets > 0) ? 0 : -1;
}

void ReportAllSensorDataTask(void *arg)
{
    uint32_t u32ElementType = *(uint32_t*)arg;
    free(arg);

    if(u32ElementType & ROTATOR)
    {
        ReportAllSensorDataByType(ROTATOR);
    }
    if(u32ElementType & ADCP)
    {
        ReportAllSensorDataByType(ADCP);
    }
    if(u32ElementType & VE_ADCP)
    {
        LOG(LOG_DEBUG,"Receive FINAL Auto Measurement VE_ADCP ACK");
        ReportAllSensorDataByType(VE_ADCP);
    }
    if(u32ElementType & MUDS)
    {
        ReportAllSensorDataByType(MUDS);
    }
    if(u32ElementType & TEMPRATURE)
    {
        ReportAllSensorDataByType(TEMPRATURE);
    } 


}




/**
 * 处理最终传感器数据 - 批量处理模式
 */
void ProcessFinalSensorData(AUTO_MEASUREMENT_TYPE measurement_type, uint8_t* data_array, uint32_t data_count,uint16_t single_data_length) {

    switch (measurement_type) {
        case AUTO_MEASUREMENT_NCS:
            ProcessFinalNCSData(data_array, data_count, single_data_length);
        break;
        case AUTO_MEASUREMENT_MUDS:
            ProcessFinalMudsData(data_array, data_count, single_data_length);
        break;
        case AUTO_MEASUREMENT_ROTATOR:
            ProcessFinalRotatorData(data_array, data_count, single_data_length);
        break;
        case AUTO_MEASUREMENT_DOPPLOR:
            ProcessFinalDopplerData(data_array, data_count, single_data_length);
        break;
        case AUTO_MEASUREMENT_VE_ADCP:
            //ProcessFinalVEADCPData(data_array, data_count, single_data_length);
        break;
        case AUTO_MEASUREMENT_TEMPRATURE:
            //ProcessFinalTemperatureData(data_array, data_count, single_data_length);
        break;
        default:
            LOG(LOG_WARNING, "Unknown measurement type for final data: %d", measurement_type);
        break;
    }
}


/**
 * 根据起点距查找测量记录
 */
MeasurementRecord* FindMeasurementRecordByStartDistance(AUTO_MEASUREMENT_TYPE type, uint32_t start_distance) {
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    MeasurementRecord* current = g_measurementRecordManager.head;
    MeasurementRecord* best_match = NULL;
    
    while (current) {
        if (current->measurement_type == type && 
            current->start_distance == start_distance) {
            best_match = current;
            break;
        }
        current = current->next;
    }
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    return best_match;
}


/**
 * 处理单条传感器数据 - 原有逻辑
 */
void ProcessSingleSensorData(AUTO_MEASUREMENT_TYPE measurement_type, uint8_t* data_array, uint32_t data_count,uint16_t single_data_length) 
{
    // 逐个处理每个数据点
    for (uint32_t i = 0; i < data_count; i++) 
    {
        uint8_t* single_data = data_array + (i * single_data_length);

        // 从数据中提取获取时间
        uint64_t u64GetDataTime = 0;
        switch (measurement_type) 
        {
            case AUTO_MEASUREMENT_NCS: {
                NCSSpeedData* ncs_data = (NCSSpeedData*)single_data;
                u64GetDataTime = ncs_data->u64GetDataTime;
                break;
            }
            case AUTO_MEASUREMENT_MUDS: {
                SedimentResult* muds_data = (SedimentResult*)single_data;
                u64GetDataTime = muds_data->u64GetDataTime;
                break;
            }
            case AUTO_MEASUREMENT_ROTATOR: {
                RotatorResult* rotator_data = (RotatorResult*)single_data;
                u64GetDataTime = rotator_data->u64GetDataTime;
                break;
            }
            case AUTO_MEASUREMENT_DOPPLOR: {
                DopplorResult* doppler_data = (DopplorResult*)single_data;
                u64GetDataTime = doppler_data->u64GetDataTime;
                break;
            }
            case AUTO_MEASUREMENT_VE_ADCP: {
                VE_ADCPResult* ve_adcp_data = (VE_ADCPResult*)single_data;
                u64GetDataTime = ve_adcp_data->u64GetDataTime;
                float fSpeed = ve_adcp_data->fAbsoluteSpeed;
                float fDepth = ve_adcp_data->fAvageDepth;
                LOG(LOG_DEBUG, "Get VE_ADCP data: Speed is %f, depth is %f", fSpeed, fDepth);
                break;
            }
            case AUTO_MEASUREMENT_TEMPRATURE: {
                TemperatureResult* temp_data = (TemperatureResult*)single_data;
                u64GetDataTime = temp_data->u64GetDataTime;
                break;
            }
            default: {
                /* AUTO_MEASUREMENT_TYPE_ALL / _COUNT 不是有效数据类型 */
                break;
            }
        }

        // 根据获取时间查找对应的测量记录
        MeasurementRecord* record = FindMeasurementRecordByDataTime(measurement_type, u64GetDataTime);
        if (record) 
        {
            // 发送单个数据点
            int send_result = SendSingleMeasurementData(record, single_data, measurement_type);
            if (send_result == SUCCESS) 
            {
            // 标记记录为已请求,但不立即从队列中移除
                MarkMeasurementRecordAsRequested(record);
                LOG(LOG_DEBUG, "Successfully processed data for record ID: %u, type: %s", 
                record->record_id, pDataTypeName[measurement_type]);
            } 
            else 
            {
                LOG(LOG_WARNING, "Failed to send data for record ID: %u, type: %s", 
                record->record_id, pDataTypeName[measurement_type]);
            }
        } 
        else 
        {
            char start_time_str[32];
            FormatTimeMsToString(u64GetDataTime, start_time_str, sizeof(start_time_str));
            LOG(LOG_WARNING, "No measurement record found for data time: %s, type: %s", 
            start_time_str, pDataTypeName[measurement_type]);
        }
    }
}




/**
 * 处理最终非接触式测流数据
 * 按照起点距分组,每个起点距选择一条获取时间最接近的数据
 */
void ProcessFinalNCSData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) {
    if (!data_array || data_count == 0) 
    {
        LOG(LOG_WARNING, "No NCS data to process");
        return;
    }
    
    // 用于按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        NCSSpeedData* best_data;
        uint64_t time_diff;
        bool found;
    } StartDistanceGroup;
    
    // 找出所有不同的起点距
    uint32_t unique_start_distances[100] = {0}; // 假设最多100个不同的起点距
    uint32_t unique_count = 0;
    
    for (uint32_t i = 0; i < data_count; i++) 
    {
        NCSSpeedData* ncs_data = (NCSSpeedData*)(data_array + (i * single_data_length));
        
        // 查找对应的测量记录来获取起点距
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_NCS, ncs_data->u64GetDataTime);
        if (record) 
        {
            uint32_t start_dist = record->start_distance;
            
            // 检查是否已经存在于唯一列表中
            bool exists = false;
            for (uint32_t j = 0; j < unique_count; j++) 
            {
                if (unique_start_distances[j] == start_dist)
                 {
                    exists = true;
                    break;
                }
            }
            
            if (!exists && unique_count < 100)
             {
                unique_start_distances[unique_count++] = start_dist;
            }
        }
    }
    
    LOG(LOG_DEBUG, "Found %u unique start distances for NCS final data", unique_count);
    
    // 为每个起点距找到最佳数据
    StartDistanceGroup groups[100];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    for (uint32_t i = 0; i < unique_count; i++) 
    {
        groups[group_count].start_distance = unique_start_distances[i];
        groups[group_count].best_data = NULL;
        groups[group_count].time_diff = UINT64_MAX;
        groups[group_count].found = false;
        group_count++;
    }
    
    // 遍历所有数据,为每个起点距找到时间最接近的一条数据
    for (uint32_t i = 0; i < data_count; i++) 
    {
        NCSSpeedData* ncs_data = (NCSSpeedData*)(data_array + (i * single_data_length));
        
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_NCS, ncs_data->u64GetDataTime);
        if (record) 
        {
            uint32_t start_dist = record->start_distance;
            
            // 找到对应的分组
            for (uint32_t j = 0; j < group_count; j++)
             {
                if (groups[j].start_distance == start_dist) 
                {
                    // 计算时间差
                    uint64_t time_diff = (record->start_time > ncs_data->u64GetDataTime) ? 
                                       (record->start_time - ncs_data->u64GetDataTime) : 
                                       (ncs_data->u64GetDataTime - record->start_time);
                    
                    // 选择时间最接近的数据
                    if (!groups[j].found || time_diff < groups[j].time_diff) {
                        groups[j].best_data = ncs_data;
                        groups[j].time_diff = time_diff;
                        groups[j].found = true;
                    }
                    break;
                }
            }
        }
    }
    
    // 构建最终上报数据结构
    ReportAutoNoTouchSpeed final_report;
    memset(&final_report, 0, sizeof(final_report));
    
   
    // 设置断面序号和测流序号（需要根据实际情况设置）
    final_report.u16SectionSeri = g_stSection_new.u16SectionSeri; // 需要根据实际情况设置
    final_report.u16SpeedSeri = 1;   // 需要根据实际情况设置
    
    final_report.u8LineNum = 0;
    // 填充测线数据
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) {
        if (groups[i].found && groups[i].best_data) {
            NotouchSpeedData* line_data = &final_report.stSpeedData[final_report.u8LineNum];
            
            // 填充数据
            line_data->u32StartDistance = groups[i].start_distance;
            
            // 获取水位信息（需要从记录中获取）
            MeasurementRecord* record = FindMeasurementRecordByStartDistance(AUTO_MEASUREMENT_NCS, groups[i].start_distance);
            if (record) {
                line_data->u32WaterLevel = record->water_level;
            } else {
                line_data->u32WaterLevel = g_u32waterLevel; // 默认值
            }
            
            // 转换时间
            struct tm time_info = timestamp_to_tm(groups[i].best_data->u64GetDataTime);
            line_data->stHexTime.u8Year = time_info.tm_year % 100; // 年份后两位
            line_data->stHexTime.u8Month = time_info.tm_mon + 1;
            line_data->stHexTime.u8Day = time_info.tm_mday;
            line_data->stHexTime.u8Hour = time_info.tm_hour;
            line_data->stHexTime.u8Minutes = time_info.tm_min;
            line_data->stHexTime.u8Second = time_info.tm_sec;
            
            line_data->u16Speed = (uint16_t)(groups[i].best_data->fSpeed * 1000); // 转换为千分之一
            line_data->u8SingalForce = groups[i].best_data->u8SingalForce;
            line_data->u16Angle = groups[i].best_data->u16Angle;
            
            for(int i = 0;i< g_ChoosedMode.stMeaModeHead.u16LineNum;i++)
            {
                if(line_data->u32StartDistance == g_ChoosedMode.stLine[i].i32StartDistance)
                {
                    line_data->u8CV = g_ChoosedMode.stLine[i].u8NoTouchSpeedCV;
                }

            }
            final_report.u8LineNum++;
            
            
            LOG(LOG_DEBUG, "Final NCS data: start_dist=%u, speed=%.3f, signal=%u", 
                groups[i].start_distance, groups[i].best_data->fSpeed, groups[i].best_data->u8SingalForce);
        }
    }
     // 填充命令头
     final_report.stCommandHead.u32Command = REPORT_AUTO_NCS_DATA;
     final_report.stCommandHead.u32CommandLen = sizeof(NotouchSpeedData) * final_report.u8LineNum + sizeof(SeriverCommandHead) + 5 + sizeof(SeriverCommandTail);
     memcpy(&final_report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
     
    
    // 发送最终数据
    if (final_report.u8LineNum > 0) {
        SendDataToDes((uint8_t*)&final_report, final_report.stCommandHead.u32CommandLen -4, SD_DRIVE_ID, SD_RTU_ID);
        LOG(LOG_INFO, "Sent final NCS data with %u lines", final_report.u8LineNum);
        
        // 标记最终数据已获取
        pthread_mutex_lock(&g_measurementRecordManager.lock);
        g_measurementRecordManager.bGet_final_data_NCS = true;
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
    } else {
        LOG(LOG_WARNING, "No valid NCS data found for final report");
    }
}


// === 定义数据结构 ===
 // 子深度数据类型
 typedef struct {
    uint8_t depth;       // 相对水深十分位 (0.2->2)
    uint32_t median;     // 中位数含沙量 (0.0001 kg/m³)
} SubDepthData;

// 深度分组类型
typedef struct {
    uint32_t start_distance; // 起点距 (cm)
    uint8_t depth;           // 相对水深十分位
    float values[10];        // 原始含沙量 (kg/m³)
    uint8_t count;           // 值的数量
    uint64_t earliest_time;  // 该组最早时间戳
    uint32_t water_level;    // 水位 (cm)
} DepthGroup;

// 测线分组类型
typedef struct {
    uint32_t start_distance; // 起点距 (cm)
    uint32_t water_level;    // 水位 (cm)
    HEX_DATETIME start_time; // 开始时间
    uint8_t depth_count;     // 子深度数量
    SubDepthData sub_depths[MAX_SUB_DEEP_NUM];
} LineGroup;

// 用于计算中位数的比较函数
static int compare_floats(const void *a, const void *b) {
    float fa = *(const float*)a;
    float fb = *(const float*)b;
    return (fa > fb) - (fa < fb);
}

// 深度数据交换函数
static void swap_sub_depth_data(SubDepthData *a, SubDepthData *b) {
    SubDepthData temp = *a;
    *a = *b;
    *b = temp;
}

/**
 * 处理最终泥沙数据（严格按协议要求）
 */
void ProcessFinalMudsData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) {

    // === 验证输入数据 ===
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No MUDS data to process");
        return;
    }

    // === 步骤1: 按 (起点距, 深度) 分组,收集原始含沙量值 ===
    DepthGroup groups[100];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;

    for (uint32_t i = 0; i < data_count; i++) {
        SedimentResult* muds_data = (SedimentResult*)(data_array + (i * single_data_length));
        
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_MUDS, muds_data->u64GetDataTime);
        if (!record) {
            LOG(LOG_WARNING, "未找到测量记录 (时间戳: %llu)", muds_data->u64GetDataTime);
            continue;
        }

        // 转换为十分位深度
        uint8_t depth_decimal = (uint8_t)(record->depth * 10);
        
        // 查找或创建分组
        bool found = false;
        for (uint32_t j = 0; j < group_count; j++) 
        {
            if (groups[j].start_distance == record->start_distance && groups[j].depth == depth_decimal) 
            {
                if (groups[j].count < 10) 
                {
                    groups[j].values[groups[j].count++] = muds_data->fResult;
                    if (muds_data->u64GetDataTime < groups[j].earliest_time || groups[j].earliest_time == 0) 
                    {
                        groups[j].earliest_time = muds_data->u64GetDataTime;
                        groups[j].water_level = record->water_level;
                    }
                }
                found = true;
                break;
            }
        }

        if (!found && group_count < 100) 
        {
            groups[group_count].start_distance = record->start_distance;
            groups[group_count].depth = depth_decimal;
            groups[group_count].values[0] = muds_data->fResult;
            groups[group_count].count = 1;
            groups[group_count].earliest_time = muds_data->u64GetDataTime;
            groups[group_count].water_level = record->water_level;
            group_count++;
        }
    }

    // === 步骤2: 计算每个分组的中位数 ===
    for (uint32_t i = 0; i < group_count; i++) 
    {
        if (groups[i].count == 0) continue;
        
        qsort(groups[i].values, groups[i].count, sizeof(float), compare_floats);
        
        float median;
        if (groups[i].count % 2 == 1) 
        {
            median = groups[i].values[groups[i].count / 2];
        } 
        else 
        {
            median = (groups[i].values[groups[i].count/2 - 1] + groups[i].values[groups[i].count/2]) / 2.0f;
        }
        
        groups[i].values[0] = median;
        groups[i].count = 1;
    }

    // === 步骤3: 按起点距分组,计算测线数据 ===
    LineGroup lines[MAX_LINE_NUM];
    memset(lines, 0, sizeof(lines));
    uint32_t line_count = 0;

    for (uint32_t i = 0; i < group_count; i++) 
    {
        uint32_t line_idx = 0;
        for (; line_idx < line_count; line_idx++) 
        {
            if (lines[line_idx].start_distance == groups[i].start_distance) 
            {
                break;
            }
        }

        if (line_idx == line_count && line_count < MAX_LINE_NUM) 
        {
            lines[line_idx].start_distance = groups[i].start_distance;
            lines[line_idx].water_level = groups[i].water_level;
            
            // 时间戳转换
            struct tm time_info;
            time_t time_seconds = groups[i].earliest_time / 1000;
            localtime_r(&time_seconds, &time_info);
            
            lines[line_idx].start_time.u8Year = (uint8_t)(time_info.tm_year + 1900 - 2000);
            lines[line_idx].start_time.u8Month = (uint8_t)(time_info.tm_mon + 1);
            lines[line_idx].start_time.u8Day = (uint8_t)time_info.tm_mday;
            lines[line_idx].start_time.u8Hour = (uint8_t)time_info.tm_hour;
            lines[line_idx].start_time.u8Minutes = (uint8_t)time_info.tm_min;
            lines[line_idx].start_time.u8Second = (uint8_t)time_info.tm_sec;
            
            line_count++;
        }

        if (line_idx < line_count && lines[line_idx].depth_count < MAX_SUB_DEEP_NUM) 
        {
            lines[line_idx].sub_depths[lines[line_idx].depth_count].depth = groups[i].depth;
            lines[line_idx].sub_depths[lines[line_idx].depth_count].median = (uint32_t)(groups[i].values[0] * 10000.0f);
            lines[line_idx].depth_count++;
        }
    }

    // === 步骤4: 为每条测线排序子深度,计算平均含沙量 ===
    for (uint32_t i = 0; i < line_count; i++) 
    {
        // 按深度从小到大排序 (冒泡排序)
        for (uint8_t j = 0; j < lines[i].depth_count - 1; j++) 
        {
            for (uint8_t k = j + 1; k < lines[i].depth_count; k++) 
            {
                if (lines[i].sub_depths[j].depth > lines[i].sub_depths[k].depth) 
                {
                    //使用交换函数
                    swap_sub_depth_data(&lines[i].sub_depths[j], &lines[i].sub_depths[k]);
                    
                }
            }
        }

        // 计算平均含沙量
        uint64_t total = 0;
        for (uint8_t j = 0; j < lines[i].depth_count; j++) 
        {
            total += lines[i].sub_depths[j].median;
        }
        
        // 保存平均值到临时变量
        lines[i].sub_depths[0].median = (uint32_t)(total / lines[i].depth_count);
    }

    // === 步骤5: 填充上报结构体 ===
    ReportAUTOSedimentValue final_report;
    memset(&final_report, 0, sizeof(final_report));
    final_report.u8ValueNum = (uint8_t)line_count;

    for (uint32_t i = 0; i < line_count; i++) 
    {
        ReportAUTOSedimentValueBody* body = &final_report.stSedimentValue[i];
        
        body->u32StartDistance = lines[i].start_distance;
        body->u32WaterLevel = lines[i].water_level;
        memcpy(&body->stStartTime, &lines[i].start_time, sizeof(HEX_DATETIME));
        
        // 水深位置 = 最小深度（第一个子深度）
        body->u8Deepth = lines[i].sub_depths[0].depth;
        
        // 平均含沙量
        body->u32AverSedimentValue = lines[i].sub_depths[0].median;
        
        body->u8SubDeepthNum = lines[i].depth_count;
        
        // 填充子深度含沙量数组
        for (uint8_t j = 0; j < lines[i].depth_count; j++) 
        {
            body->SubDeepMuds[j] = lines[i].sub_depths[j].median;
        }
    }

    // === 步骤6: 发送数据 ===
    if (final_report.u8ValueNum > 0) 
    {
        final_report.stCommandHead.u32Command = REPORT_AUTO_SEDIMENT_VALUE;
        final_report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        
        uint16_t total_body_size = 0;
        for (int i = 0; i < final_report.u8ValueNum; i++) 
        {
            total_body_size += (4 + 4 + 6 + 1 + 4 + 1 + (4 * final_report.stSedimentValue[i].u8SubDeepthNum));
        }
        
        uint32_t packet_length = sizeof(SeriverCommandHead) + 1 + total_body_size + sizeof(SeriverCommandTail);
        final_report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&final_report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
        SendDataToDes((uint8_t *)&final_report, packet_length - 4, SD_DRIVE_ID, SD_RTU_ID);
        
        LOG(LOG_DEBUG, "Sent MUDS data: %u lines", final_report.u8ValueNum);
    }

    // === 步骤7: 标记最终数据已获取 ===
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bGet_final_data_MUDS = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
}




/**
 * 处理最终转子数据
 * 按照起点距分组,同一个起点距的多个深度作为子深度数据
 */
void ProcessFinalRotatorData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) {
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No ROTATOR data to process");
        return;
    }
    
    // 用于按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint8_t sub_depth_count;
        struct {
            uint8_t depth;
            uint32_t signal_num;
            uint16_t u16flow_speed;
            uint64_t get_data_time;
        } sub_depths[MAX_SUB_DEEP_NUM];
    } RotatorGroup;
    
    RotatorGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    // 遍历所有数据,按起点距分组
    for (uint32_t i = 0; i < data_count; i++) 
    {
        RotatorResult* rotator_data = (RotatorResult*)(data_array + (i * single_data_length));
        
        // 查找对应的测量记录来获取起点距和深度
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_ROTATOR, rotator_data->u64GetDataTime);
        if (record) 
        {
            uint32_t start_dist = record->start_distance;
            uint8_t depth = record->depth;
            
            // 查找或创建分组
            bool found = false;
            for (uint32_t j = 0; j < group_count; j++) 
            {
                if (groups[j].start_distance == start_dist) 
                {
                    // 添加到现有分组的子深度
                    if (groups[j].sub_depth_count < MAX_SUB_DEEP_NUM) 
                    {
                        // 检查是否已存在相同深度
                        bool depth_exists = false;
                        for (uint8_t k = 0; k < groups[j].sub_depth_count; k++) 
                        {
                            if (groups[j].sub_depths[k].depth == depth) 
                            {
                                // 如果已存在,选择时间更接近的数据
                                uint64_t current_time_diff = (record->start_time > rotator_data->u64GetDataTime) ? 
                                                           (record->start_time - rotator_data->u64GetDataTime) : 
                                                           (rotator_data->u64GetDataTime - record->start_time);
                                uint64_t existing_time_diff = (groups[j].start_time.u8Second > groups[j].sub_depths[k].get_data_time) ? 
                                                            (groups[j].start_time.u8Second - groups[j].sub_depths[k].get_data_time) : 
                                                            (groups[j].sub_depths[k].get_data_time - groups[j].start_time.u8Second);
                                
                                if (current_time_diff < existing_time_diff) 
                                {
                                    groups[j].sub_depths[k].signal_num = rotator_data->u32SignalNum;
                                    groups[j].sub_depths[k].u16flow_speed =(uint16_t)(g_stTyls_config.stRotatorConfig.fa_value + g_stTyls_config.stRotatorConfig.fb_value * 
                                    (rotator_data->u32SignalNum / g_stTyls_config.stRotatorConfig.u16n_value))* 1000;
                                    groups[j].sub_depths[k].get_data_time = rotator_data->u64GetDataTime;
                                }
                                depth_exists = true;
                                break;
                            }
                        }
                        
                        if (!depth_exists) {
                            groups[j].sub_depths[groups[j].sub_depth_count].depth = depth;
                            groups[j].sub_depths[groups[j].sub_depth_count].signal_num = rotator_data->u32SignalNum;
                            groups[j].sub_depths[groups[j].sub_depth_count].u16flow_speed = (uint16_t)(g_stTyls_config.stRotatorConfig.fa_value + g_stTyls_config.stRotatorConfig.fb_value * 
                            (rotator_data->u32SignalNum / g_stTyls_config.stRotatorConfig.u16n_value)) * 1000;
                            groups[j].sub_depths[groups[j].sub_depth_count].get_data_time = rotator_data->u64GetDataTime;
                            groups[j].sub_depth_count++;
                            
                            // 按深度排序
                            for (uint8_t k = groups[j].sub_depth_count - 1; k > 0; k--) {
                                if (groups[j].sub_depths[k].depth < groups[j].sub_depths[k-1].depth) {
                                    // 交换
                                    uint8_t temp_depth = groups[j].sub_depths[k].depth;
                                    uint32_t temp_signal = groups[j].sub_depths[k].signal_num;
                                    float temp_speed = groups[j].sub_depths[k].u16flow_speed;
                                    uint64_t temp_time = groups[j].sub_depths[k].get_data_time;
                                    
                                    groups[j].sub_depths[k].depth = groups[j].sub_depths[k-1].depth;
                                    groups[j].sub_depths[k].signal_num = groups[j].sub_depths[k-1].signal_num;
                                    groups[j].sub_depths[k].u16flow_speed = groups[j].sub_depths[k-1].u16flow_speed;
                                    groups[j].sub_depths[k].get_data_time = groups[j].sub_depths[k-1].get_data_time;
                                    
                                    groups[j].sub_depths[k-1].depth = temp_depth;
                                    groups[j].sub_depths[k-1].signal_num = temp_signal;
                                    groups[j].sub_depths[k-1].u16flow_speed = temp_speed;
                                    groups[j].sub_depths[k-1].get_data_time = temp_time;
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                    found = true;
                    break;
                }
            }
            
            if (!found && group_count < 50) {
                // 创建新分组
                groups[group_count].start_distance = start_dist;
                groups[group_count].water_level = record->water_level;
                
                // 转换时间
                struct tm time_info = timestamp_to_tm(record->start_time);
                groups[group_count].start_time.u8Year = time_info.tm_year % 100;
                groups[group_count].start_time.u8Month = time_info.tm_mon + 1;
                groups[group_count].start_time.u8Day = time_info.tm_mday;
                groups[group_count].start_time.u8Hour = time_info.tm_hour;
                groups[group_count].start_time.u8Minutes = time_info.tm_min;
                groups[group_count].start_time.u8Second = time_info.tm_sec;
                
                groups[group_count].sub_depths[0].depth = depth;
                groups[group_count].sub_depths[0].signal_num = rotator_data->u32SignalNum;
                groups[group_count].sub_depths[0].u16flow_speed = (uint16_t)(g_stTyls_config.stRotatorConfig.fa_value + g_stTyls_config.stRotatorConfig.fb_value * 
                    (rotator_data->u32SignalNum / g_stTyls_config.stRotatorConfig.u16n_value)) * 1000;
                groups[group_count].sub_depths[0].get_data_time = rotator_data->u64GetDataTime;
                groups[group_count].sub_depth_count = 1;
                
                group_count++;
            }
        }
    }
    
    LOG(LOG_DEBUG, "Found %u rotator data groups with sub-depths", group_count);
    
    // 构建最终上报数据结构
    ReportAUTORotatorValue final_report;
    memset(&final_report, 0, sizeof(final_report));
    
    // 设置断面序号和测流序号（需要根据实际情况设置）
    final_report.u16SecitionSeri = g_stSection_new.u16SectionSeri; // 需要根据实际情况设置
    final_report.u16MeasureSeri = 0;  // 需要根据实际情况设置
    final_report.u8ValueNum = 0;
    
    // 填充测线数据
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) {
        if (groups[i].sub_depth_count > 0) {
            ReportAUTORotatorValueBody* body = &final_report.stSedimentValue[final_report.u8ValueNum];
            
            // 填充基础数据
            body->u32StartDistance = groups[i].start_distance;
            body->u32WaterLevel = groups[i].water_level;
            memcpy(&body->stStartTime, &groups[i].start_time, sizeof(HEX_DATETIME));
            
            // 计算平均流速和总信号数
            float total_speed = 0.0f;
            uint32_t total_signals = 0;
            for (uint8_t j = 0; j < groups[i].sub_depth_count; j++) {
                total_speed += groups[i].sub_depths[j].u16flow_speed;
                total_signals += groups[i].sub_depths[j].signal_num;
            }
            
            // 使用第一个子深度的数据作为主记录
            body->u8deepth = groups[i].sub_depths[0].depth;
            body->u16Speed = (uint16_t)(total_speed / groups[i].sub_depth_count * 1000); // 转换为cm/s
            body->u16SignalNum = total_signals;
            body->u8duration = g_stMeasureTime.u16Rotator; 
            
            final_report.u8ValueNum++;
            
            LOG(LOG_DEBUG, "Final ROTATOR data: start_dist=%u, sub_depths=%u, avg_speed=%.2f, total_signals=%u", 
                groups[i].start_distance, groups[i].sub_depth_count, total_speed / groups[i].sub_depth_count, total_signals);
        }
    }
    
    // 发送最终数据
    if (final_report.u8ValueNum > 0) {
        // 构建完整的上报数据包

        // uint16_t BodyDataLen = 0;
        // uint16_t LineDataLen = 0;
        // for(int i = 0;i< final_report.u8ValueNum;i++)
        // {
        //     LineDataLen = sizeof(ReportAUTORotatorValueBody);
        // }
        uint32_t packet_length = sizeof(SeriverCommandHead) + sizeof(ReportAUTORotatorValueBody) * final_report.u8ValueNum + sizeof(SeriverCommandTail);

        final_report.stCommandHead.u32Command = REPORT_AUTO_ROTATOR_VLUE;
        final_report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        final_report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&final_report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        SendDataToDes((uint8_t *)&final_report, packet_length -4, SD_DRIVE_ID, SD_RTU_ID); 
        LOG(LOG_INFO, "Sent final ROTATOR data with %u values", final_report.u8ValueNum);
    }
        
        // 标记最终数据已获取
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bGet_final_data_ROTATOR = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
}


/**
 * 处理最终单波束ADCP数据
 * 按照起点距分组,同一个起点距的多个深度作为子深度数据
 */
void ProcessFinalDopplerData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) {
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No DOPPLER data to process");
        return;
    }
    
    // 用于按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint8_t sub_depth_count;
        struct {
            uint8_t depth;
            uint16_t u16speed;
            uint64_t get_data_time;
        } sub_depths[MAX_SUB_DEEP_NUM];
    } DopplerGroup;
    
    DopplerGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    // 遍历所有数据,按起点距分组
    for (uint32_t i = 0; i < data_count; i++) {
        DopplorResult* doppler_data = (DopplorResult*)(data_array + (i * single_data_length));
        
        // 查找对应的测量记录来获取起点距和深度
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_DOPPLOR, doppler_data->u64GetDataTime);
        if (record) {
            uint32_t start_dist = record->start_distance;
            uint8_t depth = record->depth;
            
            // 查找或创建分组
            bool found = false;
            for (uint32_t j = 0; j < group_count; j++) {
                if (groups[j].start_distance == start_dist) {
                    // 添加到现有分组的子深度
                    if (groups[j].sub_depth_count < MAX_SUB_DEEP_NUM) {
                        // 检查是否已存在相同深度
                        bool depth_exists = false;
                        for (uint8_t k = 0; k < groups[j].sub_depth_count; k++) {
                            if (groups[j].sub_depths[k].depth == depth) {
                                // 如果已存在,选择时间更接近的数据
                                uint64_t current_time_diff = (record->start_time > doppler_data->u64GetDataTime) ? 
                                                           (record->start_time - doppler_data->u64GetDataTime) : 
                                                           (doppler_data->u64GetDataTime - record->start_time);
                                uint64_t existing_time_diff = (groups[j].start_time.u8Second > groups[j].sub_depths[k].get_data_time) ? 
                                                            (groups[j].start_time.u8Second - groups[j].sub_depths[k].get_data_time) : 
                                                            (groups[j].sub_depths[k].get_data_time - groups[j].start_time.u8Second);
                                
                                if (current_time_diff < existing_time_diff) {
                                    groups[j].sub_depths[k].u16speed =(uint16_t)(doppler_data->fSpeed * 1000) ;
                                    groups[j].sub_depths[k].get_data_time = doppler_data->u64GetDataTime;
                                }
                                depth_exists = true;
                                break;
                            }
                        }
                        
                        if (!depth_exists) {
                            groups[j].sub_depths[groups[j].sub_depth_count].depth = depth;
                            groups[j].sub_depths[groups[j].sub_depth_count].u16speed= (uint16_t)(doppler_data->fSpeed * 1000) ;
                            groups[j].sub_depths[groups[j].sub_depth_count].get_data_time = doppler_data->u64GetDataTime;
                            groups[j].sub_depth_count++;
                            
                            // 按深度排序
                            for (uint8_t k = groups[j].sub_depth_count - 1; k > 0; k--) 
                            {
                                if (groups[j].sub_depths[k].depth < groups[j].sub_depths[k-1].depth) {
                                    // 交换
                                    uint8_t temp_depth = groups[j].sub_depths[k].depth;
                                    uint16_t temp_speed = groups[j].sub_depths[k].u16speed;
                                    uint64_t temp_time = groups[j].sub_depths[k].get_data_time;
                                    
                                    groups[j].sub_depths[k].depth = groups[j].sub_depths[k-1].depth;
                                    groups[j].sub_depths[k].u16speed = groups[j].sub_depths[k-1].u16speed;
                                    groups[j].sub_depths[k].get_data_time = groups[j].sub_depths[k-1].get_data_time;
                                    
                                    groups[j].sub_depths[k-1].depth = temp_depth;
                                    groups[j].sub_depths[k-1].u16speed = temp_speed;
                                    groups[j].sub_depths[k-1].get_data_time = temp_time;
                                } else 
                                {
                                    break;
                                }
                            }
                        }
                    }
                    found = true;
                    break;
                }
            }
            
            if (!found && group_count < 50) {
                // 创建新分组
                groups[group_count].start_distance = start_dist;
                groups[group_count].water_level = record->water_level;
                
                // 转换时间
                struct tm time_info = timestamp_to_tm(record->start_time);
                groups[group_count].start_time.u8Year = time_info.tm_year % 100;
                groups[group_count].start_time.u8Month = time_info.tm_mon + 1;
                groups[group_count].start_time.u8Day = time_info.tm_mday;
                groups[group_count].start_time.u8Hour = time_info.tm_hour;
                groups[group_count].start_time.u8Minutes = time_info.tm_min;
                groups[group_count].start_time.u8Second = time_info.tm_sec;
                
                groups[group_count].sub_depths[0].depth = depth;
                groups[group_count].sub_depths[0].u16speed = (uint16_t)(doppler_data->fSpeed * 1000);
                groups[group_count].sub_depths[0].get_data_time = doppler_data->u64GetDataTime;
                groups[group_count].sub_depth_count = 1;
                
                group_count++;
            }
        }
    }
    
    LOG(LOG_DEBUG, "Found %u doppler data groups with sub-depths", group_count);
    
    // 构建最终上报数据结构
    ReportAUTODopplerValue final_report;
    memset(&final_report, 0, sizeof(final_report));
    
    // 设置断面序号和测流序号（需要根据实际情况设置）
    final_report.u16SecitionSeri = 0; // 需要根据实际情况设置
    final_report.u16MeasureSeri = 0;  // 需要根据实际情况设置
    final_report.u8ValueNum = 0;
    
    // 填充测线数据
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) {
        if (groups[i].sub_depth_count > 0) {
            ReportAUTODopplerValueBody* body = &final_report.stSedimentValue[final_report.u8ValueNum];
            
            // 填充基础数据
            body->u32StartDistance = groups[i].start_distance;
            body->u32WaterLevel = groups[i].water_level;
            memcpy(&body->stStartTime, &groups[i].start_time, sizeof(HEX_DATETIME));
            
            // 计算平均流速
            float total_speed = 0.0f;
            for (uint8_t j = 0; j < groups[i].sub_depth_count; j++) {
                total_speed += groups[i].sub_depths[j].u16speed;
            }
            
            // 使用第一个子深度的数据作为主记录
            body->u8deepth = groups[i].sub_depths[0].depth;
            body->u16Speed = (uint16_t)(total_speed / groups[i].sub_depth_count); // 转换为千分之一
            
            // 设置信号强度和系数（需要根据实际情况设置）
            body->u8SignalItensity = 80; // 默认值
            body->u8CV = 100; // 默认系数
            
            final_report.u8ValueNum++;
            
            LOG(LOG_DEBUG, "Final DOPPLER data: start_dist=%u, sub_depths=%u, avg_speed=%.3f", 
                groups[i].start_distance, groups[i].sub_depth_count, total_speed / groups[i].sub_depth_count);
        }
    }
    
    // 发送最终数据
    if (final_report.u8ValueNum > 0) {
        // 构建完整的上报数据包

        uint32_t packet_length = sizeof(SeriverCommandHead) + 5 + sizeof(ReportAUTODopplerValueBody) * final_report.u8ValueNum + sizeof(SeriverCommandTail);
        
            
        final_report.stCommandHead.u32Command = REPORT_AUTO_DOPPLER_VALUE;
        final_report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        final_report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&final_report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
            
            
        SendDataToDes((uint8_t* )&final_report, packet_length - 4, SD_DRIVE_ID, SD_RTU_ID);
        
        LOG(LOG_INFO, "Sent final DOPPLER data with %u values", final_report.u8ValueNum);
        
        
        // 标记最终数据已获取
        pthread_mutex_lock(&g_measurementRecordManager.lock);
        g_measurementRecordManager.bGet_final_data_DOPPLER = true;
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
    } 
}



/**
 * 处理最终走航ADCP数据
 * 按照起点距分组,每包最多10个数据,设置头标志
 */
/**
 * 处理最终走航ADCP数据 - 修改为接收head_flag参数
 */
void ProcessFinalVEADCPData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length, uint8_t head_flag) 
{
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No VE_ADCP data to process");
        return;
    }

    LOG(LOG_DEBUG, "ProcessFinalVEADCPData called with head_flag=%u, data_count=%u", head_flag, data_count);

    #pragma pack(push, 1)
    // 用于按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint16_t data_count;
        struct {
            uint16_t depth;
            uint16_t speed;
            uint64_t get_data_time;
        } data_points[50]; // 假设每个起点距最多50个数据点
    } VEADCPGroup;
    #pragma pack(pop)


    VEADCPGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;

    // 遍历所有数据,按起点距分组
    for (uint32_t i = 0; i < data_count; i++) 
    {
        VE_ADCPResult* ve_adcp_data = (VE_ADCPResult*)(data_array + (i * single_data_length));

        // 查找对应的测量记录来获取起点距和深度
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_VE_ADCP, ve_adcp_data->u64GetDataTime);
        if (record) 
        {
            uint32_t start_dist = record->start_distance;

            // 查找或创建分组
            bool found = false;
            for (uint32_t j = 0; j < group_count; j++) 
            {
                if (groups[j].start_distance == start_dist) 
                {
                    // 添加到现有分组
                    if (groups[j].data_count < 50) 
                    {
                        groups[j].data_points[groups[j].data_count].depth = record->depth;
                        groups[j].data_points[groups[j].data_count].speed = 
                            (uint16_t)(ve_adcp_data->fAbsoluteSpeed * 1000); // 转换为千分之一
                        groups[j].data_points[groups[j].data_count].get_data_time = 
                            ve_adcp_data->u64GetDataTime;
                        groups[j].data_count++;
                    }
                    found = true;
                    break;
                }
            }

            if (!found && group_count < 50) 
            {
                // 创建新分组
                groups[group_count].start_distance = start_dist;
                groups[group_count].water_level = record->water_level;

                // 转换时间
                struct tm time_info = timestamp_to_tm(record->start_time);
                groups[group_count].start_time.u8Year = time_info.tm_year % 100;
                groups[group_count].start_time.u8Month = time_info.tm_mon + 1;
                groups[group_count].start_time.u8Day = time_info.tm_mday;
                groups[group_count].start_time.u8Hour = time_info.tm_hour;
                groups[group_count].start_time.u8Minutes = time_info.tm_min;
                groups[group_count].start_time.u8Second = time_info.tm_sec;

                groups[group_count].data_points[0].depth = record->depth;
                groups[group_count].data_points[0].speed = 
                (uint16_t)(ve_adcp_data->fAbsoluteSpeed * 1000);
                groups[group_count].data_points[0].get_data_time = ve_adcp_data->u64GetDataTime;
                groups[group_count].data_count = 1;

                group_count++;
            }
        }
    }

    LOG(LOG_DEBUG, "Found %u VE_ADCP data groups, total %u data points", group_count, data_count);

    if (group_count == 0) 
    {
        LOG(LOG_WARNING, "No valid VE_ADCP data groups found");
        return;
    }

    // 按起点距排序
    for (uint32_t i = 0; i < group_count - 1; i++) 
    {
        for (uint32_t j = i + 1; j < group_count; j++) 
        {
            if (groups[i].start_distance > groups[j].start_distance) 
            {
                VEADCPGroup temp = groups[i];
                groups[i] = groups[j];
                groups[j] = temp;
            }
        }
    }

    // 构建上报数据包
    uint32_t packet_size = sizeof(Report_ADCP_DATA) + data_count * sizeof(ADCP_DATA_DETAIL) + 
    sizeof(SeriverCommandTail);
    Report_ADCP_DATA* packet = (Report_ADCP_DATA*)malloc(packet_size);
    if (!packet) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for VE_ADCP packet");
        return;
    }

    packet->stCommandHead.u32Command = REPORT_ADCP_DATA;
    packet->stCommandHead.u32CommandLen = packet_size;
    packet->stCommandHead.u32CommandSeri = g_u32CommansSeri++;
    memcpy(packet->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));

    packet->u8HeadFLag = head_flag; // 使用传入的头标志
    packet->u16DataNum = data_count;

    // 填充数据
    uint32_t data_index = 0;
    for (uint32_t group_idx = 0; group_idx < group_count && data_index < data_count; group_idx++) 
    {
        VEADCPGroup* group = &groups[group_idx];
        for (uint32_t i = 0; i < group->data_count && data_index < data_count; i++) 
        {
            packet->stADCPData[data_index].u32StartDistance = group->start_distance;
            packet->stADCPData[data_index].u16Deepth = group->data_points[i].depth;
            packet->stADCPData[data_index].u16Speed = group->data_points[i].speed;
            data_index++;
        }
    }

    // 发送数据包
    SendDataToDes((uint8_t* )packet, packet_size - 4, SD_DRIVE_ID, SD_RTU_ID);

    LOG(LOG_DEBUG, "Sent VE_ADCP packet with head flag %u, data count %u, packet size %u", head_flag, data_count, packet_size);

    free(packet);

    // 标记最终数据已获取
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bGet_final_data_VE_ADCP_BACK = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
}






/**
 * @brief VE_ADCP超时检查线程函数
 * 
 * @param arg 参数（true为往测量,false为返测量）
 * @return void* 
 */
static void* ve_adcp_timeout_check_thread(void* arg) {
    bool is_go_measurement = (bool)arg;
    ADCPTimeoutManager* manager = is_go_measurement ? 
                                   &g_adcp_timeout_manager_go : 
                                   &g_adcp_timeout_manager_back;
    
    LOG(LOG_DEBUG, "VE_ADCP timeout thread started for %s measurement", 
        is_go_measurement ? "GO" : "BACK");
    
    // 等待指定的超时时间
    sleep(manager->timeout_seconds);
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    // 检查是否仍然需要处理
    if (manager->timeout_active) 
    {
        LOG(LOG_WARNING, "VE_ADCP %s measurement timeout after %u seconds! Expected %u packets, received %u packets",
            is_go_measurement ? "GO" : "BACK", 
            manager->timeout_seconds,
            manager->expected_packets,
            manager->received_packets);
        
        // 设置超时标志
        pthread_mutex_lock(&g_measurementRecordManager.lock);
        g_measurementRecordManager.btime_out_flag = true;
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
        
        // 处理超时
        ProcessADCPTimeout(is_go_measurement);
    }
    
    manager->timeout_active = false;
    pthread_mutex_unlock(&manager->timeout_mutex);
    
    LOG(LOG_DEBUG, "VE_ADCP timeout thread finished for %s measurement", 
        is_go_measurement ? "GO" : "BACK");
    
    return NULL;
}

/**
 * @brief 启动ADCP超时定时器
 * 
 * @param is_go_measurement true为往测量,false为返测量
 */
static void StartADCPTimeoutTimer(bool is_go_measurement) {
    ADCPTimeoutManager* manager = is_go_measurement ? 
                                   &g_adcp_timeout_manager_go : 
                                   &g_adcp_timeout_manager_back;
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    // 如果已经有活动的定时器,先停止
    if (manager->timeout_active) {
        StopADCPTimeoutTimer(is_go_measurement);
    }
    
    // 初始化管理器
    manager->is_go_measurement = is_go_measurement;
    manager->timeout_seconds = 300; // 300秒超时,可根据需要调整
    manager->timeout_active = true;
    manager->received_packets = 0;
    manager->expected_packets = 0; // 将在收到第一个包时更新
    
    // 创建超时检查线程
    if (pthread_create(&manager->timeout_thread_id, NULL, 
                       ve_adcp_timeout_check_thread, (void*)is_go_measurement) == 0) {
        pthread_detach(manager->timeout_thread_id);
        LOG(LOG_DEBUG, "Started ADCP timeout timer for %s measurement (%u seconds)", 
            is_go_measurement ? "GO" : "BACK", manager->timeout_seconds);
    } else {
        LOG(LOG_ERROR, "Failed to create ADCP timeout thread");
        manager->timeout_active = false;
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}

/**
 * @brief 停止ADCP超时定时器
 * 
 * @param is_go_measurement true为往测量,false为返测量
 */
void StopADCPTimeoutTimer(bool is_go_measurement) {
    ADCPTimeoutManager* manager = is_go_measurement ? 
                                   &g_adcp_timeout_manager_go : 
                                   &g_adcp_timeout_manager_back;
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    if (manager->timeout_active) {
        manager->timeout_active = false;
        LOG(LOG_DEBUG, "Stopped ADCP timeout timer for %s measurement", 
            is_go_measurement ? "GO" : "BACK");
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}

/**
 * @brief 更新已接收的包数
 * 
 * @param is_go_measurement true为往测量,false为返测量
 * @param current_packet 当前包序号
 * @param total_packets 总包数
 */
static void UpdateReceivedPackets(bool is_go_measurement, uint16_t current_packet, uint16_t total_packets) {
    ADCPTimeoutManager* manager = is_go_measurement ? 
                                   &g_adcp_timeout_manager_go : 
                                   &g_adcp_timeout_manager_back;
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    if (manager->timeout_active) {
        // 如果是第一个包,设置期望的总包数
        if (manager->expected_packets == 0 && total_packets > 0) {
            manager->expected_packets = total_packets;
        }
        
        // 更新已接收包数
        manager->received_packets = current_packet;
        
        LOG(LOG_DEBUG, "Updated packets for %s measurement: current=%u, total=%u, expected=%u", 
            is_go_measurement ? "GO" : "BACK", 
            current_packet, total_packets, manager->expected_packets);
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}

/**
 * @brief 处理ADCP超时
 * 
 * @param is_go_measurement true为往测量,false为返测量
 */
void ProcessADCPTimeout(bool is_go_measurement) {
    LOG(LOG_DEBUG, "Processing ADCP timeout for %s measurement", 
        is_go_measurement ? "GO" : "BACK");
    
    // 发送文件中的数据
    pthread_t send_thread_id;
    if(pthread_create(&send_thread_id, NULL, (void*)SendAllADCPDataFromFiles, NULL) == 0) {
        pthread_detach(send_thread_id);
        LOG(LOG_DEBUG, "SendAllADCPDataFromFiles thread started due to timeout");
    } else {
        LOG(LOG_ERROR, "Failed to create SendAllADCPDataFromFiles thread");
    }
    
    // 计算流量
    if(is_go_measurement) {
        LOG(LOG_DEBUG, "CalculateDischargeFromFile GO (timeout)");
        g_discharge_result_GO = CalculateADCPDischarge(true);
    } else {
        LOG(LOG_DEBUG, "CalculateDischargeFromFile BACK (timeout)");
        g_discharge_result_BACK = CalculateADCPDischarge(false);
    }
    
    // 清理已请求的记录
    CleanupAllRequestedRecordsAfterCompletion();
    
    // 重置标志位
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    if(is_go_measurement) {
        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = false;
    } else {
        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = false;
    }
    LOG(LOG_DEBUG, "Timeout processing complete for %s measurement, cleared flag", 
        is_go_measurement ? "GO" : "BACK");
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
}

/**
 * @brief 初始化ADCP超时管理器
 */
int InitADCPTimeoutManager(void) {
    // 初始化互斥锁
    if (pthread_mutex_init(&g_adcp_timeout_manager_go.timeout_mutex, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize GO ADCP timeout mutex");
        return -1;
    }
    
    if (pthread_mutex_init(&g_adcp_timeout_manager_back.timeout_mutex, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize BACK ADCP timeout mutex");
        pthread_mutex_destroy(&g_adcp_timeout_manager_go.timeout_mutex);
        return -1;
    }
    
    LOG(LOG_DEBUG, "ADCP timeout manager initialized");
    return 0;
}





void HandleReceivedSensorData(uint8_t* packet_data, uint32_t packet_length) {
    if (!packet_data || packet_length < sizeof(ReportSensorData)) {
        LOG(LOG_ERROR, "Invalid sensor data packet received");
        return;
    }

    // === 立即加锁,防止与清理函数竞争 ===
    pthread_mutex_lock(&g_measurementRecordManager.lock);

    ReportSensorData* report_data = (ReportSensorData*)packet_data;
    uint8_t* data_array = packet_data + sizeof(ReportSensorData);
    uint32_t data_count = report_data->u32DataCount;
    uint16_t single_data_length = report_data->u16SingleDataLength;

    /* 报文头只校验了固定长度，data_count 与 single_data_length 完全来自报文。
       若不校验，下游按 data_array + i*len 遍历会堆越界读（短帧/畸形帧可远程触发）。 */
    if (single_data_length == 0 ||
        (uint64_t)data_count * (uint64_t)single_data_length >
            (uint64_t)(packet_length - sizeof(ReportSensorData)))
    {
        LOG(LOG_ERROR, "Invalid sensor data packet: count=%u, single_len=%u, packet_len=%u",
            data_count, single_data_length, packet_length);
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
        return;
    }

    LOG(LOG_DEBUG, "Received sensor data: type=%u, count=%u, packet=%u/%u, isTotalData=%u",
        report_data->u32SensorType, data_count,
        report_data->u16CurrentPacketIndex, report_data->u16TotalPackets,
        report_data->isTotalData);

    // 将传感器类型转换为测量类型
    AUTO_MEASUREMENT_TYPE measurement_type;
    switch (report_data->u32SensorType) {
        case NCS:
            measurement_type = AUTO_MEASUREMENT_NCS;
            break;
        case ROTATOR:
            measurement_type = AUTO_MEASUREMENT_ROTATOR;
            break;
        case ADCP:
            measurement_type = AUTO_MEASUREMENT_DOPPLOR;
            break;
        case VE_ADCP:
            measurement_type = AUTO_MEASUREMENT_VE_ADCP;
            break;
        case MUDS:
            measurement_type = AUTO_MEASUREMENT_MUDS;
            break;
        case TEMPRATURE:
            measurement_type = AUTO_MEASUREMENT_TEMPRATURE;
            break;
        default:
            LOG(LOG_WARNING, "Unknown sensor type received: %u", report_data->u32SensorType);
            pthread_mutex_unlock(&g_measurementRecordManager.lock);
            return;
    }

    // 检查是否为最终数据请求（同时需要报文中的 isTotalData 标志）
    bool is_final_data_request = false;
    bool is_go_measurement = false;
    bool is_back_measurement = false;

    switch (measurement_type) {
        case AUTO_MEASUREMENT_VE_ADCP:
            // VE_ADCP需要特殊处理头尾标志
            is_go_measurement = g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO;
            is_back_measurement = g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK;
            is_final_data_request = (is_go_measurement || is_back_measurement);
            break;
        case AUTO_MEASUREMENT_NCS:
            is_final_data_request = g_measurementRecordManager.bRequestfinal_data_NCS;
            break;
        case AUTO_MEASUREMENT_MUDS:
            is_final_data_request = g_measurementRecordManager.bRequestfinal_data_MUDS;
            break;
        case AUTO_MEASUREMENT_ROTATOR:
            is_final_data_request = g_measurementRecordManager.bRequestfinal_data_ROTATOR;
            break;
        case AUTO_MEASUREMENT_DOPPLOR:
            is_final_data_request = g_measurementRecordManager.bRequestfinal_data_DOPPLER;
            break;
        case AUTO_MEASUREMENT_TEMPRATURE:
            is_final_data_request = g_measurementRecordManager.bRequestfinal_data_TEMP;
            break;
        default:
            break;
    }

    // 临时保存标志,后面解锁后再处理
    bool saved_is_final_data_request = is_final_data_request;
    bool saved_is_go_measurement = is_go_measurement;
    bool saved_is_back_measurement = is_back_measurement;
    AUTO_MEASUREMENT_TYPE saved_measurement_type = measurement_type;
    uint16_t saved_current_packet = report_data->u16CurrentPacketIndex;
    uint16_t saved_total_packets = report_data->u16TotalPackets;
    uint8_t saved_is_total_data = report_data->isTotalData;  // 新增：保存 isTotalData

    // 提前解锁,处理数据时不再访问链表
    pthread_mutex_unlock(&g_measurementRecordManager.lock);

    // 根据不同测量类型处理数据
    // 修改点：只有当 is_final_data_request 为真且报文中的 isTotalData 为 1 时,才按最终数据处理
    if (saved_is_final_data_request && saved_is_total_data) 
    {
        LOG(LOG_DEBUG, "Processing final data for type: %s, packet %u/%u",
            pDataTypeName[saved_measurement_type], saved_current_packet, saved_total_packets);

        switch (saved_measurement_type) 
        {
            case AUTO_MEASUREMENT_VE_ADCP:
                // VE_ADCP最终数据处理：保存到文件
                if (saved_current_packet < 10) 
                {
                    if (saved_is_go_measurement && g_adcp_timeout_manager_go.timeout_active == false) 
                    {
                        StartADCPTimeoutTimer(true);
                    } 
                    else if (saved_is_back_measurement && g_adcp_timeout_manager_back.timeout_active == false) 
                    {
                        StartADCPTimeoutTimer(false);
                    }
                }

                // 更新已接收包数
                if (saved_is_go_measurement) 
                {
                    UpdateReceivedPackets(true, saved_current_packet, saved_total_packets);
                } 
                else if (saved_is_back_measurement) 
                {
                    UpdateReceivedPackets(false, saved_current_packet, saved_total_packets);
                }

                // 处理并保存到文件
                if (saved_is_go_measurement) 
                {
                    ProcessAndSaveVEADCPFinalData(data_array, data_count, single_data_length, true);
                } 
                else if (saved_is_back_measurement) 
                {
                    ProcessAndSaveVEADCPFinalData(data_array, data_count, single_data_length, false);
                }
                break;

            case AUTO_MEASUREMENT_MUDS:
                // 启动MUDS超时定时器
                if (saved_current_packet < 3 && !g_muds_timeout_manager.timeout_active) 
                {
                    StartGenericTimeoutTimer(&g_muds_timeout_manager, saved_measurement_type);
                }
                // 更新已接收包数
                UpdateGenericTimeoutTimer(&g_muds_timeout_manager, saved_current_packet, saved_total_packets);
                // 处理并保存MUDS数据到文件
                ProcessAndSaveMudsFinalData(data_array, data_count, single_data_length);
                break;

            case AUTO_MEASUREMENT_ROTATOR:
                // 启动ROTATOR超时定时器
                if (saved_current_packet < 3 && !g_rotator_timeout_manager.timeout_active) {
                    StartGenericTimeoutTimer(&g_rotator_timeout_manager, saved_measurement_type);
                }
                // 更新已接收包数
                UpdateGenericTimeoutTimer(&g_rotator_timeout_manager, saved_current_packet, saved_total_packets);
                // 处理并保存ROTATOR数据到文件
                ProcessAndSaveRotatorFinalData(data_array, data_count, single_data_length);
                break;

            case AUTO_MEASUREMENT_DOPPLOR:
                // 启动DOPPLOR超时定时器（如果需要）
                if (saved_current_packet < 3 && !g_dopplor_timeout_manager.timeout_active) {
                    StartGenericTimeoutTimer(&g_dopplor_timeout_manager, saved_measurement_type);
                }
                // 更新已接收包数
                UpdateGenericTimeoutTimer(&g_dopplor_timeout_manager, saved_current_packet, saved_total_packets);
                // 处理并保存DOPPLOR数据到文件
                ProcessAndSaveDopplorFinalData(data_array, data_count, single_data_length);
                break;

            case AUTO_MEASUREMENT_NCS:
                // NCS数据处理（使用原有方式）
                ProcessFinalSensorData(saved_measurement_type, data_array, data_count, single_data_length);
                break;

            default:
                LOG(LOG_WARNING, "Unknown measurement type for final data: %d", saved_measurement_type);
                break;
        }

        // 检查是否接收完所有数据或超时
        bool is_complete = (saved_current_packet == saved_total_packets) || g_measurementRecordManager.btime_out_flag;

        if (is_complete) {
            // 停止超时定时器
            switch (saved_measurement_type) {
                case AUTO_MEASUREMENT_VE_ADCP:
                    if (saved_is_go_measurement) {
                        StopADCPTimeoutTimer(true);
                    } else if (saved_is_back_measurement) {
                        StopADCPTimeoutTimer(false);
                    }
                    break;
                case AUTO_MEASUREMENT_MUDS:
                    StopGenericTimeoutTimer(&g_muds_timeout_manager);
                    break;
                case AUTO_MEASUREMENT_ROTATOR:
                    StopGenericTimeoutTimer(&g_rotator_timeout_manager);
                    break;
                case AUTO_MEASUREMENT_DOPPLOR:
                    StopGenericTimeoutTimer(&g_dopplor_timeout_manager);
                    break;
                default:
                    break;
            }

            // 从文件读取数据并发送
            switch (saved_measurement_type) {
                case AUTO_MEASUREMENT_VE_ADCP:
                {
                    // 发送文件中的ADCP数据
                    pthread_t ThreadID;
                    if (pthread_create(&ThreadID, NULL, (void*)SendAllADCPDataFromFiles, NULL) == 0) {
                        pthread_detach(ThreadID);
                        LOG(LOG_DEBUG, "SendAllADCPDataFromFiles thread id %lu start success!", (unsigned long)ThreadID);
                    } else {
                        LOG(LOG_ERROR, "SendAllADCPDataFromFiles thread creat error!");
                    }

                    // 计算流量
                    if (saved_is_go_measurement == true) {
                        LOG(LOG_DEBUG, "CalculateDischargeFromFile GO");
                        g_discharge_result_GO = CalculateADCPDischarge(true);
                    } else if (saved_is_back_measurement) {
                        LOG(LOG_DEBUG, "CalculateDischargeFromFile BACK");
                        g_discharge_result_BACK = CalculateADCPDischarge(false);
                    }
                    break;
                }

                case AUTO_MEASUREMENT_MUDS:
                    // 从文件读取MUDS数据并发送
                    SendMudsDataFromFile();
                    break;

                case AUTO_MEASUREMENT_ROTATOR:
                    // 从文件读取ROTATOR数据并发送
                    SendRotatorDataFromFile();
                    break;

                case AUTO_MEASUREMENT_DOPPLOR:
                    // 从文件读取DOPPLOR数据并发送
                    SendDopplorDataFromFile();
                    break;

                default:
                    break;
            }

            // 清理已请求的记录
            CleanupAllRequestedRecordsAfterCompletion();

            // 重置标志位
            pthread_mutex_lock(&g_measurementRecordManager.lock);
            g_measurementRecordManager.btime_out_flag = false;

            switch (saved_measurement_type) {
                case AUTO_MEASUREMENT_VE_ADCP:
                    if (saved_is_go_measurement == true) {
                        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = false;
                    } else if (saved_is_back_measurement) {
                        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = false;
                    }
                    break;
                case AUTO_MEASUREMENT_MUDS:
                    g_measurementRecordManager.bRequestfinal_data_MUDS = false;
                    break;
                case AUTO_MEASUREMENT_ROTATOR:
                    g_measurementRecordManager.bRequestfinal_data_ROTATOR = false;
                    break;
                case AUTO_MEASUREMENT_DOPPLOR:
                    g_measurementRecordManager.bRequestfinal_data_DOPPLER = false;
                    break;
                default:
                    break;
            }

            pthread_mutex_unlock(&g_measurementRecordManager.lock);
        }
    }
    
    else // 其他传感器类型按原有逻辑处理（单包数据）
    {
        // 原有单条数据处理模式
        ProcessSingleSensorData(saved_measurement_type, data_array, data_count, single_data_length);
    }

    LOG(LOG_INFO, "Processed %u sensor data records, type=%s, packet=%u/%u, final_mode=%u",
                                        data_count, pDataTypeName[saved_measurement_type],
                                        saved_current_packet, saved_total_packets,
                                        saved_is_final_data_request && saved_is_total_data);
}





MeasurementRecord* FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_TYPE type, uint64_t u64GetDataTime) {
    // 注意：调用者必须已经持有 g_measurementRecordManager.lock
    
    char time_str[32];
    FormatTimeMsToString(u64GetDataTime, time_str, sizeof(time_str));
    LOG(LOG_DEBUG, "FindMeasurementRecordByDataTime: Looking for type=%s, data_time=%s",pDataTypeName[type], time_str);
    
    MeasurementRecord* current = g_measurementRecordManager.head;
    MeasurementRecord* best_match = NULL;
    uint64_t min_time_diff = UINT64_MAX;
    uint32_t record_index = 0;
    uint64_t maxTimeGap = 0;
    while (current) 
    {
        record_index++; 
        if (current->measurement_type == type && !current->final_data_sent && !current->data_received) 
        {
            uint64_t time_diff = (current->start_time > u64GetDataTime) ? (current->start_time - u64GetDataTime) : (u64GetDataTime - current->start_time);
                             
            maxTimeGap = (type == AUTO_MEASUREMENT_VE_ADCP)? 10 * 1000 :40 * 1000;  //走航ADCP按10秒找,其他类型按30秒找
            
            if (time_diff < maxTimeGap && time_diff < min_time_diff) 
            {
                min_time_diff = time_diff;
                best_match = current;
            }
        }
        current = current->next;
    }
    
    if (best_match) 
    {
        LOG(LOG_DEBUG, "Found measurement record: ID=%u", best_match->record_id);
    } 
    else 
    {
        //LOG(LOG_DEBUG, "No suitable measurement record found for type=%s", pDataTypeName[type]);
    }  
    return best_match;
}


/**
 * 标记测量记录为已请求数据
 * 在成功发送数据后调用,但记录仍保留在队列中
 */
int MarkMeasurementRecordAsRequested(MeasurementRecord* record) {
    if (!record) {
        return -1;
    }
    
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    record->data_requested = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    LOG(LOG_DEBUG, "Marked record ID: %u as requested (but not removed)", record->record_id);
    return 0;
}

/**
 * 发送单个测量数据
 * A主机调用此函数通过手动测量接口发送单个数据点
 */
int SendSingleMeasurementData(MeasurementRecord* record, void* single_data, AUTO_MEASUREMENT_TYPE type) {
    if (!record || !single_data) {
        return ERROR;
    }
    
    int result = ERROR;
    
    switch (type) 
    {
        case AUTO_MEASUREMENT_NCS: 
        {
            NCSSpeedData* ncs_data = (NCSSpeedData*)single_data;
            ReportManuNoTouchSpeedBody ncs_body;
            
            ncs_body.u32StartDistance = record->start_distance;
            
            // 转换时间格式（需要实现时间转换函数）
            // convert_time_to_hex((time_t)record->start_time, &ncs_body.stStartTime);
            ncs_body.u16Speed = (uint16_t)(ncs_data->fSpeed * 1000);
            ncs_body.u8SignalForce = ncs_data->u8SingalForce;
            ncs_body.u16Angle = ncs_data->u16Angle;
            
            result = report_manu_NCS_value(SD_DRIVE_ID, SD_RTU_ID, ncs_body);
            break;
        }
        
        case AUTO_MEASUREMENT_MUDS: {
            SedimentResult* muds_data = (SedimentResult*)single_data;
            ReportManuMudsBody muds_body;
            
            muds_body.u32StartDistance = record->start_distance;
            muds_body.u8Deepth = record->depth;
            muds_body.u32AvagMuds = (uint32_t)(muds_data->fResult * 100);
            muds_body.u8detailResultNum = 1;
            // convert_time_to_hex((time_t)record->start_time, &muds_body.stStartTime);
            struct tm time = timestamp_to_tm(muds_data->u64GetDataTime);
            muds_body.atDtailResult[0].u8Hour = time.tm_hour;
            muds_body.atDtailResult[0].u8Minute = time.tm_min;
            muds_body.atDtailResult[0].u8Second = time.tm_sec;
            muds_body.atDtailResult[0].u32Result = (uint32_t)(muds_data->fResult * 100);


            LOG(LOG_DEBUG,"report_manu_sediment_value ,time is %02d:%02d:%02d",
                                                muds_body.atDtailResult[0].u8Hour,
                                                muds_body.atDtailResult[0].u8Minute,
                                                muds_body.atDtailResult[0].u8Second);
            result = report_manu_sediment_value(SD_DRIVE_ID, SD_RTU_ID, muds_body);
            break;
        }
        
         case AUTO_MEASUREMENT_ROTATOR: {
        //     RotatorResult* rotator_data = (RotatorResult*)single_data;
        //     ReportManuRotatorBody rotator_body;
            
        //     rotator_body.u32StartDistance = record->start_distance;
        //     rotator_body.u32WaterLevel = record->water_level;
        //     // convert_time_to_hex((time_t)record->start_time, &rotator_body.stStartTime);
        //     rotator_body.u16Speed = (uint16_t)(rotator_data->fSpeed * 100); // 转换为cm/s
        //     rotator_body.u8duration = 60; // 默认60秒,根据实际情况调整
        //     rotator_body.u16SignalNum = rotator_data->u32SignalNum;
        //     rotator_body.u8deepth = record->depth;
            
        //     result = report_manu_Rotator_value(SD_CAR_ID, SD_DRIVE_ID, rotator_body);
            break;
        }
        
        case AUTO_MEASUREMENT_DOPPLOR: {
            DopplorResult* doppler_data = (DopplorResult*)single_data;
            ReportManuDopplerBody doppler_body;
            
            doppler_body.u32StartDistance = record->start_distance;
            doppler_body.u8Deepth = record->depth;
            
            doppler_body.u16Speed = (uint16_t)(doppler_data->fSpeed * 1000);

            result = report_manu_Doppler_value(SD_DRIVE_ID, SD_RTU_ID, doppler_body);
            break;
        }
        
        case AUTO_MEASUREMENT_VE_ADCP: {
            VE_ADCPResult* ve_adcp_data = (VE_ADCPResult*)single_data;
            ReportVE_ADCPSpeedBody ve_adcp_body;
            
            ve_adcp_body.u32StartDistance = record->start_distance;
            ve_adcp_body.u16Speed = (uint16_t)(ve_adcp_data->fAbsoluteSpeed * 1000);
            
            report_VE_ADCP_value(SD_DRIVE_ID, SD_RTU_ID, ve_adcp_body);
            result = SUCCESS; // 假设VE_ADCP总是成功
            break;
        }
        
        case AUTO_MEASUREMENT_TEMPRATURE: {
            // 温度数据的手动上报接口需要您提供
            // 这里可以添加温度数据的手动上报逻辑
            LOG(LOG_DEBUG, "Temperature data manual reporting not implemented yet");
            result = SUCCESS;
            break;
        }
        
        default:
            LOG(LOG_WARNING, "Unknown measurement type for single data sending: %d", type);
            break;
    }
    
    if (result == SUCCESS) {
        LOG(LOG_DEBUG, "Successfully sent single measurement data: type=%s, start_distance=%u, depth=%u",
            pDataTypeName[type], record->start_distance, record->depth);
    } else {
        LOG(LOG_ERROR, "Failed to send single measurement data: type=%d", type);
    }
    
    return result;
}





// 在 MeasurementDataStore.c 中添加
void verify_struct_sizes(void) {
    LOG(LOG_DEBUG, "=== Structure Size Verification ===");
    LOG(LOG_DEBUG, "sizeof(MeasurementRecord) = %zu", sizeof(MeasurementRecord));
    LOG(LOG_DEBUG, "sizeof(VE_ADCPResult) = %zu", sizeof(VE_ADCPResult));
    LOG(LOG_DEBUG, "sizeof(bool) = %zu", sizeof(bool));
    LOG(LOG_DEBUG, "=== End Verification ===");
}






/**
 * 初始化ADCP文件存储系统
 */
int InitADCPFileStorage(void) {
    LOG(LOG_DEBUG, "Initializing ADCP file storage");
    
    // 创建互斥锁
    if (pthread_mutex_init(&g_adcp_file_mutex, NULL) != 0) {
        LOG(LOG_ERROR, "Failed to initialize ADCP file mutex");
        return -1;
    }
    
    // 检查并创建文件
    FILE* file = fopen(ADCP_GO_DATA_FILE, "a");
    if (!file) {
        LOG(LOG_ERROR, "Failed to create/open ADCP GO data file: %s", ADCP_GO_DATA_FILE);
        return -1;
    }
    fclose(file);
    
    file = fopen(ADCP_BACK_DATA_FILE, "a");
    if (!file) {
        LOG(LOG_ERROR, "Failed to create/open ADCP BACK data file: %s", ADCP_BACK_DATA_FILE);
        return -1;
    }
    fclose(file);
    
    LOG(LOG_INFO, "ADCP file storage initialized successfully");
    return 0;
}

/**
 * 将单条ADCP数据保存到CSV文件
 */
int SaveADCPDataToFile(bool is_go_measurement, uint32_t start_distance, uint16_t depth, uint16_t speed) {
    const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;
    char line[MAX_CSV_LINE_SIZE];
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(filename, "a");  // 追加模式
    if (!file) 
    {
        LOG(LOG_ERROR, "Failed to open ADCP data file: %s", filename);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }
    
    // 格式：起点距,深度,流速
    snprintf(line, sizeof(line), "%u,%u,%u\n", start_distance, depth, speed);
    
    size_t written = fwrite(line, 1, strlen(line), file);
    fclose(file);
    
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    if (written != strlen(line)) {
        LOG(LOG_ERROR, "Failed to write ADCP data to file: %s", filename);
        return -1;
    }
    
    LOG(LOG_DEBUG, "Saved ADCP data to %s: start_distance=%u, depth=%u, speed=%u",
        filename, start_distance, depth, speed);
    
    return 0;
}

/**
 * 修改ProcessAndSaveVEADCPFinalData函数,修复起点距单位问题,添加线程安全保护
 */
int ProcessAndSaveVEADCPFinalData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length, bool is_go_measurement) 
{
    if (!data_array || data_count == 0) 
    {
        LOG(LOG_WARNING, "No VE_ADCP data to process and save");
        return 0;
    }

    LOG(LOG_DEBUG, "Processing and saving %u VE_ADCP data points with depth validation (is_go=%u)", 
        data_count, is_go_measurement);

    // === 加锁保护断面数据和水位访问 ===
    // 这里需要根据您的实际代码结构添加合适的锁
    // 假设有一个全局锁用于保护断面数据和水位
    // pthread_mutex_lock(&g_section_data_mutex);
    
    // 复制断面数据和水位到局部变量,避免在计算过程中被修改
    SetSection_new local_section;
    
    uint32_t local_water_level;
    
    // 复制断面数据（注意：断面数可能很大,这里只复制基本信息）
    memset(&local_section, 0, sizeof(local_section));
    local_section.u16SectionNum = g_stSection_new.u16SectionNum;
    local_water_level = g_u32waterLevel;
    
    // 只复制部分断面数据,避免栈溢出
    const int MAX_SECTION_TO_COPY = MAX_LINE_NUM; // 根据实际需要调整
    int copy_count = (local_section.u16SectionNum < MAX_SECTION_TO_COPY) ? 
                     local_section.u16SectionNum : MAX_SECTION_TO_COPY;
    
    for (int i = 0; i < copy_count; i++) 
    {
        local_section.stSection[i] = g_stSection_new.stSection[i];
    }
    
    LOG(LOG_DEBUG, "Copied section data: section_num=%u, water_level=%u", 
        local_section.u16SectionNum, local_water_level);
    
    // === 解锁 ===
    // pthread_mutex_unlock(&g_section_data_mutex);
    
    // 创建临时数组存储数据和对应的起点距
    typedef struct {
        uint32_t start_distance;
        uint16_t depth;
        uint16_t speed;
        uint64_t timestamp;
        bool depth_corrected;  // 标记深度是否被校正
    } TempADCPData;

    TempADCPData* temp_data = (TempADCPData*)malloc(data_count * sizeof(TempADCPData));
    if (!temp_data) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for temporary ADCP data");
        return 0;
    }

    uint32_t valid_count = 0;
    uint32_t depth_corrected_count = 0;

    // === 加锁访问链表 ===
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    // 处理所有数据点
    for (uint32_t i = 0; i < data_count; i++) 
    {
        uint8_t* single_data = data_array + (i * single_data_length);
        VE_ADCPResult* ve_adcp_data = (VE_ADCPResult*)single_data;

        // 在锁保护下查找记录
        MeasurementRecord* record = NULL;
        MeasurementRecord* current = g_measurementRecordManager.head;
        uint64_t min_time_diff = UINT64_MAX;
        
        while (current) 
        {
            if (current->measurement_type == AUTO_MEASUREMENT_VE_ADCP && !current->final_data_sent && !current->data_received) 
            {
                
                uint64_t time_diff = (current->start_time > ve_adcp_data->u64GetDataTime) ? 
                                   (current->start_time - ve_adcp_data->u64GetDataTime) : 
                                   (ve_adcp_data->u64GetDataTime - current->start_time);
                
                if (time_diff < 30 * 1000 && time_diff < min_time_diff) {
                    min_time_diff = time_diff;
                    record = current;
                }
            }
            current = current->next;
        }
        
        if (record) 
        {
            // 获取原始水深（从VE_ADCP数据中获取,转换为厘米）
            uint16_t original_depth_cm = (uint16_t)(ve_adcp_data->fAvageDepth * 100);
            uint16_t final_depth_cm = original_depth_cm;
            bool depth_corrected = false;
             // 记录中是沿缆绳走的长度,要转换为距离
            record->start_distance = cableLengthToStartDistance(&local_section, record->start_distance); 
            // 应用深度校验策略：如果断面数据可用,进行深度校正
            // if (local_section.u16SectionNum > 0 && copy_count > 1) {
            //     // 查找起点距对应的断面区间并计算插值水深
            //     double interpolated_depth_cm = 0.0;
                
            //     // 查找起点距对应的断面区间
            //     bool found_interval = false;
            //     for (int j = 0; j < copy_count - 1; j++) 
            //     {
            //         // 断面起点距单位已经是厘米,不需要乘以100
            //         uint32_t section_start_cm = local_section.stSection[j].u32StartDestence;
            //         uint32_t section_end_cm = local_section.stSection[j + 1].u32StartDestence;
                    
            //         LOG(LOG_INFO, "Checking interval %d: [%u, %u] cm, record distance=%u cm", j, section_start_cm, section_end_cm, record->start_distance);
                   
                    
            //         if (record->start_distance >= section_start_cm && record->start_distance <= section_end_cm) 
            //         {
            //             // 线性插值计算河底高程（厘米）
            //             double ratio = 0.0;
            //             if (section_end_cm != section_start_cm) 
            //             {
            //                 ratio = (double)(record->start_distance - section_start_cm) / (double)(section_end_cm - section_start_cm);
            //             }
                        
            //             // 河底高程单位也是厘米
            //             double river_bed_elevation_cm1 = local_section.stSection[j].u32RiverBedElevation;
            //             double river_bed_elevation_cm2 = local_section.stSection[j + 1].u32RiverBedElevation;
                        
            //             double river_bed_elevation_cm = river_bed_elevation_cm1 + (river_bed_elevation_cm2 - river_bed_elevation_cm1) * ratio;
                        
            //             // 水位单位是厘米
            //             double water_level_cm = local_water_level;
                        
            //             // 计算最大允许水深：水位 - 河底高程
            //             double max_allowed_depth_cm = water_level_cm - river_bed_elevation_cm;
                        
            //             if (max_allowed_depth_cm < 0) 
            //             {
            //                 max_allowed_depth_cm = 0;
            //             }
                        
            //             // 设置插值深度
            //             interpolated_depth_cm = max_allowed_depth_cm;
            //             found_interval = true;
                        
            //             LOG(LOG_INFO, "Found interval: start_dist=%u, river_bed=%.2fcm, water_level=%.2fcm, max_depth=%.2fcm", 
            //                 record->start_distance, river_bed_elevation_cm, water_level_cm, max_allowed_depth_cm);
                        
            //             // 如果原始水深与断面插值深度相差超过±5cm,使用断面插值深度
            //             int depth_diff = (int)original_depth_cm - (int)interpolated_depth_cm;
            //             if (abs(depth_diff) > 5) 
            //             {
            //                 final_depth_cm = (uint16_t)interpolated_depth_cm;
            //                 depth_corrected = true;
            //                 depth_corrected_count++;
                            
            //                 LOG(LOG_INFO, "Depth corrected: start_distance=%ucm, original=%ucm, corrected=%ucm, diff=%dcm", 
            //                     record->start_distance, original_depth_cm, final_depth_cm, depth_diff);
            //             } 
            //             else 
            //             {
            //                 LOG(LOG_INFO, "Depth within tolerance: start_distance=%ucm, original=%ucm, interpolated=%.2fcm, diff=%dcm", 
            //                     record->start_distance, original_depth_cm, interpolated_depth_cm, depth_diff);
            //             }
            //             break;
            //         }
            //     }
                
            //     // 如果起点距超出断面范围,使用最近的断面
            //     if (!found_interval) 
            //     {
            //         LOG(LOG_DEBUG, "No section interval found for start_distance=%ucm, section range=[%u, %u]cm", 
            //             record->start_distance, 
            //             local_section.stSection[0].u32StartDestence,
            //             local_section.stSection[copy_count-1].u32StartDestence);
                        
            //         if (record->start_distance < local_section.stSection[0].u32StartDestence) 
            //         {
            //             // 使用第一个断面
            //             double river_bed_elevation_cm = local_section.stSection[0].u32RiverBedElevation;
            //             double water_level_cm = local_water_level;
            //             double max_allowed_depth_cm = water_level_cm - river_bed_elevation_cm;
                        
            //             if (max_allowed_depth_cm < 0) 
            //             {
            //                 max_allowed_depth_cm = 0;
            //             }
                        
            //             interpolated_depth_cm = max_allowed_depth_cm;
                        
            //             int depth_diff = (int)original_depth_cm - (int)interpolated_depth_cm;
            //             if (abs(depth_diff) > 5) 
            //             {
            //                 final_depth_cm = (uint16_t)interpolated_depth_cm;
            //                 depth_corrected = true;
            //                 depth_corrected_count++;
            //                 LOG(LOG_DEBUG, "Out of range - using first section: start_distance=%ucm, original=%ucm, corrected=%ucm, diff=%dcm", 
            //                     record->start_distance, original_depth_cm, final_depth_cm, depth_diff);
            //             }
            //         } 
            //         else if (record->start_distance > local_section.stSection[copy_count - 1].u32StartDestence) 
            //         {
            //             // 使用最后一个断面
            //             double river_bed_elevation_cm = local_section.stSection[copy_count - 1].u32RiverBedElevation;
            //             double water_level_cm = local_water_level;
            //             double max_allowed_depth_cm = water_level_cm - river_bed_elevation_cm;
                        
            //             if (max_allowed_depth_cm < 0) 
            //             {
            //                 max_allowed_depth_cm = 0;
            //             }
                        
            //             interpolated_depth_cm = max_allowed_depth_cm;
                        
            //             int depth_diff = (int)original_depth_cm - (int)interpolated_depth_cm;
            //             if (abs(depth_diff) > 5) {
            //                 final_depth_cm = (uint16_t)interpolated_depth_cm;
            //                 depth_corrected = true;
            //                 depth_corrected_count++;
            //                 LOG(LOG_DEBUG, "Out of range - using last section: start_distance=%ucm, original=%ucm, corrected=%ucm, diff=%dcm", 
            //                     record->start_distance, original_depth_cm, final_depth_cm, depth_diff);
            //             }
            //         }
            //     }
            // } 
            // else 
            // {
            //     LOG(LOG_DEBUG, "No valid section data available (section_num=%u, copy_count=%d), using original depth: start_distance=%ucm, depth=%ucm", 
            //         local_section.u16SectionNum, copy_count, record->start_distance, original_depth_cm);
            // }
            
            // 存储数据（使用校正后的深度）
            temp_data[valid_count].start_distance = record->start_distance;
            temp_data[valid_count].depth = final_depth_cm;  // 使用校正后的深度
            temp_data[valid_count].speed = (uint16_t)(ve_adcp_data->fAbsoluteSpeed * 1000);
            temp_data[valid_count].timestamp = ve_adcp_data->u64GetDataTime;
            temp_data[valid_count].depth_corrected = depth_corrected;
            valid_count++;

            // 标记记录为已处理
            record->final_data_sent = true;
            record->data_requested = true;
        } 
        else 
        {
            char data_time_str[32];
            FormatTimeMsToString(ve_adcp_data->u64GetDataTime, data_time_str, sizeof(data_time_str));
            LOG(LOG_WARNING, "No measurement record found for VE_ADCP data time: %s, speed=%.3f, depth=%.3f", 
                data_time_str, ve_adcp_data->fAbsoluteSpeed, ve_adcp_data->fAvageDepth);
        }
    }
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    // === 解锁 ===

    if (valid_count == 0) 
    {
        free(temp_data);
        LOG(LOG_WARNING, "No valid ADCP data to save");
        return 0;
    }

    // 按起点距排序（往测量从小到大,返测量从大到小）
    for (uint32_t i = 0; i < valid_count - 1; i++) 
    {
        for (uint32_t j = i + 1; j < valid_count; j++) 
        {
            bool should_swap = false;

            if (is_go_measurement) 
            {
                // 往测量：按起点距从小到大排序
                should_swap = temp_data[i].start_distance > temp_data[j].start_distance;
            } 
            else 
            {
                // 返测量：按起点距从大到小排序
                should_swap = temp_data[i].start_distance < temp_data[j].start_distance;
            }

            if (should_swap) 
            {
                TempADCPData temp = temp_data[i];
                temp_data[i] = temp_data[j];
                temp_data[j] = temp;
            }
        }
    }

    // 保存排序后的数据到文件
    int saved_count = 0;
    for (uint32_t i = 0; i < valid_count; i++) 
    {
        int result = SaveADCPDataToFile(is_go_measurement, 
                                        temp_data[i].start_distance, 
                                        temp_data[i].depth,  // 使用校正后的深度
                                        temp_data[i].speed);

        if (result == 0) 
        {
            saved_count++;
            if (temp_data[i].depth_corrected) 
            {
                LOG(LOG_DEBUG, "Saved ADCP data[%u] (DEPTH CORRECTED): start_distance=%u, depth=%u, speed=%u", 
                    i, temp_data[i].start_distance, temp_data[i].depth, temp_data[i].speed);
            } 
            else 
            {
                LOG(LOG_DEBUG, "Saved ADCP data[%u]: start_distance=%u, depth=%u, speed=%u", 
                    i, temp_data[i].start_distance, temp_data[i].depth, temp_data[i].speed);
            }
        } 
        else 
        {
            LOG(LOG_ERROR, "Failed to save ADCP data point %u", i);
        }
    }

    free(temp_data);

    LOG(LOG_INFO, "Processed and saved %u VE_ADCP data points (is_go=%u), %u depth corrections applied", 
        saved_count, is_go_measurement, depth_corrected_count);

    return saved_count;
}



/**
 * 清除ADCP数据文件内容
 */
int ClearADCPDataFile(bool is_go_measurement) {
    const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(filename, "w");  // 写模式,清空文件
    if (!file) {
        LOG(LOG_ERROR, "Failed to clear ADCP data file: %s", filename);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }
    
    fclose(file);
    
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_INFO, "Cleared ADCP data file: %s", filename);
    
    // 更新MeasurementRecordManager中的标志
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    if (is_go_measurement) {
        g_measurementRecordManager.bGet_final_data_VE_ADCP_GO = false;
        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = false;
    } 
    else {
        g_measurementRecordManager.bGet_final_data_VE_ADCP_BACK = false;
        g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = false;
    }
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    return 0;
}







/**
 * 根据断面数据校正水深
 */
static uint16_t correct_depth_by_section(uint32_t start_distance_cm, uint16_t original_depth_cm) {
    // 如果没有断面数据,返回原始水深
    if (g_stSection_new.u16SectionNum == 0) {
        return original_depth_cm;
    }
    
    // 查找起点距对应的断面区间
    for (int i = 0; i < g_stSection_new.u16SectionNum - 1; i++) {
        // 断面起点距单位转换为厘米
        uint32_t section_start_cm = g_stSection_new.stSection[i].u32StartDestence * 100;
        uint32_t section_end_cm = g_stSection_new.stSection[i + 1].u32StartDestence * 100;
        
        if (start_distance_cm >= section_start_cm && start_distance_cm <= section_end_cm) {
            // 线性插值计算河底高程（厘米）
            double ratio = (double)(start_distance_cm - section_start_cm) / 
                          (double)(section_end_cm - section_start_cm);
            double river_bed_elevation_cm = g_stSection_new.stSection[i].u32RiverBedElevation * 100 + 
                                           (g_stSection_new.stSection[i + 1].u32RiverBedElevation * 100 - 
                                            g_stSection_new.stSection[i].u32RiverBedElevation * 100) * ratio;
            
            // 计算最大允许水深：水位 - 河底高程
            double max_allowed_depth_cm = g_u32waterLevel * 100 - river_bed_elevation_cm;
            
            // 如果水深超过最大允许水深,则使用最大允许水深
            if (original_depth_cm > max_allowed_depth_cm && max_allowed_depth_cm > 0) {
                return (uint16_t)max_allowed_depth_cm;
            }
            break;
        }
    }
    
    // 如果起点距超出断面范围,使用最近的断面
    if (start_distance_cm < g_stSection_new.stSection[0].u32StartDestence * 100) {
        // 使用第一个断面
        double river_bed_elevation_cm = g_stSection_new.stSection[0].u32RiverBedElevation * 100;
        double max_allowed_depth_cm = g_u32waterLevel * 100 - river_bed_elevation_cm;
        
        if (original_depth_cm > max_allowed_depth_cm && max_allowed_depth_cm > 0) {
            return (uint16_t)max_allowed_depth_cm;
        }
    } 
    else if (start_distance_cm > g_stSection_new.stSection[g_stSection_new.u16SectionNum - 1].u32StartDestence * 100) {
        // 使用最后一个断面
        double river_bed_elevation_cm = g_stSection_new.stSection[g_stSection_new.u16SectionNum - 1].u32RiverBedElevation * 100;
        double max_allowed_depth_cm = g_u32waterLevel * 100 - river_bed_elevation_cm;
        
        if (original_depth_cm > max_allowed_depth_cm && max_allowed_depth_cm > 0) {
            return (uint16_t)max_allowed_depth_cm;
        }
    }
    
    // 没有需要校正的情况,返回原始水深
    return original_depth_cm;
}

/**
 * 在缓冲区中查找邻近点的流速
 */
static uint16_t find_nearby_speed_in_buffer(ADCP_DATA_DETAIL* buffer, uint32_t count, 
                                           uint32_t index, uint32_t window) {
    uint32_t start = (index > window) ? index - window : 0;
    uint32_t end = (index + window < count) ? index + window : count - 1;
    
    uint32_t sum = 0;
    uint32_t valid_count = 0;
    
    for (uint32_t i = start; i <= end; i++) {
        if (i != index && buffer[i].u16Speed > 0) {
            sum += buffer[i].u16Speed;
            valid_count++;
        }
    }
    
    return (valid_count > 0) ? (uint16_t)(sum / valid_count) : 0;
}

/**
 * 在缓冲区中计算加权平均流速
 */
static uint16_t calculate_weighted_speed_in_buffer(ADCP_DATA_DETAIL* buffer, uint32_t count, 
                                                  uint32_t index) {
    uint32_t total_weight = 0;
    uint32_t weighted_sum = 0;
    
    // 使用前后各2个点的加权平均
    for (int offset = -2; offset <= 2; offset++) {
        int pos = index + offset;
        if (pos >= 0 && pos < (int)count && pos != (int)index) {
            int weight = 3 - abs(offset); // 距离越近,权重越高
            weighted_sum += buffer[pos].u16Speed * weight;
            total_weight += weight;
        }
    }
    
    return (total_weight > 0) ? (uint16_t)(weighted_sum / total_weight) : buffer[index].u16Speed;
}

/**
 * 在缓冲区中判断是否为低流速异常
 */
static bool is_low_speed_outlier_in_buffer(ADCP_DATA_DETAIL* buffer, uint32_t count, 
                                          uint32_t index, double avg_speed) {
    // 如果流速低于平均流速的一半,并且显著低于邻近点
    if (buffer[index].u16Speed < avg_speed * 0.5) {
        // 检查邻近点
        uint16_t nearby_avg = find_nearby_speed_in_buffer(buffer, count, index, 2);
        if (nearby_avg > 0 && buffer[index].u16Speed < nearby_avg * 0.3) {
            return true; // 显著低于邻近点
        }
    }
    return false;
}



/**
 * 读取下一包ADCP数据并进行数据校验
 */
int ReadNextADCPDataPacketWithValidation(ADCPFileReadContext* context, ADCP_DATA_DETAIL* buffer, uint32_t max_count, uint32_t* corrected_depth_count,uint32_t* corrected_velocity_count) 
{
    if (!context || !context->file || !buffer || max_count == 0) 
    {
        LOG(LOG_ERROR, "Invalid parameters for reading ADCP data packet");
        return 0;
    }

    pthread_mutex_lock(&g_adcp_file_mutex);

    // 检查是否还有数据
    if (context->current_line >= context->total_lines) 
    {
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return 0;
    }

    uint32_t count = 0;
    char line[MAX_CSV_LINE_SIZE];
    ADCP_DATA_DETAIL temp_buffer[10];
    memset(temp_buffer, 0, sizeof(temp_buffer));

    // 读取最多max_count条原始数据
    while (count < max_count && fgets(line, sizeof(line), context->file)) 
    {
        // 去除换行符
        line[strcspn(line, "\n")] = 0;

        // 解析CSV行：起点距,深度,流速
        uint32_t start_distance;
        uint16_t depth, speed;

        if (sscanf(line, "%u,%hu,%hu", &start_distance, &depth, &speed) == 3) 
        {
            temp_buffer[count].u32StartDistance = start_distance;
            temp_buffer[count].u16Deepth = depth;
            temp_buffer[count].u16Speed = speed;
            count++;
        } 
        else 
        {
            LOG(LOG_WARNING, "Failed to parse CSV line: %s", line);
        }
    }

    // 对整包数据进行流速统计和校验
    if (count > 0) 
    {
        // 1. 流速统计和校验
        uint16_t* velocities = (uint16_t*)malloc(count * sizeof(uint16_t));
        if (velocities) 
        {
            // 提取流速数据
            for (uint32_t i = 0; i < count; i++) 
            {
                velocities[i] = temp_buffer[i].u16Speed;
            }

            // 排序并计算四分位数
            qsort(velocities, count, sizeof(uint16_t), 
            (int(*)(const void*, const void*))compare_uint16);

            uint16_t q1 = velocities[count / 4];
            uint16_t q3 = velocities[count * 3 / 4];
            uint16_t iqr = q3 - q1;

            // 计算阈值
            double high_threshold = q3 + 1.5 * iqr;
            double low_threshold = 5.0; // 5cm/s

            // 计算平均流速
            double sum_velocity = 0.0;
            for (uint32_t i = 0; i < count; i++) 
            {
                sum_velocity += temp_buffer[i].u16Speed;
            }
            double avg_velocity = sum_velocity / count;

            // 对流速进行校正
            for (uint32_t i = 0; i < count; i++) 
            {
                uint16_t original_speed = temp_buffer[i].u16Speed;

                // 情况1：流速为0或极低
                if (temp_buffer[i].u16Speed < low_threshold && temp_buffer[i].u16Speed > 0) 
                {
                    // 使用邻近点的平均流速补偿
                    uint16_t nearby_avg = find_nearby_speed_in_buffer(temp_buffer, count, i, 3);
                    if (nearby_avg > 0) 
                    {
                        temp_buffer[i].u16Speed = nearby_avg;
                        (*corrected_velocity_count)++;
                    }
                }
                // 情况2：流速为0
                else if (temp_buffer[i].u16Speed == 0) 
                {
                    uint16_t nearby_avg = find_nearby_speed_in_buffer(temp_buffer, count, i, 5);
                    if (nearby_avg > 0) 
                    {
                        temp_buffer[i].u16Speed = nearby_avg;
                        (*corrected_velocity_count)++;
                    }
                }
                // 情况3：高流速异常
                else if (temp_buffer[i].u16Speed > high_threshold) 
                {
                    uint16_t weighted_avg = calculate_weighted_speed_in_buffer(temp_buffer, count, i);
                    temp_buffer[i].u16Speed = weighted_avg;
                    (*corrected_velocity_count)++;
                }
                // 情况4：流速显著低于附近点
                else if (is_low_speed_outlier_in_buffer(temp_buffer, count, i, avg_velocity)) 
                {
                    uint16_t nearby_avg = find_nearby_speed_in_buffer(temp_buffer, count, i, 3);
                    temp_buffer[i].u16Speed = (temp_buffer[i].u16Speed + nearby_avg) / 2;
                    (*corrected_velocity_count)++;
                }

                if (original_speed != temp_buffer[i].u16Speed) 
                {
                    LOG(LOG_DEBUG, "Corrected velocity: start_distance=%u, original=%u, corrected=%u", 
                    temp_buffer[i].u32StartDistance, original_speed, temp_buffer[i].u16Speed);
                }
            }

            free(velocities);
        }

        // 2. 水深校正
        for (uint32_t i = 0; i < count; i++) 
        {
            uint16_t original_depth = temp_buffer[i].u16Deepth;
            uint16_t corrected_depth = correct_depth_by_section(temp_buffer[i].u32StartDistance, 
                                    temp_buffer[i].u16Deepth);

            if (corrected_depth != original_depth) 
            {
                temp_buffer[i].u16Deepth = corrected_depth;
                (*corrected_depth_count)++;

                LOG(LOG_DEBUG, "Corrected depth: start_distance=%u, original=%u, corrected=%u", 
                temp_buffer[i].u32StartDistance, original_depth, corrected_depth);
            }
        }

        // 将校验后的数据复制到输出缓冲区
        for (uint32_t i = 0; i < count; i++) 
        {
        buffer[i] = temp_buffer[i];
        }
    }

    context->current_line += count;
    context->current_packet++;

    pthread_mutex_unlock(&g_adcp_file_mutex);

    LOG(LOG_DEBUG, "Read packet %u/%u: %u data lines (total read: %u/%u)", 
    context->current_packet, context->total_packets, count, 
    context->current_line, context->total_lines);

    return count;
}



// /**
//  * 从文件发送ADCP数据（包含数据校验）
//  */
// int SendADCPDataFromFileWithValidation(bool is_go_measurement) {
//     LOG(LOG_DEBUG, "Sending ADCP data from file with validation (is_go=%u)", is_go_measurement);
    
//     const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;
    
//     // 打开文件并获取上下文
//     ADCPFileReadContext* context = OpenADCPFileForSending(is_go_measurement);
//     if (!context) {
//         LOG(LOG_ERROR, "Failed to open ADCP file for sending with validation");
//         return 0;
//     }
    
//     // 如果没有数据,直接返回
//     if (context->total_lines == 0) {
//         LOG(LOG_WARNING, "No ADCP data to send");
//         CloseADCPFile(context);
//         return 0;
//     }
    
//     LOG(LOG_INFO, "Sending %u ADCP data records in %u packets", 
//         context->total_lines, context->total_packets);
    
//     uint32_t total_sent = 0;
//     uint32_t corrected_depth_count = 0;
//     uint32_t corrected_velocity_count = 0;
    
//     // 循环发送所有数据包
//     while (context->current_packet < context->total_packets) {
//         // 准备数据缓冲区
//         ADCP_DATA_DETAIL data_buffer[10];
        
//         // 读取下一包数据
//         int read_count = ReadNextADCPDataPacketWithValidation(context, data_buffer, 10, 
//                                                               &corrected_depth_count, &corrected_velocity_count);
//         if (read_count <= 0) {
//             LOG(LOG_WARNING, "No more data to read");
//             break;
//         }
        
//         // 获取正确的头标志
//         uint8_t head_flag = GetHeadFlagForPacket(context->current_packet, context->total_packets);
        
//         // 构建上报数据包
//         uint32_t packet_size = sizeof(Report_ADCP_DATA) + 
//                               read_count * sizeof(ADCP_DATA_DETAIL) + 
//                               sizeof(SeriverCommandTail);
//         Report_ADCP_DATA* packet = (Report_ADCP_DATA*)malloc(packet_size);
//         if (!packet) {
//             LOG(LOG_ERROR, "Failed to allocate memory for ADCP packet");
//             break;
//         }
        
//         // 填充命令头
//         packet->stCommandHead.u32Command = REPORT_ADCP_DATA;
//         packet->stCommandHead.u32CommandLen = packet_size;
//         packet->stCommandHead.u32CommandSeri = g_u32CommansSeri++;
//         memcpy(packet->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
//         // 设置头标志
//         packet->u8HeadFLag = head_flag;
//         packet->u16DataNum = read_count;
        
//         // 复制数据
//         for (uint32_t i = 0; i < read_count; i++) {
//             packet->stADCPData[i].u32StartDistance = data_buffer[i].u32StartDistance;
//             packet->stADCPData[i].u16Deepth = data_buffer[i].u16Deepth;
//             packet->stADCPData[i].u16Speed = data_buffer[i].u16Speed;
            
//             LOG(LOG_DEBUG, "Packet %u/%u, data %u: start_distance=%u, depth=%u, speed=%u", 
//                 context->current_packet, context->total_packets, i,
//                 data_buffer[i].u32StartDistance, data_buffer[i].u16Deepth, data_buffer[i].u16Speed);
//         }
        
//         // 发送数据包
//         SendDataToDes((uint8_t*)packet, packet_size - 4, SD_CAR_ID, SD_DRIVE_ID);
        
//         free(packet);
//         total_sent += read_count;
        
//         LOG(LOG_DEBUG, "Sent packet %u/%u with head_flag=%u: %u data points", 
//             context->current_packet, context->total_packets, head_flag, read_count);
        
//         // 添加小延迟避免发送过快
//         if (context->current_packet < context->total_packets) {
//             usleep(500000); // 500ms延迟
//         }
//     }
    
//     // 关闭文件
//     CloseADCPFile(context);
    
//     LOG(LOG_INFO, "Sent %u ADCP data records in %u packets, corrected depth: %u, corrected velocity: %u", 
//         total_sent, context->total_packets, corrected_depth_count, corrected_velocity_count);
    
//     return total_sent;
// }






/**
 * 发送所有ADCP数据（正确的头尾标志）- 线程安全版本
 */
int SendAllADCPDataFromFiles(void) {
    LOG(LOG_INFO, "Sending all ADCP data from files with thread-safe validation");
    
    int total_sent = 0;
    
    // 1. 首先从文件中读取所有数据到内存
    ADCPDataCollection go_data = {0};
    ADCPDataCollection back_data = {0};
    
    // 读取往测量数据
    if(g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO) 
    {
        if(ReadADCPDataFromFileToMemory(true, &go_data) <= 0) 
        {
            LOG(LOG_WARNING, "No GO measurement data to send");
        } 
        else 
        {
            // 对内存中的数据进行校验
            ValidateADCPDataInMemory(&go_data);
        }
    }
    
    // 读取返测量数据
    if(g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK) 
    {
        if(ReadADCPDataFromFileToMemory(false, &back_data) <= 0) 
        {
            LOG(LOG_WARNING, "No BACK measurement data to send");
        } 
        else 
        {
            // 对内存中的数据进行校验
            ValidateADCPDataInMemory(&back_data);
        }
    }
    
    // 2. 释放文件锁,允许其他线程访问文件
    // （此时数据已经加载到内存,不再需要文件访问）
    
    // 3. 发送内存中的数据
    if(go_data.count > 0) 
    {
        LOG(LOG_DEBUG, "Sending GO measurement data from memory: %u points", go_data.count);
        int go_sent = SendADCPDataFromMemory(&go_data, true);
        total_sent += go_sent;
    }
    
    if(back_data.count > 0) 
    {
        LOG(LOG_DEBUG, "Sending BACK measurement data from memory: %u points", back_data.count);
        int back_sent = SendADCPDataFromMemory(&back_data, false);
        total_sent += back_sent;
    }
    
    // 4. 清理内存数据
    FreeADCPDataFromMemory(&go_data);
    FreeADCPDataFromMemory(&back_data);
    g_measurementRecordManager.btime_out_flag = false;
    LOG(LOG_INFO, "Total sent %u ADCP data records from memory", total_sent);
    return total_sent;
}



/**
 * 从文件读取ADCP数据到内存
 */
int ReadADCPDataFromFileToMemory(bool is_go_measurement, ADCPDataCollection* collection) {
    if (!collection) {
        return -1;
    }
    
    const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;
    
    LOG(LOG_DEBUG, "Reading ADCP data from file to memory: %s", filename);
    
    // 初始化集合
    memset(collection, 0, sizeof(ADCPDataCollection));
    collection->capacity = 1000; // 初始容量
    collection->data = (ADCP_DATA_DETAIL*)malloc(collection->capacity * sizeof(ADCP_DATA_DETAIL));
    if (!collection->data) {
        LOG(LOG_ERROR, "Failed to allocate memory for ADCP data collection");
        return -1;
    }
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(filename, "r");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open ADCP data file for reading: %s", filename);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        free(collection->data);
        return -1;
    }
    
    char line[MAX_CSV_LINE_SIZE];
    
    while (fgets(line, sizeof(line), file)) {
        // 去除换行符
        line[strcspn(line, "\n")] = 0;
        
        // 解析CSV行：起点距,深度,流速
        uint32_t start_distance;
        uint16_t depth, speed;
        
        if (sscanf(line, "%u,%hu,%hu", &start_distance, &depth, &speed) == 3) {
            // 检查是否需要扩容
            if (collection->count >= collection->capacity) {
                collection->capacity *= 2;
                ADCP_DATA_DETAIL* new_data = (ADCP_DATA_DETAIL*)realloc(
                    collection->data, collection->capacity * sizeof(ADCP_DATA_DETAIL));
                if (!new_data) {
                    LOG(LOG_ERROR, "Failed to reallocate memory for ADCP data");
                    break;
                }
                collection->data = new_data;
            }
            
            // 存储原始数据
            collection->data[collection->count].u32StartDistance = start_distance;
            collection->data[collection->count].u16Deepth = depth;
            collection->data[collection->count].u16Speed = speed;
            collection->count++;
        } else {
            LOG(LOG_WARNING, "Failed to parse CSV line: %s", line);
        }
    }
    
    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "Read %u ADCP data records from %s to memory", 
        collection->count, filename);
    
    return collection->count;
}

/**
 * 在内存集合中查找邻近点的流速
 */
static uint16_t find_nearby_speed_in_memory(ADCPDataCollection* collection, uint32_t index,uint32_t window) 
{
    uint32_t start = (index > window) ? index - window : 0;
    uint32_t end = (index + window < collection->count) ? index + window : collection->count - 1;

    uint32_t sum = 0;
    uint32_t valid_count = 0;

    for (uint32_t i = start; i <= end; i++) 
    {
        if (i != index && collection->data[i].u16Speed > 0) 
        {
            sum += collection->data[i].u16Speed;
            valid_count++;
        }
    }

    return (valid_count > 0) ? (uint16_t)(sum / valid_count) : 0;
}

/**
* 在内存集合中计算加权平均流速
*/
static uint16_t calculate_weighted_speed_in_memory(ADCPDataCollection* collection, uint32_t index) 
{
    uint32_t total_weight = 0;
    uint32_t weighted_sum = 0;

    // 使用前后各2个点的加权平均
    for (int offset = -2; offset <= 2; offset++) 
    {
        int pos = index + offset;
        if (pos >= 0 && pos < (int)collection->count && pos != (int)index) 
        {
            int weight = 3 - abs(offset); // 距离越近,权重越高
            weighted_sum += collection->data[pos].u16Speed * weight;
            total_weight += weight;
        }
    }

    return (total_weight > 0) ? (uint16_t)(weighted_sum / total_weight) : collection->data[index].u16Speed;
}

/**
* 在内存集合中判断是否为低流速异常
*/
static bool is_low_speed_outlier_in_memory(ADCPDataCollection* collection, uint32_t index,double avg_speed) 
{
    if (collection->data[index].u16Speed < avg_speed * 0.5) 
    {
        uint16_t nearby_avg = find_nearby_speed_in_memory(collection, index, 2);
        if (nearby_avg > 0 && collection->data[index].u16Speed < nearby_avg * 0.3) 
        {
            return true;
        }
    }
    return false;
}



/**
 * 内存版本的流速校正函数
 */
static uint16_t correct_velocity_in_memory(ADCPDataCollection* collection, uint32_t index,
                                          double avg_velocity, double low_threshold, 
                                          double high_threshold) 
{
    uint16_t original_speed = collection->data[index].u16Speed;
    
    // 情况1：流速为0或极低
    if (original_speed < low_threshold && original_speed > 0) 
    {
        uint16_t nearby_avg = find_nearby_speed_in_memory(collection, index, 3);
        if (nearby_avg > 0) 
        {
            return nearby_avg;
        }
    }
    // 情况2：流速为0
    else if (original_speed == 0) 
    {
        uint16_t nearby_avg = find_nearby_speed_in_memory(collection, index, 5);
        if (nearby_avg > 0) 
        {
            return nearby_avg;
        }
    }
    // 情况3：高流速异常
    else if (original_speed > high_threshold) 
    {
        return calculate_weighted_speed_in_memory(collection, index);
    }
    // 情况4：流速显著低于附近点
    else if (is_low_speed_outlier_in_memory(collection, index, avg_velocity)) 
    {
        uint16_t nearby_avg = find_nearby_speed_in_memory(collection, index, 3);
        return (original_speed + nearby_avg) / 2;
    }
    
    return original_speed;
}

/**
 * 对内存中的ADCP数据进行校验
 */
void ValidateADCPDataInMemory(ADCPDataCollection* collection) {
    if (!collection || collection->count == 0) {
        return;
    }
    
    LOG(LOG_DEBUG, "Validating %u ADCP data points in memory", collection->count);
    
    // 1. 首先进行水深校正（使用前3后2平均,相差超过50%则替换）
    if (collection->count > 0) {
        // 分配临时数组保存原始水深,避免相互影响
        uint16_t* original_depths = (uint16_t*)malloc(collection->count * sizeof(uint16_t));
        if (original_depths) {
            // 复制原始水深
            for (uint32_t i = 0; i < collection->count; i++) {
                original_depths[i] = collection->data[i].u16Deepth;
            }
            
            for (uint32_t i = 0; i < collection->count; i++) {
                uint16_t current_depth = original_depths[i];
                
                // 计算前3后2的平均值
                uint32_t sum = 0;
                uint32_t neighbor_count = 0;
                
                // 前面3个（i-1, i-2, i-3）
                for (int j = (int)i - 3; j <= (int)i - 1; j++) {
                    if (j >= 0) {
                        sum += original_depths[j];
                        neighbor_count++;
                    }
                }
                // 后面2个（i+1, i+2）
                for (int j = i + 1; j <= i + 2; j++) {
                    if (j < collection->count) {
                        sum += original_depths[j];
                        neighbor_count++;
                    }
                }
                
                // 有邻居时才进行校正
                if (neighbor_count > 0) {
                    double avg = (double)sum / neighbor_count;
                    
                    // 处理平均值为0的特殊情况
                    if (avg == 0.0) {
                        if (current_depth != 0) {
                            collection->data[i].u16Deepth = 0;
                            collection->corrected_depth_count++;
                        }
                    } else {
                        // 计算绝对差值
                        double diff = (current_depth > avg) ? (current_depth - avg) : (avg - current_depth);
                        if (diff > 0.5 * avg) {
                            // 四舍五入取整
                            uint16_t corrected = (uint16_t)(avg + 0.5);
                            if (corrected != current_depth) {
                                collection->data[i].u16Deepth = corrected;
                                collection->corrected_depth_count++;
                            }
                        }
                    }
                }
                // 无邻居（如count=1）则不校正
            }
            free(original_depths);
        } else {
            LOG(LOG_WARNING, "Failed to allocate memory for depth correction, skipping depth validation");
        }
    }
    
    // 2. 进行流速统计和校正（原有代码保持不变）
    if (collection->count > 0) {
        // 提取流速数据
        uint16_t* velocities = (uint16_t*)malloc(collection->count * sizeof(uint16_t));
        if (velocities) {
            for (uint32_t i = 0; i < collection->count; i++) {
                velocities[i] = collection->data[i].u16Speed;
            }
            
            // 排序并计算四分位数
            qsort(velocities, collection->count, sizeof(uint16_t), 
                  (int(*)(const void*, const void*))compare_uint16);
            
            uint16_t median_velocity = velocities[collection->count / 2];
            uint16_t q1 = velocities[collection->count / 4];
            uint16_t q3 = velocities[collection->count * 3 / 4];
            uint16_t iqr = q3 - q1;
            
            // 计算阈值
            double high_threshold = q3 + 1.5 * iqr;
            double low_threshold = 5.0; // 5cm/s
            
            // 计算平均流速
            double sum_velocity = 0.0;
            for (uint32_t i = 0; i < collection->count; i++) {
                sum_velocity += collection->data[i].u16Speed;
            }
            double avg_velocity = sum_velocity / collection->count;
            
            LOG(LOG_DEBUG, "Velocity statistics: median=%u, Q1=%u, Q3=%u, IQR=%u, high_threshold=%.1f, avg=%.1f",
                median_velocity, q1, q3, iqr, high_threshold, avg_velocity);
            
            // 对流速进行校正
            for (uint32_t i = 0; i < collection->count; i++) 
            {
                uint16_t original_speed = collection->data[i].u16Speed;
                uint16_t corrected_speed = correct_velocity_in_memory(collection, i, avg_velocity, low_threshold, high_threshold);
                
                if (corrected_speed != original_speed) {
                    collection->data[i].u16Speed = corrected_speed;
                    collection->corrected_velocity_count++;
                    
                    LOG(LOG_DEBUG, "Corrected velocity: idx=%u, original=%u, corrected=%u", 
                        i, original_speed, corrected_speed);
                }
            }
            
            free(velocities);
        }
    }
    
    LOG(LOG_DEBUG, "Validation completed: corrected depth=%u, corrected velocity=%u",
        collection->corrected_depth_count, collection->corrected_velocity_count);
}




/**
 * 比较函数：按起点距升序排列
 */
int compare_adcp_data_by_distance_asc(const void* a, const void* b) {
    const ADCP_DATA_DETAIL* da = (const ADCP_DATA_DETAIL*)a;
    const ADCP_DATA_DETAIL* db = (const ADCP_DATA_DETAIL*)b;
    
    if (da->u32StartDistance < db->u32StartDistance) return -1;
    if (da->u32StartDistance > db->u32StartDistance) return 1;
    return 0;
}

/**
 * 比较函数：按起点距降序排列
 */
int compare_adcp_data_by_distance_desc(const void* a, const void* b) {
    const ADCP_DATA_DETAIL* da = (const ADCP_DATA_DETAIL*)a;
    const ADCP_DATA_DETAIL* db = (const ADCP_DATA_DETAIL*)b;
    
    if (da->u32StartDistance > db->u32StartDistance) return -1;
    if (da->u32StartDistance < db->u32StartDistance) return 1;
    return 0;
}

/**
 * 从内存发送ADCP数据
 */
int SendADCPDataFromMemory(ADCPDataCollection* collection, bool is_go_measurement) {
    if (!collection || collection->count == 0) {
        return 0;
    }
    
    LOG(LOG_DEBUG, "Sending %u ADCP data points from memory (is_go=%u)", 
        collection->count, is_go_measurement);
    
    // 对数据进行排序（如果测量方向需要）
    if (is_go_measurement) 
    {
        // 往测量：按起点距从小到大排序
        qsort(collection->data, collection->count, sizeof(ADCP_DATA_DETAIL),compare_adcp_data_by_distance_asc);
    } 
    else 
    {
        // 返测量：按起点距从大到小排序
        qsort(collection->data, collection->count, sizeof(ADCP_DATA_DETAIL),compare_adcp_data_by_distance_desc);
    }
    
    // 计算总包数（每包最多10个数据）
    uint32_t total_packets = (collection->count + 9) / 10;
    uint32_t total_sent = 0;
    
    LOG(LOG_INFO, "Sending %u ADCP data records in %u packets from memory", collection->count, total_packets);
    
    // 分批发送数据
    for (uint32_t packet_index = 0; packet_index < total_packets; packet_index++) 
    {
        // 计算当前包的数据起始位置和数量
        uint32_t start_index = packet_index * 10;
        uint32_t current_packet_count = collection->count - start_index;
        if (current_packet_count > 10) 
        {
            current_packet_count = 10;
        }
        
        // 获取正确的头标志
        uint8_t head_flag = GetHeadFlagForPacket(packet_index + 1, total_packets);
        
        // 构建上报数据包
        uint32_t packet_size = sizeof(Report_ADCP_DATA) + current_packet_count * sizeof(ADCP_DATA_DETAIL) + sizeof(SeriverCommandTail);
        Report_ADCP_DATA* packet = (Report_ADCP_DATA*)malloc(packet_size);
        if (!packet) 
        {
            LOG(LOG_ERROR, "Failed to allocate memory for ADCP packet");
            break;
        }
        
        // 填充命令头
        packet->stCommandHead.u32Command = REPORT_ADCP_DATA;
        packet->stCommandHead.u32CommandLen = packet_size;
        packet->stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        memcpy(packet->stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
        // 设置头标志
        packet->u8HeadFLag = head_flag;
        packet->u16DataNum = current_packet_count;
        
        // 复制数据
        for (uint32_t i = 0; i < current_packet_count; i++) 
        {
            uint32_t data_index = start_index + i;
            packet->stADCPData[i] = collection->data[data_index];
            
            LOG(LOG_DEBUG, "Packet %u/%u, data %u: start_distance=%u, depth=%u, speed=%u", 
                packet_index + 1, total_packets, i,
                collection->data[data_index].u32StartDistance,
                collection->data[data_index].u16Deepth,
                collection->data[data_index].u16Speed);
        }
        
        // 发送数据包
        SendDataToDes((uint8_t*)packet, packet_size - 4, SD_DRIVE_ID, SD_RTU_ID);
        if(head_flag == 3)
        {
            usleep(100000); // 100ms延迟
            SendDataToDes((uint8_t*)packet, packet_size - 4, SD_DRIVE_ID, SD_RTU_ID);
        }
        
        free(packet);
        total_sent += current_packet_count;
        
        LOG(LOG_DEBUG, "Sent packet %u/%u with head_flag=%u: %u data points", 
            packet_index + 1, total_packets, head_flag, current_packet_count);
        
        // 添加小延迟避免发送过快
        if (packet_index < total_packets - 1) 
        {
            usleep(200000); // 200ms延迟
        }
    }
    
    LOG(LOG_INFO, "Sent %u ADCP data records in %u packets from memory", 
        total_sent, total_packets);
    
    return total_sent;
}

/**
 * 释放内存中的ADCP数据
 */
void FreeADCPDataFromMemory(ADCPDataCollection* collection) 
{
    if (!collection) 
    {
        return;
    }
    
    if (collection->data) 
    {
        free(collection->data);
        collection->data = NULL;
    }
    
    collection->count = 0;
    collection->capacity = 0;
    collection->corrected_depth_count = 0;
    collection->corrected_velocity_count = 0;
    
    LOG(LOG_DEBUG, "Freed ADCP data from memory");
}



void CleanupAllRequestedRecordsAfterCompletion(void) {
    LOG(LOG_DEBUG, "=== CLEANUP START ===");
    
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    
    // 特殊情况处理：空链表
    if (g_measurementRecordManager.head == NULL) {
        LOG(LOG_DEBUG, "Record list is empty, nothing to clean");
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
        return;
    }
    
    // 打印清理前状态
    LOG(LOG_DEBUG, "Before cleanup - Head: %p, Tail: %p, Count: %u", 
        (void*)g_measurementRecordManager.head, 
        (void*)g_measurementRecordManager.tail,
        g_measurementRecordManager.record_count);
    
    // 遍历并打印所有记录状态（用于调试）
    MeasurementRecord* debug_current = g_measurementRecordManager.head;
    uint32_t debug_index = 0;
    while (debug_current) {
        LOG(LOG_DEBUG, "Record[%u]: ID=%u, type=%s, data_requested=%d, next=%p", 
            debug_index++, debug_current->record_id, 
            pDataTypeName[debug_current->measurement_type],
            debug_current->data_requested,
            (void*)debug_current->next);
        
        if (debug_index > 100) {  // 防止无限循环
            LOG(LOG_ERROR, "Possible infinite loop detected during debug");
            break;
        }
        debug_current = debug_current->next;
    }
    
    // 安全遍历和删除
    MeasurementRecord* current = g_measurementRecordManager.head;
    MeasurementRecord* prev = NULL;
    MeasurementRecord* next = NULL;
    uint32_t cleaned_count = 0;
    uint32_t total_before = g_measurementRecordManager.record_count;
    
    while (current != NULL) {
        next = current->next;  // 保存下一个节点,因为current可能被释放
        
        LOG(LOG_DEBUG, "Inspecting record: ID=%u, type=%s, data_requested=%d", 
            current->record_id, pDataTypeName[current->measurement_type],
            current->data_requested);
        
        if (current->data_requested) {
            LOG(LOG_DEBUG, "Deleting record ID: %u, type: %s, start_distance: %u", 
                current->record_id, pDataTypeName[current->measurement_type], 
                current->start_distance);
            
            // 从链表中移除节点
            if (prev == NULL) {
                // 删除的是头节点
                g_measurementRecordManager.head = next;
                LOG(LOG_DEBUG, "Removed head node, new head: %p", (void*)next);
            } else {
                prev->next = next;
                LOG(LOG_DEBUG, "Removed middle node");
            }
            
            // 如果删除的是尾节点,更新尾指针
            if (current == g_measurementRecordManager.tail) {
                g_measurementRecordManager.tail = prev;
                LOG(LOG_DEBUG, "Updated tail to: %p", (void*)prev);
            }
            
            // 释放当前节点
            MeasurementRecord* to_delete = current;
            to_delete->next = NULL;  // 清空指针,防止误用
            
            free(to_delete);
            cleaned_count++;
            g_measurementRecordManager.record_count--;
            
            LOG(LOG_DEBUG, "Deleted record ID: %u, remaining count: %u", 
                to_delete->record_id, g_measurementRecordManager.record_count);
        } else {
            // 保留节点,更新prev指针
            prev = current;
            LOG(LOG_DEBUG, "Keeping record ID: %u", current->record_id);
        }
        
        // 移动到下一个节点
        current = next;
    }
    
    // 如果没有节点了,确保头尾指针为NULL
    if (g_measurementRecordManager.record_count == 0) {
        g_measurementRecordManager.head = NULL;
        g_measurementRecordManager.tail = NULL;
        LOG(LOG_DEBUG, "List is now empty, head and tail set to NULL");
    }
    
    // 打印清理后状态
    LOG(LOG_DEBUG, "After cleanup - Head: %p, Tail: %p, Count: %u", 
        (void*)g_measurementRecordManager.head, 
        (void*)g_measurementRecordManager.tail,
        g_measurementRecordManager.record_count);
    
    // 验证链表状态
    if (g_measurementRecordManager.head == NULL && g_measurementRecordManager.record_count > 0) {
        LOG(LOG_ERROR, "Inconsistency detected: head is NULL but count=%u, resetting count",
            g_measurementRecordManager.record_count);
        g_measurementRecordManager.record_count = 0;
        g_measurementRecordManager.tail = NULL;
    }
    
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    LOG(LOG_INFO, "Cleanup completed: removed %u requested records, %u records remain in queue", 
        cleaned_count, total_before - cleaned_count);
    LOG(LOG_DEBUG, "=== CLEANUP END ===");
}


/**
 * 打开ADCP文件用于发送
 */
ADCPFileReadContext* OpenADCPFileForSending(bool is_go_measurement) {
    const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    ADCPFileReadContext* context = (ADCPFileReadContext*)malloc(sizeof(ADCPFileReadContext));
    if (!context) {
        pthread_mutex_unlock(&g_adcp_file_mutex);
        LOG(LOG_ERROR, "Failed to allocate memory for ADCP file context");
        return NULL;
    }
    
    memset(context, 0, sizeof(ADCPFileReadContext));
    context->is_go_measurement = is_go_measurement;
    
    // 打开文件
    context->file = fopen(filename, "r");
    if (!context->file) {
        LOG(LOG_ERROR, "Failed to open ADCP data file: %s", filename);
        free(context);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return NULL;
    }
    
    // 统计总行数
    char line[MAX_CSV_LINE_SIZE];
    context->total_lines = 0;
    while (fgets(line, sizeof(line), context->file)) {
        context->total_lines++;
    }
    
    // 重置文件指针到开头
    rewind(context->file);
    
    // 计算总包数（每包最多10个数据）
    context->total_packets = (context->total_lines + 9) / 10;
    context->current_line = 0;
    context->current_packet = 0;
    
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "Opened ADCP file %s: total_lines=%u, total_packets=%u", 
        filename, context->total_lines, context->total_packets);
    
    return context;
}


/**
 * 关闭ADCP文件
 */
void CloseADCPFile(ADCPFileReadContext* context) {
    if (!context) return;
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    if (context->file) {
        fclose(context->file);
        context->file = NULL;
    }
    
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    free(context);
    
    LOG(LOG_DEBUG, "Closed ADCP file context");
}

/**
 * 根据包序号获取头标志
 */
uint8_t GetHeadFlagForPacket(uint32_t current_packet, uint32_t total_packets) {
    if (total_packets == 0) {
        return 2; // 默认中间包
    }
    
    if (total_packets == 1) {
        return 1; // 只有一个包,既是开始也是结束
    }
    
    if (current_packet == 1) {
        return 1; // 第一包
    } else if (current_packet == total_packets) {
        return 3; // 最后一包
    } else {
        return 2; // 中间包
    }
}




/**
 * 计算断面部分流量（部分平均法）
 * 计算公式：Q = (V1+V2)/2 * (B2-B1) * (D1+D2)/2
 * 其中：V1,V2为相邻两测点流速,B1,B2为起点距,D1,D2为水深
 */
double CalculateSectionalFlow(uint32_t start_distance1, uint32_t start_distance2,uint32_t depth1, uint32_t depth2,uint32_t velocity1, uint32_t velocity2) 
{
    // 检查参数有效性
    if (start_distance2 <= start_distance1) 
    {
        LOG(LOG_WARNING, "Invalid start distances: %u <= %u", start_distance2, start_distance1);
        return 0.0;
    }

    // 转换为米和米/秒
    double b1 = start_distance1 / 100.0;  // cm -> m
    double b2 = start_distance2 / 100.0;  // cm -> m
    double d1 = depth1 / 100.0;           // cm -> m
    double d2 = depth2 / 100.0;           // cm -> m
    double v1 = velocity1 / 100.0;        // cm/s -> m/s
    double v2 = velocity2 / 100.0;        // cm/s -> m/s

    // 计算部分宽度
    double section_width = b2 - b1;  // 单位：m

    // 计算平均水深
    double average_depth = (d1 + d2) / 2.0;  // 单位：m

    // 计算平均流速
    double average_velocity = (v1 + v2) / 2.0;  // 单位：m/s

    // 计算部分流量
    double sectional_flow = average_velocity * section_width * average_depth;  // 单位：m³/s

    LOG(LOG_DEBUG, "Sectional flow: width=%.2fm, depth=%.2fm, velocity=%.3fm/s, flow=%.3fm³/s",section_width, average_depth, average_velocity, sectional_flow);

    return sectional_flow;
}



/**
 * 计算断面盲区流量
 * 计算方法：找到刚好有水的位置（河底高程=水位）的起点距,计算盲区面积和流量
 */
static double CalculateBlindZoneDischarge(bool is_start_blind_zone, double water_level_cm,double average_velocity_m_per_s,uint32_t measured_min_distance_cm,
                                                uint32_t measured_max_distance_cm,SetSection_new * section_data,uint32_t water_level) 
{
    if (!section_data || section_data->u16SectionNum < 2) 
    {
        LOG(LOG_WARNING, "Invalid section data for blind zone calculation");
        return 0.0;
    }

    LOG(LOG_DEBUG, "Calculating %s blind zone discharge: water_level_cm=%.2f, avg_vel=%.3fm/s, measured_range=[%u,%u]cm",
    is_start_blind_zone ? "start" : "end", 
    water_level_cm, average_velocity_m_per_s,
    measured_min_distance_cm, measured_max_distance_cm);

    // 查找河底高程刚好等于水位的位置（水边点）
    uint32_t water_edge_distance_cm = 0;
    bool found_water_edge = false;

    if (is_start_blind_zone) 
    {
    // 起点盲区：从最小起点距向岸边查找
        for (int i = 0; i < section_data->u16SectionNum - 1; i++) 
        {
            uint32_t start1 = section_data->stSection[i].u32StartDestence;
            uint32_t start2 = section_data->stSection[i + 1].u32StartDestence;
            double elev1 = section_data->stSection[i].u32RiverBedElevation;
            double elev2 = section_data->stSection[i + 1].u32RiverBedElevation;

            // 检查这个区间是否包含水边点（河底高程=水位）
            if ((elev1 >= water_level && elev2 <= water_level) ||(elev1 <= water_level && elev2 >= water_level)) 
            {

                // 线性插值找到水边点
                double ratio = (water_level - elev1) / (elev2 - elev1);
                water_edge_distance_cm = start1 + (uint32_t)((start2 - start1) * ratio);

                // 确保水边点在测量起点距范围内
                if (water_edge_distance_cm < measured_min_distance_cm) 
                {
                    found_water_edge = true;
                    LOG(LOG_DEBUG, "Found start water edge at %ucm (interpolated between %ucm and %ucm)",
                    water_edge_distance_cm, start1, start2);
                }
                break;
            }
        }
    } 
    else 
    {
        // 终点盲区：从最大起点距向岸边查找
        for (int i = section_data->u16SectionNum - 2; i >= 0; i--) 
        {
            uint32_t start1 = section_data->stSection[i].u32StartDestence;
            uint32_t start2 = section_data->stSection[i + 1].u32StartDestence;
            double elev1 = section_data->stSection[i].u32RiverBedElevation;
            double elev2 = section_data->stSection[i + 1].u32RiverBedElevation;

            // 检查这个区间是否包含水边点（河底高程=水位）
            if ((elev1 >= water_level && elev2 <= water_level) ||(elev1 <= water_level && elev2 >= water_level)) 
            {
                // 线性插值找到水边点
                double ratio = (water_level - elev1) / (elev2 - elev1);
                water_edge_distance_cm = start1 + (uint32_t)((start2 - start1) * ratio);

                // 确保水边点在测量起点距范围内
                if (water_edge_distance_cm > measured_max_distance_cm) 
                {
                    found_water_edge = true;
                    LOG(LOG_DEBUG, "Found end water edge at %ucm (interpolated between %ucm and %ucm)",
                    water_edge_distance_cm, start1, start2);
                }
                break;
            }
        }
    }

    if (!found_water_edge) 
    {
        LOG(LOG_DEBUG, "No water edge found in section data, using nearest section point");

        // 如果没有找到确切的水边点,使用最近的断面点
        if (is_start_blind_zone) 
        {
            // 找到第一个水位高于河底高程的点
            for (int i = 0; i < section_data->u16SectionNum; i++) 
            {
                if (section_data->stSection[i].u32RiverBedElevation < water_level) 
                {
                    water_edge_distance_cm = section_data->stSection[i].u32StartDestence;
                    found_water_edge = true;
                    LOG(LOG_DEBUG, "Using nearest start section point at %ucm (elevation=%u)",
                    water_edge_distance_cm, section_data->stSection[i].u32RiverBedElevation);
                    break;
                }
            }
        } 
        else 
        {
            // 找到最后一个水位高于河底高程的点
            for (int i = section_data->u16SectionNum - 1; i >= 0; i--) 
            {
                if (section_data->stSection[i].u32RiverBedElevation < water_level) 
                {
                    water_edge_distance_cm = section_data->stSection[i].u32StartDestence;
                    found_water_edge = true;
                    LOG(LOG_DEBUG, "Using nearest end section point at %ucm (elevation=%u)",
                    water_edge_distance_cm, section_data->stSection[i].u32RiverBedElevation);
                    break;
                }
            }
        }
    }

    if (!found_water_edge) 
    {
        LOG(LOG_WARNING, "Cannot find valid water edge for %s blind zone",
        is_start_blind_zone ? "start" : "end");
        return 0.0;
    }

    // 计算盲区范围
    uint32_t blind_zone_start_cm, blind_zone_end_cm;
    if (is_start_blind_zone) 
    {
        blind_zone_start_cm = water_edge_distance_cm;
        blind_zone_end_cm = measured_min_distance_cm;
    } 
    else 
    {
        blind_zone_start_cm = measured_max_distance_cm;
        blind_zone_end_cm = water_edge_distance_cm;
    }

    // 确保盲区范围有效
    if (blind_zone_start_cm >= blind_zone_end_cm) 
    {
        LOG(LOG_DEBUG, "No blind zone: start=%ucm >= end=%ucm",
        blind_zone_start_cm, blind_zone_end_cm);
        return 0.0;
    }

    LOG(LOG_DEBUG, "%s blind zone range: %ucm to %ucm, width=%ucm",
    is_start_blind_zone ? "Start" : "End",
    blind_zone_start_cm, blind_zone_end_cm,
    blind_zone_end_cm - blind_zone_start_cm);

    // 计算盲区面积（梯形法）
    double blind_zone_area_m2 = 0.0;

    // 查找盲区范围内的断面点
    for (int i = 0; i < section_data->u16SectionNum - 1; i++) 
    {
        uint32_t start1 = section_data->stSection[i].u32StartDestence;
        uint32_t start2 = section_data->stSection[i + 1].u32StartDestence;

        // 检查这个断面区间是否在盲区内
        if (start2 < blind_zone_start_cm || start1 > blind_zone_end_cm) 
        {
        continue; // 不在盲区内
        }

        // 计算区间的实际起点和终点
        uint32_t interval_start = (start1 < blind_zone_start_cm) ? blind_zone_start_cm : start1;
        uint32_t interval_end = (start2 > blind_zone_end_cm) ? blind_zone_end_cm : start2;

        if (interval_start >= interval_end) 
        {
            continue; // 无效区间
        }

        // 线性插值计算起点和终点的河底高程
        double elev1, elev2;
        if (start1 <= interval_start && interval_start <= start2) 
        {
            double ratio = (double)(interval_start - start1) / (double)(start2 - start1);
            elev1 = section_data->stSection[i].u32RiverBedElevation + 
            (section_data->stSection[i + 1].u32RiverBedElevation - 
            section_data->stSection[i].u32RiverBedElevation) * ratio;
        } 
        else 
        {
            elev1 = section_data->stSection[i].u32RiverBedElevation;
        }

        if (start1 <= interval_end && interval_end <= start2) 
        {
            double ratio = (double)(interval_end - start1) / (double)(start2 - start1);
            elev2 = section_data->stSection[i].u32RiverBedElevation + 
            (section_data->stSection[i + 1].u32RiverBedElevation - 
            section_data->stSection[i].u32RiverBedElevation) * ratio;
        } 
        else 
        {
            elev2 = section_data->stSection[i + 1].u32RiverBedElevation;
        }

        // 计算水深：水位 - 河底高程（转换为米）
        double depth1_m = (water_level_cm - elev1) / 100.0;
        double depth2_m = (water_level_cm - elev2) / 100.0;

        // 确保水深不为负
        if (depth1_m < 0) depth1_m = 0;
        if (depth2_m < 0) depth2_m = 0;

        // 计算区间宽度（米）
        double width_m = (interval_end - interval_start) / 100.0;

        // 梯形面积 = (上底 + 下底) * 高 / 2 = (d1 + d2) * w / 2
        double interval_area_m2 = (depth1_m + depth2_m) * width_m / 2.0;
        blind_zone_area_m2 += interval_area_m2;

        LOG(LOG_DEBUG, "Blind zone interval [%u,%u]cm: depth1=%.3fm, depth2=%.3fm, width=%.3fm, area=%.6fm²",
        interval_start, interval_end, depth1_m, depth2_m, width_m, interval_area_m2);
    }

    // 计算盲区流量：面积 × 平均流速
    double blind_zone_discharge_m3_per_s = blind_zone_area_m2 * average_velocity_m_per_s;

    LOG(LOG_DEBUG, "%s blind zone: area=%.3fm², velocity=%.3fm/s, discharge=%.3fm³/s",
    is_start_blind_zone ? "Start" : "End",
    blind_zone_area_m2, average_velocity_m_per_s, blind_zone_discharge_m3_per_s);

    return blind_zone_discharge_m3_per_s;
}



/**
 * 从文件计算ADCP流量（部分平均法）,添加数据校验和盲区流量计算
 */
int CalculateDischargeFromFile(bool is_go_measurement, ADCPDischargeResult* result) 
{
    if (!result) 
    {
        LOG(LOG_ERROR, "Invalid result pointer");
        return -1;
    }

    const char* filename = is_go_measurement ? ADCP_GO_DATA_FILE : ADCP_BACK_DATA_FILE;

    LOG(LOG_DEBUG, "Calculating ADCP discharge from %s (is_go=%u)", filename, is_go_measurement);

    // 初始化结果
    memset(result, 0, sizeof(ADCPDischargeResult));
    result->is_go_measurement = is_go_measurement;
    result->calculation_time = getCurrentTimeMs();
    result->max_velocity = 0;

    // 复制断面数据和水位到局部变量（避免多线程问题）
    SetSection_new local_section;
    uint32_t local_water_level;
    
    // 需要加锁保护全局断面数据
    // pthread_mutex_lock(&g_section_data_mutex);
    memset(&local_section, 0, sizeof(local_section));
    local_section.u16SectionNum = g_stSection_new.u16SectionNum;
    local_water_level = g_u32waterLevel;
    
    // 复制断面数据（限制数量避免栈溢出）
    const int MAX_SECTION_TO_COPY = 100;
    int copy_count = (local_section.u16SectionNum < MAX_SECTION_TO_COPY) ? 
                     local_section.u16SectionNum : MAX_SECTION_TO_COPY;
    
    for (int i = 0; i < copy_count; i++) {
        local_section.stSection[i] = g_stSection_new.stSection[i];
    }
    // pthread_mutex_unlock(&g_section_data_mutex);
    
    LOG(LOG_DEBUG, "Local section data: section_num=%u, water_level=%u, copied %d sections", 
        local_section.u16SectionNum, local_water_level, copy_count);

    // 读取数据文件
    uint32_t max_points = MAX_CSV_LINE_SIZE;  // 假设最多8192个测点
    MeasurementPoint* points = (MeasurementPoint*)malloc(max_points * sizeof(MeasurementPoint));
    if (!points) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for measurement points");
        return -1;
    }

    pthread_mutex_lock(&g_adcp_file_mutex);

    FILE* file = fopen(filename, "r");
    if (!file) 
    {
        LOG(LOG_ERROR, "Failed to open ADCP data file: %s", filename);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        free(points);
        return -1;
    }

    uint32_t point_count = 0;  // 从文件读取的总行数
    char line[MAX_CSV_LINE_SIZE];
    uint32_t corrected_depth_points = 0;
    uint32_t corrected_velocity_points = 0;
    
    // 收集所有数据点
    while (point_count < max_points && fgets(line, sizeof(line), file)) 
    {
        line[strcspn(line, "\n")] = 0;

        uint32_t start_distance, depth, velocity;
        if (sscanf(line, "%u,%u,%u", &start_distance, &depth, &velocity) == 3) 
        {
            // 查找起点距对应的断面区间并计算插值水深
            double interpolated_depth_cm = 0.0;
            
            // 1. 水深校验和插值
            if (local_section.u16SectionNum > 0)
            {
                // 查找起点距对应的断面区间
                bool found_interval = false;
                for (int i = 0; i < local_section.u16SectionNum - 1; i++)
                {
                    // 断面起点距单位（厘米）
                    uint32_t section_start_cm = local_section.stSection[i].u32StartDestence;
                    uint32_t section_end_cm = local_section.stSection[i + 1].u32StartDestence;
                    
                    if (start_distance >= section_start_cm && start_distance <= section_end_cm)
                    {
                        // 线性插值计算河底高程（厘米）
                        double ratio = (double)(start_distance - section_start_cm) / 
                                      (double)(section_end_cm - section_start_cm);
                        double river_bed_elevation_cm = local_section.stSection[i].u32RiverBedElevation + 
                                                       (local_section.stSection[i + 1].u32RiverBedElevation - 
                                                        local_section.stSection[i].u32RiverBedElevation) * ratio;
                        
                        // 计算最大允许水深：水位 - 河底高程
                        double max_allowed_depth_cm = local_water_level - river_bed_elevation_cm;
                        
                        // 使用断面插值深度
                        interpolated_depth_cm = max_allowed_depth_cm;
                        
                        // 检查原始水深是否超过最大允许水深,记录修正点
                        if (depth > max_allowed_depth_cm)
                        {
                            corrected_depth_points++;
                            
                            LOG(LOG_DEBUG, "Corrected depth: start_distance=%ucm, original_depth=%ucm, corrected_depth=%ucm, river_bed=%.2fcm", 
                                start_distance, depth, (uint32_t)interpolated_depth_cm, river_bed_elevation_cm);
                        }
                        else
                        {
                            LOG(LOG_DEBUG, "Using interpolated depth: start_distance=%ucm, interpolated_depth=%ucm, river_bed=%.2fcm", 
                                start_distance, (uint32_t)interpolated_depth_cm, river_bed_elevation_cm);
                        }
                        
                        found_interval = true;
                        break;
                    }
                }
                
                // 如果起点距超出断面范围,使用最近的断面
                if (!found_interval)
                {
                    if (start_distance < local_section.stSection[0].u32StartDestence)
                    {
                        // 使用第一个断面
                        double river_bed_elevation_cm = local_section.stSection[0].u32RiverBedElevation;
                        double max_allowed_depth_cm = local_water_level - river_bed_elevation_cm;
                        interpolated_depth_cm = max_allowed_depth_cm;
                        
                        if (depth > max_allowed_depth_cm)
                        {
                            corrected_depth_points++;
                        }
                    }
                    else if (start_distance > local_section.stSection[local_section.u16SectionNum - 1].u32StartDestence)
                    {
                        // 使用最后一个断面
                        double river_bed_elevation_cm = local_section.stSection[local_section.u16SectionNum - 1].u32RiverBedElevation;
                        double max_allowed_depth_cm = local_water_level - river_bed_elevation_cm;
                        interpolated_depth_cm = max_allowed_depth_cm;
                        
                        if (depth > max_allowed_depth_cm)
                        {
                            corrected_depth_points++;
                        }
                    }
                }
            }
            else
            {
                // 没有断面数据,使用原始水深
                interpolated_depth_cm = depth;
            }
            
            // 存储数据点（使用断面的线性插值深度）
            points[point_count].start_distance = start_distance;
            points[point_count].water_depth = (uint32_t)interpolated_depth_cm;
            points[point_count].velocity = velocity;
            point_count++;
        }
    }

    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);

    result->measurement_count = point_count;

    if (point_count < 2) 
    {
        LOG(LOG_WARNING, "Insufficient data points for discharge calculation: %u points", point_count);
        free(points);
        return -1;
    }

    LOG(LOG_INFO, "File reading complete: total points=%u, corrected depth points=%u", 
        point_count, corrected_depth_points);

    // 改进的流速校验算法
    if (point_count > 0)
    {
        // 提取流速数据用于计算统计量
        uint16_t* velocities = (uint16_t*)malloc(point_count * sizeof(uint16_t));
        if (velocities)
        {
            for (uint32_t i = 0; i < point_count; i++)
            {
                velocities[i] = points[i].velocity;
            }
            
            // 计算中位数和四分位数
            qsort(velocities, point_count, sizeof(uint16_t), 
                  (int(*)(const void*, const void*))compare_uint16);
            
            uint16_t median_velocity = velocities[point_count / 2];
            uint16_t q1 = velocities[point_count / 4];     // 第一四分位数
            uint16_t q3 = velocities[point_count * 3 / 4]; // 第三四分位数
            
            // 计算四分位距（IQR）
            uint16_t iqr = q3 - q1;
            
            // 设置合理的阈值：
            // 1. 对于高流速异常：Q3 + 1.5 * IQR
            // 2. 对于低流速异常：只修正非常低的流速（小于5cm/s）,不限制在Q1 - 1.5*IQR
            //    因为低流速在河流边缘是正常的
            double high_threshold = q3 + 1.5 * iqr;
            double low_threshold = 5.0; // 5cm/s,低于这个值可能是测量误差
            
            // 计算平均流速,用于后续的流速补偿
            double sum_velocity = 0.0;
            for (uint32_t i = 0; i < point_count; i++)
            {
                sum_velocity += points[i].velocity;
            }
            double avg_velocity = sum_velocity / point_count;
            
            LOG(LOG_DEBUG, "Velocity statistics: median=%ucm/s, Q1=%ucm/s, Q3=%ucm/s, IQR=%u, high_threshold=%.2f, avg=%.2f", 
                median_velocity, q1, q3, iqr, high_threshold, avg_velocity);
            
            // 修正异常流速
            for (uint32_t i = 0; i < point_count; i++)
            {
                bool corrected = false;
                uint16_t original_velocity = points[i].velocity;
                
                // 情况1：流速为0或极低（可能是测量错误）
                if (points[i].velocity < low_threshold && points[i].velocity > 0)
                {
                    // 极低但不是0,使用邻近点的平均流速补偿
                    uint16_t nearby_avg = find_nearby_velocity(points, point_count, i, 3); // 取前后3个点
                    if (nearby_avg > 0)
                    {
                        points[i].velocity = nearby_avg;
                        corrected = true;
                    }
                }
                // 情况2：流速为0
                else if (points[i].velocity == 0)
                {
                    // 流速为0,使用邻近点的平均流速补偿
                    uint16_t nearby_avg = find_nearby_velocity(points, point_count, i, 5); // 取前后5个点
                    if (nearby_avg > 0)
                    {
                        points[i].velocity = nearby_avg;
                        corrected = true;
                    }
                }
                // 情况3：高流速异常
                else if (points[i].velocity > high_threshold)
                {
                    // 对于异常高流速,使用邻近点的加权平均
                    uint16_t weighted_avg = calculate_weighted_velocity(points, point_count, i);
                    points[i].velocity = weighted_avg;
                    corrected = true;
                }
                // 情况4：流速显著低于附近点,但不是极低
                else if (is_low_velocity_outlier(points, point_count, i, avg_velocity))
                {
                    // 使用邻近点的平均值,但保持一定的低流速特性
                    uint16_t nearby_avg = find_nearby_velocity(points, point_count, i, 3);
                    points[i].velocity = (points[i].velocity + nearby_avg) / 2; // 取原始值和邻近平均值的中间值
                    corrected = true;
                }
                
                if (corrected)
                {
                    corrected_velocity_points++;
                    LOG(LOG_DEBUG, "Corrected velocity: start_distance=%ucm, original=%ucm, corrected=%ucm", 
                        points[i].start_distance, original_velocity, points[i].velocity);
                }
                
                // 记录最大流速（修正后）
                if (points[i].velocity > result->max_velocity) 
                {
                    result->max_velocity = points[i].velocity;
                }
            }
            
            free(velocities);
            
            LOG(LOG_DEBUG, "Velocity correction: corrected %u points out of %u", 
                corrected_velocity_points, point_count);
        }
    }

    LOG(LOG_INFO, "Data validation complete: total points=%u, corrected depth=%u, corrected velocity=%u", 
        point_count, corrected_depth_points, corrected_velocity_points);

    // 按起点距排序
    for (uint32_t i = 0; i < point_count - 1; i++) 
    {
        for (uint32_t j = i + 1; j < point_count; j++) 
        {
            if (points[i].start_distance > points[j].start_distance) 
            {
                MeasurementPoint temp = points[i];
                points[i] = points[j];
                points[j] = temp;
            }
        }
    }

    // 计算最小/最大起点距和水深
    result->start_distance_min = points[0].start_distance;
    result->start_distance_max = points[point_count - 1].start_distance;
    result->water_depth_min = points[0].water_depth;
    result->water_depth_max = points[0].water_depth;

    for (uint32_t i = 0; i < point_count; i++) 
    {
        if ((float)points[i].water_depth < result->water_depth_min) 
        {
            result->water_depth_min = (float)points[i].water_depth;
        }
        if ((float)points[i].water_depth > result->water_depth_max) 
        {
            result->water_depth_max = (float)points[i].water_depth;
        }
        result->water_depth_average += (float)points[i].water_depth;
    }
    result->water_depth_average = result->water_depth_average / point_count;
    
    LOG(LOG_DEBUG, "Data loaded: %u total points, start_distance range: %u-%u cm, depth range: %u-%u cm",
        point_count, result->start_distance_min, result->start_distance_max,
        result->water_depth_min, result->water_depth_max);

    // 使用部分平均法计算总流量和断面面积
    double total_flow = 0.0;          // 总流量（m³/s）
    double total_area = 0.0;          // 过水断面总面积（m²）
    double total_velocity_sum = 0.0;  // 用于计算断面平均流速

    // 计算相邻测点之间的部分流量
    for (uint32_t i = 0; i < point_count - 1; i++) 
    {
        MeasurementPoint* p1 = &points[i];
        MeasurementPoint* p2 = &points[i + 1];

        // 计算部分流量
        double sectional_flow = CalculateSectionalFlow(p1->start_distance, p2->start_distance,
                                                      p1->water_depth, p2->water_depth,
                                                      p1->velocity, p2->velocity);

        // 计算部分面积
        double b1 = p1->start_distance / 100.0;
        double b2 = p2->start_distance / 100.0;
        double d1 = p1->water_depth / 100.0;
        double d2 = p2->water_depth / 100.0;
        double sectional_area = (b2 - b1) * (d1 + d2) / 2.0;

        // 累加
        total_flow += sectional_flow;
        total_area += sectional_area;

        // 累加流速（用于计算断面平均流速）
        total_velocity_sum += (p1->velocity + p2->velocity) / 2.0;

        if (i % 20 == 0)  // 每20个点输出一次日志
        {
            LOG(LOG_DEBUG, "Section %u-%u: flow=%.3fm³/s, area=%.2fm², d1=%.2fm, d2=%.2fm, v1=%.2fm/s, v2=%.2fm/s",
                i, i+1, sectional_flow, sectional_area, d1, d2, 
                p1->velocity/100.0, p2->velocity/100.0);
        }
    }

    // 计算断面平均流速
    double average_velocity = 0.0;
    if (point_count > 1) 
    {
        average_velocity = total_velocity_sum / (point_count - 1);  // 单位：cm/s
    }

    // 转换为整数存储（保持精度）
    result->total_discharge = total_flow;        // m³/s
    result->average_velocity = average_velocity / 1000;        // m/s
    result->cross_sectional_area = total_area * 10;   // 转换为千分之一的m²
    result->max_velocity = result->max_velocity / 1000;  // m/s
    result->water_depth_average = result->water_depth_average;  // cm

    LOG(LOG_DEBUG, "Measured discharge calculation completed: measurement_count=%u, flow=%.3fm³/s, area=%.2fm², avg_vel=%.2fcm/s, water_depth_average=%.2fcm",
        result->measurement_count, result->total_discharge, result->cross_sectional_area, result->average_velocity * 100, result->water_depth_average);

    // === 计算盲区流量 ===
    double start_blind_zone_discharge = 0.0;
    double end_blind_zone_discharge = 0.0;
    
    if (local_section.u16SectionNum > 1) 
    {
        // 计算起点盲区流量
        start_blind_zone_discharge = CalculateBlindZoneDischarge(
            true,  // is_start_blind_zone
            local_water_level ,  // water_level_cm（转换为厘米）
            result->average_velocity,   // average_velocity_m_per_s
            result->start_distance_min, // measured_min_distance_cm
            result->start_distance_max, // measured_max_distance_cm
            &local_section,             // section_data
            local_water_level           // water_level
        );
        
        // 计算终点盲区流量
        end_blind_zone_discharge = CalculateBlindZoneDischarge(
            false, // is_start_blind_zone
            local_water_level ,  // water_level_cm
            result->average_velocity,   // average_velocity_m_per_s
            result->start_distance_min, // measured_min_distance_cm
            result->start_distance_max, // measured_max_distance_cm
            &local_section,             // section_data
            local_water_level           // water_level
        );
        
        // 将盲区流量添加到总流量中
        double total_blind_zone_discharge = start_blind_zone_discharge + end_blind_zone_discharge;
        result->total_discharge += total_blind_zone_discharge;
        
        // 更新断面总面积（包括盲区）
        // 注意：盲区面积已经在CalculateBlindZoneDischarge中计算,但需要累加到总面积中
        // 为了简化,我们可以只累加流量,面积保持不变（或者可以添加一个盲区面积的字段）
        result->blind_zone_start_discharge = start_blind_zone_discharge;
        result->blind_zone_end_discharge = end_blind_zone_discharge;
        result->blind_zone_total_discharge = total_blind_zone_discharge;
        
        LOG(LOG_INFO, "Blind zone discharge: start=%.3fm³/s, end=%.3fm³/s, total=%.3fm³/s", 
            start_blind_zone_discharge, end_blind_zone_discharge, total_blind_zone_discharge);
        LOG(LOG_INFO, "Total discharge with blind zones: %.3fm³/s (measured: %.3fm³/s)", 
            result->total_discharge, result->total_discharge - total_blind_zone_discharge);
    }
    else 
    {
        LOG(LOG_WARNING, "Insufficient section data for blind zone calculation");
    }

    free(points);

    LOG(LOG_DEBUG, "Final discharge calculation completed: measurement_count=%u, total_flow=%.3fm³/s, blind_zone_flow=%.3fm³/s",
        result->measurement_count, result->total_discharge, result->blind_zone_total_discharge);

    return 0;
}

// 辅助函数：查找邻近点的平均流速
uint16_t find_nearby_velocity(MeasurementPoint* points, uint32_t count, uint32_t index, uint32_t window)
{
    uint32_t start = (index > window) ? index - window : 0;
    uint32_t end = (index + window < count) ? index + window : count - 1;
    
    uint32_t sum = 0;
    uint32_t valid_count = 0;
    
    for (uint32_t i = start; i <= end; i++)
    {
        if (i != index && points[i].velocity > 0) // 排除当前点和流速为0的点
        {
            sum += points[i].velocity;
            valid_count++;
        }
    }
    
    return (valid_count > 0) ? (uint16_t)(sum / valid_count) : 0;
}

// 辅助函数：计算加权平均流速
uint16_t calculate_weighted_velocity(MeasurementPoint* points, uint32_t count, uint32_t index)
{
    // 使用前后各2个点的加权平均
    uint32_t total_weight = 0;
    uint32_t weighted_sum = 0;
    
    // 赋予邻近点更高的权重
    for (int offset = -2; offset <= 2; offset++)
    {
        int pos = index + offset;
        if (pos >= 0 && pos < (int)count && pos != (int)index)
        {
            int weight = 3 - abs(offset); // 距离越近,权重越高
            weighted_sum += points[pos].velocity * weight;
            total_weight += weight;
        }
    }
    
    return (total_weight > 0) ? (uint16_t)(weighted_sum / total_weight) : points[index].velocity;
}

// 辅助函数：判断是否为低流速异常
bool is_low_velocity_outlier(MeasurementPoint* points, uint32_t count, uint32_t index, double avg_velocity)
{
    // 如果流速低于平均流速的一半,并且显著低于邻近点
    if (points[index].velocity < avg_velocity * 0.5)
    {
        // 检查邻近点
        uint16_t nearby_avg = find_nearby_velocity(points, count, index, 2);
        if (nearby_avg > 0 && points[index].velocity < nearby_avg * 0.3)
        {
            return true; // 显著低于邻近点
        }
    }
    return false;
}







// 比较函数用于qsort
int compare_uint16(const uint16_t* a, const uint16_t* b)
{
    return (int)(*a) - (int)(*b);
}
/**
* 计算ADCP流量并返回结果
*/
ADCPDischargeResult CalculateADCPDischarge(bool is_go_measurement) 
{
    ADCPDischargeResult result;
    memset(&result, 0, sizeof(result));

    int ret = CalculateDischargeFromFile(is_go_measurement, &result);
    if (ret != 0) 
    {
        LOG(LOG_ERROR, "Failed to calculate ADCP discharge");
        return result;
    }

    return result;
}

/**
* 打印流量计算结果
*/
void PrintDischargeResult(const ADCPDischargeResult* result) 
{
    if (!result) 
    {
        LOG(LOG_ERROR, "Invalid discharge result pointer");
    return;
    }

    char time_str[32];
    FormatTimeMsToString(result->calculation_time, time_str, sizeof(time_str));

    printf("\n=== ADCP Discharge Calculation Result ===\n");
    printf("Measurement Type: %s\n", result->is_go_measurement ? "GO (往测量)" : "BACK (返测量)");
    printf("Calculation Time: %s\n", time_str);
    printf("Measurement Points: %u\n", result->measurement_count);
    printf("Start Distance Range: %u-%u cm\n", 
    result->start_distance_min, result->start_distance_max);
    printf("Water Depth Range: %.0f-%.0f cm\n", 
    result->water_depth_min, result->water_depth_max);
    printf("Cross-sectional Area: %.3f m²\n", result->cross_sectional_area / 1000.0);
    printf("Average Velocity: %.2f cm/s\n", result->average_velocity / 1.0);
    printf("Total Discharge: %.3f m³/s\n", result->total_discharge / 1000.0);
    printf("==========================================\n");

    LOG(LOG_INFO, "ADCP Discharge Result: type=%s, points=%u, area=%.2fm², velocity=%.2fcm/s, flow=%.3fm³/s",
    result->is_go_measurement ? "GO" : "BACK",
    result->measurement_count,
    result->cross_sectional_area / 1000.0,
    result->average_velocity / 1.0,
    result->total_discharge / 1000.0);
}


void ProcessVEADCPFileDataTask(void *arg)
{
    if (arg == NULL) {
        LOG(LOG_ERROR, "ProcessVEADCPFileDataTask: NULL argument");
        return;
    }
    
 
    g_FinalDataisSending = true;
    
    // === 1. 处理往测量数据 ===
    LOG(LOG_INFO, "Starting GO measurement ADCP file data processing");
    
    // 设置往测请求标志
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    // 发送往测量文件数据
    int go_sent = SendAllADCPDataFromFiles();
    LOG(LOG_INFO, "GO measurement data sent: %u records", go_sent);
    
    
    LOG(LOG_DEBUG, "Calculating GO measurement discharge");
    g_discharge_result_GO = CalculateADCPDischarge(true);
    
    // 输出流量计算结果
    PrintDischargeResult(&g_discharge_result_GO);
    
    // 这里可以添加流量结果上报逻辑
    // 例如：ReportDischargeResult(&g_discharge_result_GO, true);
    
    
    // 重置往测标志
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_GO = false;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    // 短暂延迟,确保往测数据完全发送
    sleep(1);
    
    // === 2. 处理返测量数据 ===
    LOG(LOG_INFO, "Starting BACK measurement ADCP file data processing");
    
    // 设置返测请求标志
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = true;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
    // 发送返测量文件数据
    int back_sent = SendAllADCPDataFromFiles();
    LOG(LOG_INFO, "BACK measurement data sent: %u records", back_sent);
    
    // 如果需要计算流量
    
        LOG(LOG_DEBUG, "Calculating BACK measurement discharge");
        g_discharge_result_BACK = CalculateADCPDischarge(false);
        
        // 输出流量计算结果
        PrintDischargeResult(&g_discharge_result_BACK);
        
        // 这里可以添加流量结果上报逻辑
        // 例如：ReportDischargeResult(&g_discharge_result_BACK, false);
    
    
    // 重置返测标志
    pthread_mutex_lock(&g_measurementRecordManager.lock);
    g_measurementRecordManager.bRequestfinal_data_VE_ADCP_BACK = false;
    pthread_mutex_unlock(&g_measurementRecordManager.lock);
    
   
    g_FinalDataisSending = false;
    
    LOG(LOG_DEBUG, "ProcessVEADCPFileDataTask: completed, GO sent %u records, BACK sent %u records",
        go_sent, back_sent);
}







// 保存MUDS数据到文件
int SaveMudsDataToFile(uint32_t start_distance, uint32_t water_level, HEX_DATETIME* start_time, uint8_t depth, uint32_t value, uint64_t timestamp) 
{
    pthread_mutex_lock(&g_adcp_file_mutex);

    FILE* file = fopen(MUDS_DATA_FILE, "a");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open MUDS data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }

    // 格式：起点距,水位,年,月,日,时,分,秒,深度,含沙量,时间戳
    fprintf(file, "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%llu\n",
    start_distance, water_level,
    start_time->u8Year, start_time->u8Month, start_time->u8Day,
    start_time->u8Hour, start_time->u8Minutes, start_time->u8Second,
    depth, value, timestamp);

    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);

    LOG(LOG_DEBUG, "Saved MUDS data: start_distance=%u, depth=%u, value=%u",
    start_distance, depth, value);

    return 0;
}

// 保存DOPPLOR数据到文件
int SaveDopplorDataToFile(uint32_t start_distance, uint32_t water_level,HEX_DATETIME* start_time, uint16_t speed,uint8_t signal_intensity, uint8_t cv, uint8_t depth,uint64_t timestamp) 
{
    pthread_mutex_lock(&g_adcp_file_mutex);

    FILE* file = fopen(DOPPLOR_DATA_FILE, "a");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open DOPPLOR data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }

    // 格式：起点距,水位,年,月,日,时,分,秒,流速,信号强度,系数,深度,时间戳
    fprintf(file, "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%llu\n",
    start_distance, water_level,
    start_time->u8Year, start_time->u8Month, start_time->u8Day,
    start_time->u8Hour, start_time->u8Minutes, start_time->u8Second,
    speed, signal_intensity, cv, depth, timestamp);

    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);

    LOG(LOG_DEBUG, "Saved DOPPLOR data: start_distance=%u, speed=%u, depth=%u",
    start_distance, speed, depth);

    return 0;
}

// 保存ROTATOR数据到文件
int SaveRotatorDataToFile(uint32_t start_distance, uint32_t water_level,HEX_DATETIME* start_time, uint16_t speed,uint8_t duration, uint16_t signal_num, uint8_t depth,uint64_t timestamp) 
{
    pthread_mutex_lock(&g_adcp_file_mutex);

    FILE* file = fopen(ROTATOR_DATA_FILE, "a");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open ROTATOR data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }

    // 格式：起点距,水位,年,月,日,时,分,秒,流速,历时,信号数,深度,时间戳
    fprintf(file, "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%llu\n",
    start_distance, water_level,
    start_time->u8Year, start_time->u8Month, start_time->u8Day,
    start_time->u8Hour, start_time->u8Minutes, start_time->u8Second,
    speed, duration, signal_num, depth, timestamp);

    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);

    LOG(LOG_DEBUG, "Saved ROTATOR data: start_distance=%u, speed=%u, signal_num=%u",
    start_distance, speed, signal_num);

    return 0;
}

// 处理并保存MUDS最终数据到文件
int ProcessAndSaveMudsFinalData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) 
{
    if (!data_array || data_count == 0) 
    {
        LOG(LOG_WARNING, "No MUDS data to process and save");
        return 0;
    }

    LOG(LOG_DEBUG, "Processing and saving %u MUDS data points to file", data_count);

    pthread_mutex_lock(&g_measurementRecordManager.lock);

    int saved_count = 0;

    for (uint32_t i = 0; i < data_count; i++) 
    {
        uint8_t* single_data = data_array + (i * single_data_length);
        SedimentResult* muds_data = (SedimentResult*)single_data;

        // 查找对应的测量记录
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_MUDS, muds_data->u64GetDataTime);

        if (record) 
        {
            // 转换时间格式
            struct tm time_info = timestamp_to_tm(record->start_time);
            HEX_DATETIME hex_time;
            hex_time.u8Year = time_info.tm_year % 100;
            hex_time.u8Month = time_info.tm_mon + 1;
            hex_time.u8Day = time_info.tm_mday;
            hex_time.u8Hour = time_info.tm_hour;
            hex_time.u8Minutes = time_info.tm_min;
            hex_time.u8Second = time_info.tm_sec;

            // 保存到文件
            int result = SaveMudsDataToFile(record->start_distance,record->water_level,&hex_time,
                                            record->depth,(uint32_t)(muds_data->fResult * 10000), // 转换为0.0001kg/m³
                                            muds_data->u64GetDataTime);

            if (result == 0) 
            {
                saved_count++;
                record->final_data_sent = true;
                record->data_requested = true;
            }
        }
    }

    pthread_mutex_unlock(&g_measurementRecordManager.lock);

    LOG(LOG_DEBUG, "Processed and saved %u MUDS data points to file", saved_count);
    return saved_count;
}

// 处理并保存DOPPLOR最终数据到文件
int ProcessAndSaveDopplorFinalData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) 
{
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No DOPPLOR data to process and save");
        return 0;
    }

    LOG(LOG_DEBUG, "Processing and saving %u DOPPLOR data points to file", data_count);

    pthread_mutex_lock(&g_measurementRecordManager.lock);

    int saved_count = 0;

    for (uint32_t i = 0; i < data_count; i++) {
        uint8_t* single_data = data_array + (i * single_data_length);
        DopplorResult* dopplor_data = (DopplorResult*)single_data;

        // 查找对应的测量记录
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_DOPPLOR, dopplor_data->u64GetDataTime);

        if (record) {
            // 转换时间格式
            struct tm time_info = timestamp_to_tm(record->start_time);
            HEX_DATETIME hex_time;
            hex_time.u8Year = time_info.tm_year % 100;
            hex_time.u8Month = time_info.tm_mon + 1;
            hex_time.u8Day = time_info.tm_mday;
            hex_time.u8Hour = time_info.tm_hour;
            hex_time.u8Minutes = time_info.tm_min;
            hex_time.u8Second = time_info.tm_sec;

            // 保存到文件
            int result = SaveDopplorDataToFile(
                                                record->start_distance,
                                                record->water_level,
                                                &hex_time,
                                                (uint16_t)(dopplor_data->fSpeed * 1000), // 转换为千分之一
                                                80, // 默认信号强度
                                                100, // 默认系数
                                                record->depth,
                                                dopplor_data->u64GetDataTime
                                                );

            if (result == 0) {
                saved_count++;
                record->final_data_sent = true;
                record->data_requested = true;
            }
        }
    }

    pthread_mutex_unlock(&g_measurementRecordManager.lock);

    LOG(LOG_INFO, "Processed and saved %u DOPPLOR data points to file", saved_count);
    return saved_count;
}

// 处理并保存ROTATOR最终数据到文件
int ProcessAndSaveRotatorFinalData(uint8_t* data_array, uint32_t data_count, uint16_t single_data_length) 
{
    if (!data_array || data_count == 0) {
        LOG(LOG_WARNING, "No ROTATOR data to process and save");
        return 0;
    }

    LOG(LOG_DEBUG, "Processing and saving %u ROTATOR data points to file", data_count);

    pthread_mutex_lock(&g_measurementRecordManager.lock);

    int saved_count = 0;

    for (uint32_t i = 0; i < data_count; i++) {
        uint8_t* single_data = data_array + (i * single_data_length);
        RotatorResult* rotator_data = (RotatorResult*)single_data;

        // 查找对应的测量记录
        MeasurementRecord* record = FindMeasurementRecordByDataTime(AUTO_MEASUREMENT_ROTATOR, rotator_data->u64GetDataTime);

        if (record) {
            // 转换时间格式
            struct tm time_info = timestamp_to_tm(record->start_time);
            HEX_DATETIME hex_time;
            hex_time.u8Year = time_info.tm_year % 100;
            hex_time.u8Month = time_info.tm_mon + 1;
            hex_time.u8Day = time_info.tm_mday;
            hex_time.u8Hour = time_info.tm_hour;
            hex_time.u8Minutes = time_info.tm_min;
            hex_time.u8Second = time_info.tm_sec;

            // 计算流速
            uint16_t speed = (uint16_t)((g_stTyls_config.stRotatorConfig.fa_value + 
                                g_stTyls_config.stRotatorConfig.fb_value * 
                                (rotator_data->u32SignalNum / g_stTyls_config.stRotatorConfig.u16n_value)) * 1000);

            // 保存到文件
            int result = SaveRotatorDataToFile(
                                                record->start_distance,
                                                record->water_level,
                                                &hex_time,
                                                speed,
                                                g_stMeasureTime.u16Rotator, // 历时
                                                rotator_data->u32SignalNum,
                                                record->depth,
                                                rotator_data->u64GetDataTime
            );

            if (result == 0) {
                saved_count++;
                record->final_data_sent = true;
                record->data_requested = true;
            }
        }
    }

    pthread_mutex_unlock(&g_measurementRecordManager.lock);

    LOG(LOG_INFO, "Processed and saved %u ROTATOR data points to file", saved_count);
    return saved_count;
}


int SendMudsDataFromFile(void) {
    LOG(LOG_DEBUG, "Sending MUDS data from file");
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(MUDS_DATA_FILE, "r");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open MUDS data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return 0;
    }
    
    // 按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint8_t depth_count;
        struct {
            uint8_t depth;
            uint32_t value;
        } depths[MAX_SUB_DEEP_NUM];
    } MudsGroup;
    
    MudsGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    char line[256];
    uint32_t line_count = 0;
    
    // 读取并解析文件
    while (fgets(line, sizeof(line), file)) 
    {
        line_count++;
        // 去除换行符
        line[strcspn(line, "\n")] = 0;
        line[strcspn(line, "\r")] = 0;  // 同时去除可能的回车符
        
        if (strlen(line) == 0) {
            continue;  // 跳过空行
        }
        
        // 打印原始行以便调试
        LOG(LOG_DEBUG, "Sending MUDS data from file Line %u data is ", line_count);
        LOG_ARRAY(LOG_DEBUG, line,strlen(line),"%c");
        uint32_t start_distance, water_level, value;
        HEX_DATETIME start_time;
        uint8_t depth;
        uint64_t timestamp;
        
        // 使用临时变量解析,因为HEX_DATETIME成员是uint8_t,而%u需要unsigned int
        unsigned int tmp_year, tmp_month, tmp_day, tmp_hour, tmp_min, tmp_sec;
        
        // 关键修复：使用临时变量解析所有时间字段
        int parsed = sscanf(line, "%u,%u,%u,%u,%u,%u,%u,%u,%hhu,%u,%llu",
                   &start_distance, 
                   &water_level,
                   &tmp_year, 
                   &tmp_month, 
                   &tmp_day,
                   &tmp_hour, 
                   &tmp_min,
                   &tmp_sec,
                   &depth, 
                   &value, 
                   &timestamp);
        
        // 将临时变量赋值给HEX_DATETIME结构体
        start_time.u8Year = (uint8_t)tmp_year;
        start_time.u8Month = (uint8_t)tmp_month;
        start_time.u8Day = (uint8_t)tmp_day;
        start_time.u8Hour = (uint8_t)tmp_hour;
        start_time.u8Minutes = (uint8_t)tmp_min;
        start_time.u8Second = (uint8_t)tmp_sec;
        
        LOG(LOG_DEBUG, "Parsed %d fields", parsed);
        
        if (parsed == 11) 
        {
            // 验证解析结果
            LOG(LOG_DEBUG, "Parsed: dist=%u, water=%u, time=%u-%u-%u %u:%u:%u, depth=%u, value=%u, ts=%llu",
                start_distance, water_level,
                start_time.u8Year, start_time.u8Month, start_time.u8Day,
                start_time.u8Hour, start_time.u8Minutes, start_time.u8Second,
                depth, value, timestamp);
            
            // 查找或创建分组
            bool found = false;
            for (uint32_t i = 0; i < group_count; i++) 
            {
                if (groups[i].start_distance == start_distance) {
                    // 添加到现有分组
                    if (groups[i].depth_count < MAX_SUB_DEEP_NUM) {
                        groups[i].depths[groups[i].depth_count].depth = depth;
                        groups[i].depths[groups[i].depth_count].value = value;
                        groups[i].depth_count++;
                        
                        LOG(LOG_DEBUG, "Added to existing group %u: depth=%u, value=%u", 
                            i, depth, value);
                    }
                    found = true;
                    break;
                }
            }
            
            if (!found && group_count < 50) {
                // 创建新分组
                groups[group_count].start_distance = start_distance;
                groups[group_count].water_level = water_level;
                memcpy(&groups[group_count].start_time, &start_time, sizeof(HEX_DATETIME));
                groups[group_count].depths[0].depth = depth;
                groups[group_count].depths[0].value = value;
                groups[group_count].depth_count = 1;
                
                LOG(LOG_DEBUG, "Created new group %u: start_dist=%u, depth=%u, value=%u", 
                    group_count, start_distance, depth, value);
                
                group_count++;
            }
        }
        else
        {
            LOG(LOG_WARNING, "Failed to parse line %u: '%s' (expected 11 fields, got %d)", 
                line_count, line, parsed);
        }
    }
    
    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "File parsing complete: %u lines read, %u groups created", 
        line_count, group_count);
    
    if (group_count == 0) {
        LOG(LOG_WARNING, "No MUDS data found in file");
        return 0;
    }
    
    // 打印分组统计信息
    for (uint32_t i = 0; i < group_count; i++) {
        LOG(LOG_DEBUG, "Group %u: start_dist=%u, water_level=%u, depth_count=%u", 
            i, groups[i].start_distance, groups[i].water_level, groups[i].depth_count);
    }
    
    // 构建上报数据结构
    ReportAUTOSedimentValue report;
    memset(&report, 0, sizeof(report));
    report.u8ValueNum = 0;
    
    // 填充测线数据
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) 
    {
        if (groups[i].depth_count > 0) 
        {
            ReportAUTOSedimentValueBody* body = &report.stSedimentValue[report.u8ValueNum];
            
            body->u32StartDistance = groups[i].start_distance;
            body->u32WaterLevel = groups[i].water_level;
            memcpy(&body->stStartTime, &groups[i].start_time, sizeof(HEX_DATETIME));
            
            // 计算平均含沙量
            uint32_t total = 0;
            for (uint8_t j = 0; j < groups[i].depth_count; j++)
            {
                total += groups[i].depths[j].value;
            }
            body->u32AverSedimentValue = total / groups[i].depth_count;
            
            // 使用最小深度
            uint8_t min_depth = 255;
            for (uint8_t j = 0; j < groups[i].depth_count; j++) 
            {
                if (groups[i].depths[j].depth < min_depth) 
                {
                    min_depth = groups[i].depths[j].depth;
                }
            }
            body->u8Deepth = min_depth;
            
            body->u8SubDeepthNum = groups[i].depth_count;
            
            // 填充子深度含沙量
            for (uint8_t j = 0; j < groups[i].depth_count && j < MAX_SUB_DEEP_NUM; j++) 
            {
                body->SubDeepMuds[j] = groups[i].depths[j].value;
            }
            
            LOG(LOG_DEBUG, "Prepared line %u: start_dist=%u, avg_value=%u, depth_count=%u, min_depth=%u",
                report.u8ValueNum, body->u32StartDistance, body->u32AverSedimentValue, 
                body->u8SubDeepthNum, body->u8Deepth);
            
            report.u8ValueNum++;
        }
    }
    
    if (report.u8ValueNum > 0) {
        // 填充命令头
        report.stCommandHead.u32Command = REPORT_AUTO_SEDIMENT_VALUE;
        report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        
        // 计算数据包长度
        uint32_t packet_length = sizeof(SeriverCommandHead) + 1;
        for (int i = 0; i < report.u8ValueNum; i++) {
            packet_length += (4 + 4 + 6 + 1 + 4 + 1 + (4 * report.stSedimentValue[i].u8SubDeepthNum));
        }
        packet_length += sizeof(SeriverCommandTail);
        
        report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
        LOG(LOG_DEBUG, "Sending MUDS packet: %u values, packet_length=%u", 
            report.u8ValueNum, packet_length);
        
        // 发送数据
        SendDataToDes((uint8_t *)&report, packet_length - 4,SD_DRIVE_ID , SD_RTU_ID);
        
        LOG(LOG_INFO, "Sent MUDS data from file: %u values", report.u8ValueNum);
    } 
    else {
        LOG(LOG_WARNING, "No valid MUDS data prepared for sending");
    }
    
    // 清空文件
    ClearDataFile(MUDS_DATA_FILE);
    
    return report.u8ValueNum;
}

int SendDopplorDataFromFile(void) {
    LOG(LOG_DEBUG, "Sending DOPPLOR data from file");
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(DOPPLOR_DATA_FILE, "r");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open DOPPLOR data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return 0;
    }
    
    // 按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint16_t speed;
        uint8_t signal_intensity;
        uint8_t cv;
        uint8_t depth;
        uint32_t count; // 用于平均
    } DopplorGroup;
    
    DopplorGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    char line[256];
    uint32_t line_count = 0;
    
    // 读取并解析文件
    while (fgets(line, sizeof(line), file)) {
        line_count++;
        // 去除换行符
        line[strcspn(line, "\n")] = 0;
        line[strcspn(line, "\r")] = 0;
        
        if (strlen(line) == 0) {
            continue;  // 跳过空行
        }
        
        LOG(LOG_DEBUG, "Line %u: %s", line_count, line);
        
        uint32_t start_distance, water_level;
        HEX_DATETIME start_time;
        uint16_t speed;
        uint8_t signal_intensity, cv, depth;
        uint64_t timestamp;
        
        // 使用临时变量解析时间字段
        unsigned int tmp_year, tmp_month, tmp_day, tmp_hour, tmp_min, tmp_sec;
        
        int parsed = sscanf(line, "%u,%u,%u,%u,%u,%u,%u,%u,%hu,%hhu,%hhu,%hhu,%llu",
                   &start_distance, 
                   &water_level,
                   &tmp_year, 
                   &tmp_month, 
                   &tmp_day,
                   &tmp_hour, 
                   &tmp_min,
                   &tmp_sec,
                   &speed, 
                   &signal_intensity, 
                   &cv,
                   &depth, 
                   &timestamp);
        
        // 将临时变量赋值给HEX_DATETIME结构体
        start_time.u8Year = (uint8_t)tmp_year;
        start_time.u8Month = (uint8_t)tmp_month;
        start_time.u8Day = (uint8_t)tmp_day;
        start_time.u8Hour = (uint8_t)tmp_hour;
        start_time.u8Minutes = (uint8_t)tmp_min;
        start_time.u8Second = (uint8_t)tmp_sec;
        
        LOG(LOG_DEBUG, "Parsed %d fields", parsed);
        
        if (parsed == 13) {
            LOG(LOG_DEBUG, "Parsed: dist=%u, water=%u, time=%u-%u-%u %u:%u:%u, speed=%u, sig=%u, cv=%u, depth=%u, ts=%llu",
                start_distance, water_level,
                start_time.u8Year, start_time.u8Month, start_time.u8Day,
                start_time.u8Hour, start_time.u8Minutes, start_time.u8Second,
                speed, signal_intensity, cv, depth, timestamp);
            
            // 查找或创建分组
            bool found = false;
            for (uint32_t i = 0; i < group_count; i++) {
                if (groups[i].start_distance == start_distance) {
                    // 累加数据用于平均
                    groups[i].speed += speed;
                    groups[i].signal_intensity = signal_intensity; // 使用最后接收的信号强度
                    groups[i].cv = cv; // 使用最后接收的系数
                    groups[i].count++;
                    found = true;
                    LOG(LOG_DEBUG, "Added to existing group %u: speed=%u, count=%u", 
                        i, speed, groups[i].count);
                    break;
                }
            }
            
            if (!found && group_count < 50) {
                // 创建新分组
                groups[group_count].start_distance = start_distance;
                groups[group_count].water_level = water_level;
                memcpy(&groups[group_count].start_time, &start_time, sizeof(HEX_DATETIME));
                groups[group_count].speed = speed;
                groups[group_count].signal_intensity = signal_intensity;
                groups[group_count].cv = cv;
                groups[group_count].depth = depth;
                groups[group_count].count = 1;
                
                LOG(LOG_DEBUG, "Created new group %u: start_dist=%u, speed=%u, depth=%u", 
                    group_count, start_distance, speed, depth);
                
                group_count++;
            }
        } else {
            LOG(LOG_WARNING, "Failed to parse line %u: '%s' (expected 13 fields, got %d)", 
                line_count, line, parsed);
        }
    }
    
    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "File parsing complete: %u lines read, %u groups created", 
        line_count, group_count);
    
    if (group_count == 0) {
        LOG(LOG_WARNING, "No DOPPLOR data found in file");
        return 0;
    }
    
    // 构建上报数据结构
    ReportAUTODopplerValue report;
    memset(&report, 0, sizeof(report));
    report.u8ValueNum = 0;
    report.u16SecitionSeri = g_stSection_new.u16SectionSeri;
    report.u16MeasureSeri = 1;
    
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) {
        ReportAUTODopplerValueBody* body = &report.stSedimentValue[report.u8ValueNum];
        
        body->u32StartDistance = groups[i].start_distance;
        body->u32WaterLevel = groups[i].water_level;
        memcpy(&body->stStartTime, &groups[i].start_time, sizeof(HEX_DATETIME));
        
        // 计算平均流速
        if (groups[i].count > 0) {
            body->u16Speed = groups[i].speed / groups[i].count;
        } else {
            body->u16Speed = 0;
        }
        
        body->u8SignalItensity = groups[i].signal_intensity;
        body->u8CV = groups[i].cv;
        body->u8deepth = groups[i].depth;
        
        LOG(LOG_DEBUG, "Prepared doppler line %u: start_dist=%u, speed=%u, depth=%u", 
            report.u8ValueNum, body->u32StartDistance, body->u16Speed, body->u8deepth);
        
        report.u8ValueNum++;
    }
    
    if (report.u8ValueNum > 0) {
        // 填充命令头
        report.stCommandHead.u32Command = REPORT_AUTO_DOPPLER_VALUE;
        report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        
        // 计算数据包长度
        uint32_t packet_length = sizeof(SeriverCommandHead) + 5 + 
                                (sizeof(ReportAUTODopplerValueBody) * report.u8ValueNum) + 
                                sizeof(SeriverCommandTail);
        
        report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
        LOG(LOG_DEBUG, "Sending DOPPLOR packet: %u values, packet_length=%u", 
            report.u8ValueNum, packet_length);
        
        // 发送数据
        SendDataToDes((uint8_t *)&report, packet_length - 4, SD_DRIVE_ID , SD_RTU_ID);
        
        LOG(LOG_INFO, "Sent DOPPLOR data from file: %u values", report.u8ValueNum);
    } else {
        LOG(LOG_WARNING, "No valid DOPPLOR data prepared for sending");
    }
    
    // 清空文件
    ClearDataFile(DOPPLOR_DATA_FILE);
    
    return report.u8ValueNum;
}

int SendRotatorDataFromFile(void) {
    LOG(LOG_DEBUG, "Sending ROTATOR data from file");
    
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(ROTATOR_DATA_FILE, "r");
    if (!file) {
        LOG(LOG_ERROR, "Failed to open ROTATOR data file");
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return 0;
    }
    
    // 按起点距分组的数据结构
    typedef struct {
        uint32_t start_distance;
        uint32_t water_level;
        HEX_DATETIME start_time;
        uint16_t speed;
        uint8_t duration;
        uint16_t signal_num;
        uint8_t depth;
        uint32_t count; // 用于平均
    } RotatorGroup;
    
    RotatorGroup groups[50];
    memset(groups, 0, sizeof(groups));
    uint32_t group_count = 0;
    
    char line[256];
    uint32_t line_count = 0;
    
    // 读取并解析文件
    while (fgets(line, sizeof(line), file)) {
        line_count++;
        // 去除换行符
        line[strcspn(line, "\n")] = 0;
        line[strcspn(line, "\r")] = 0;
        
        if (strlen(line) == 0) {
            continue;  // 跳过空行
        }
        
        LOG(LOG_DEBUG, "Line %u: %s", line_count, line);
        
        uint32_t start_distance, water_level;
        HEX_DATETIME start_time;
        uint16_t speed, signal_num;
        uint8_t duration, depth;
        uint64_t timestamp;
        
        // 使用临时变量解析时间字段
        unsigned int tmp_year, tmp_month, tmp_day, tmp_hour, tmp_min, tmp_sec;
        
        int parsed = sscanf(line, "%u,%u,%u,%u,%u,%u,%u,%u,%hu,%hhu,%hu,%hhu,%llu",
                   &start_distance, 
                   &water_level,
                   &tmp_year, 
                   &tmp_month, 
                   &tmp_day,
                   &tmp_hour, 
                   &tmp_min,
                   &tmp_sec,
                   &speed, 
                   &duration,
                   &signal_num,
                   &depth, 
                   &timestamp);
        
        // 将临时变量赋值给HEX_DATETIME结构体
        start_time.u8Year = (uint8_t)tmp_year;
        start_time.u8Month = (uint8_t)tmp_month;
        start_time.u8Day = (uint8_t)tmp_day;
        start_time.u8Hour = (uint8_t)tmp_hour;
        start_time.u8Minutes = (uint8_t)tmp_min;
        start_time.u8Second = (uint8_t)tmp_sec;
        
        LOG(LOG_DEBUG, "Parsed %d fields", parsed);
        
        if (parsed == 13) {
            LOG(LOG_DEBUG, "Parsed: dist=%u, water=%u, time=%u-%u-%u %u:%u:%u, speed=%u, duration=%u, sig_num=%u, depth=%u, ts=%llu",
                start_distance, water_level,
                start_time.u8Year, start_time.u8Month, start_time.u8Day,
                start_time.u8Hour, start_time.u8Minutes, start_time.u8Second,
                speed, duration, signal_num, depth, timestamp);
            
            // 查找或创建分组
            bool found = false;
            for (uint32_t i = 0; i < group_count; i++) {
                if (groups[i].start_distance == start_distance) {
                    // 累加数据用于平均
                    groups[i].speed += speed;
                    groups[i].signal_num += signal_num;
                    groups[i].count++;
                    found = true;
                    LOG(LOG_DEBUG, "Added to existing group %u: speed=%u, sig_num=%u, count=%u", 
                        i, speed, signal_num, groups[i].count);
                    break;
                }
            }
            
            if (!found && group_count < 50) {
                // 创建新分组
                groups[group_count].start_distance = start_distance;
                groups[group_count].water_level = water_level;
                memcpy(&groups[group_count].start_time, &start_time, sizeof(HEX_DATETIME));
                groups[group_count].speed = speed;
                groups[group_count].duration = duration;
                groups[group_count].signal_num = signal_num;
                groups[group_count].depth = depth;
                groups[group_count].count = 1;
                
                LOG(LOG_DEBUG, "Created new group %u: start_dist=%u, speed=%u, sig_num=%u, depth=%u", 
                    group_count, start_distance, speed, signal_num, depth);
                
                group_count++;
            }
        } else {
            LOG(LOG_WARNING, "Failed to parse line %u: '%s' (expected 13 fields, got %d)", 
                line_count, line, parsed);
        }
    }
    
    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "File parsing complete: %u lines read, %u groups created", 
        line_count, group_count);
    
    if (group_count == 0) {
        LOG(LOG_WARNING, "No ROTATOR data found in file");
        return 0;
    }
    
    // 构建上报数据结构
    ReportAUTORotatorValue report;
    memset(&report, 0, sizeof(report));
    report.u8ValueNum = 0;
    report.u16SecitionSeri = g_stSection_new.u16SectionSeri;
    report.u16MeasureSeri = 1;
    
    for (uint32_t i = 0; i < group_count && i < MAX_LINE_NUM; i++) {
        ReportAUTORotatorValueBody* body = &report.stSedimentValue[report.u8ValueNum];
        
        body->u32StartDistance = groups[i].start_distance;
        body->u32WaterLevel = groups[i].water_level;
        memcpy(&body->stStartTime, &groups[i].start_time, sizeof(HEX_DATETIME));
        
        // 计算平均值
        if (groups[i].count > 0) {
            body->u16Speed = groups[i].speed / groups[i].count; // 平均流速
            body->u16SignalNum = groups[i].signal_num / groups[i].count; // 平均信号数
        } else {
            body->u16Speed = 0;
            body->u16SignalNum = 0;
        }
        
        body->u8duration = groups[i].duration;
        body->u8deepth = groups[i].depth;
        
        LOG(LOG_DEBUG, "Prepared rotator line %u: start_dist=%u, speed=%u, sig_num=%u, depth=%u", 
            report.u8ValueNum, body->u32StartDistance, body->u16Speed, body->u16SignalNum, body->u8deepth);
        
        report.u8ValueNum++;
    }
    
    if (report.u8ValueNum > 0) {
        // 填充命令头
        report.stCommandHead.u32Command = REPORT_AUTO_ROTATOR_VLUE;
        report.stCommandHead.u32CommandSeri = g_u32CommansSeri++;
        
        // 计算数据包长度
        uint32_t packet_length = sizeof(SeriverCommandHead) + 5 + 
                                (sizeof(ReportAUTORotatorValueBody) * report.u8ValueNum) + 
                                sizeof(SeriverCommandTail);
        
        report.stCommandHead.u32CommandLen = packet_length;
        memcpy(&report.stCommandHead.au8StationID, g_aStationID, sizeof(g_aStationID));
        
        LOG(LOG_DEBUG, "Sending ROTATOR packet: %u values, packet_length=%u", 
            report.u8ValueNum, packet_length);
        
        // 发送数据
        SendDataToDes((uint8_t *)&report, packet_length - 4, SD_DRIVE_ID , SD_RTU_ID);
        
        LOG(LOG_INFO, "Sent ROTATOR data from file: %u values", report.u8ValueNum);
    } else {
        LOG(LOG_WARNING, "No valid ROTATOR data prepared for sending");
    }
    
    // 清空文件
    ClearDataFile(ROTATOR_DATA_FILE);
    
    return report.u8ValueNum;
}

// 清空数据文件
int ClearDataFile(const char* filename) {
    pthread_mutex_lock(&g_adcp_file_mutex);
    
    FILE* file = fopen(filename, "w");
    if (!file) {
        LOG(LOG_ERROR, "Failed to clear data file: %s", filename);
        pthread_mutex_unlock(&g_adcp_file_mutex);
        return -1;
    }
    
    fclose(file);
    pthread_mutex_unlock(&g_adcp_file_mutex);
    
    LOG(LOG_DEBUG, "Cleared data file: %s", filename);
    return 0;
}


// 通用的超时检查线程函数
static void* generic_timeout_check_thread(void* arg) {
    TimeoutManager* manager = (TimeoutManager*)arg;
    
    LOG(LOG_DEBUG, "Timeout thread started for type: %s, waiting %u seconds", 
        pDataTypeName[manager->measurement_type], manager->timeout_seconds);
    
    // 等待指定的超时时间
    sleep(manager->timeout_seconds);
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    // 检查是否仍然需要处理
    if (manager->timeout_active) 
    {
        LOG(LOG_WARNING, "%s measurement timeout after %u seconds! Expected %u packets, received %u packets",
            pDataTypeName[manager->measurement_type], 
            manager->timeout_seconds,
            manager->expected_packets,
            manager->received_packets);
        
        // 设置超时标志
        pthread_mutex_lock(&g_measurementRecordManager.lock);
        g_measurementRecordManager.btime_out_flag = true;
        pthread_mutex_unlock(&g_measurementRecordManager.lock);
        
        // 处理超时
        switch (manager->measurement_type) {
            case AUTO_MEASUREMENT_MUDS:
                SendMudsDataFromFile();
                break;
            case AUTO_MEASUREMENT_ROTATOR:
                SendRotatorDataFromFile();
                break;
            case AUTO_MEASUREMENT_DOPPLOR:
                SendDopplorDataFromFile();
                break;
            default:
                LOG(LOG_WARNING, "Unknown measurement type for timeout: %d", 
                    manager->measurement_type);
                break;
        }
    }
    
    manager->timeout_active = false;
    pthread_mutex_unlock(&manager->timeout_mutex);
    
    LOG(LOG_DEBUG, "Timeout thread finished for type: %s", 
        pDataTypeName[manager->measurement_type]);
    
    return NULL;
}

// 通用的超时定时器启动函数
// 通用的超时定时器启动函数
void StartGenericTimeoutTimer(TimeoutManager* manager, AUTO_MEASUREMENT_TYPE type) {
    if (!manager) {
        LOG(LOG_ERROR, "StartGenericTimeoutTimer: manager is NULL");
        return;
    }
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    // 如果已经有活动的定时器,先停止
    if (manager->timeout_active) {
        LOG(LOG_DEBUG, "Stopping existing timeout timer for type %s", pDataTypeName[type]);
        StopGenericTimeoutTimer(manager);
    }
    
    // 初始化管理器
    manager->measurement_type = type;
    
    // 设置超时时间
    manager->timeout_seconds = 300; // 默认300秒,可以根据需要调整
    
    // 重置状态
    manager->timeout_active = true;
    manager->received_packets = 0;
    manager->expected_packets = 0;
    manager->last_received_time = get_current_time_ms();
    
    // 创建超时检查线程
    if (pthread_create(&manager->timeout_thread_id, NULL, 
                       generic_timeout_check_thread, (void*)manager) == 0) {
        pthread_detach(manager->timeout_thread_id);
        LOG(LOG_DEBUG, "Started timeout timer for type: %s (%u seconds)", 
            pDataTypeName[manager->measurement_type], manager->timeout_seconds);
    } else {
        LOG(LOG_ERROR, "Failed to create timeout thread for type: %s", 
            pDataTypeName[manager->measurement_type]);
        manager->timeout_active = false;
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}



// 停止通用的超时定时器
void StopGenericTimeoutTimer(TimeoutManager* manager) {
    if (!manager) {
        return;
    }
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    if (manager->timeout_active) {
        manager->timeout_active = false;
        LOG(LOG_DEBUG, "Stopped timeout timer for type: %s", 
            pDataTypeName[manager->measurement_type]);
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}
// 添加更新包数的函数
void UpdateGenericTimeoutTimer(TimeoutManager* manager, uint16_t current_packet, uint16_t total_packets) {
    if (!manager) {
        return;
    }
    
    pthread_mutex_lock(&manager->timeout_mutex);
    
    if (manager->timeout_active) {
        // 如果是第一个包,设置期望的总包数
        if (manager->expected_packets == 0 && total_packets > 0) {
            manager->expected_packets = total_packets;
        }
        
        // 更新已接收包数
        manager->received_packets = current_packet;
        manager->last_received_time = get_current_time_ms();
        
        LOG(LOG_DEBUG, "Updated packets for %s: current=%u, total=%u, expected=%u", 
            pDataTypeName[manager->measurement_type], 
            current_packet, total_packets, manager->expected_packets);
    }
    
    pthread_mutex_unlock(&manager->timeout_mutex);
}