#include "lingkuai_adcp.h"
#include "sensor_proc.h"
#include "dma_5213.h"
#include "CRC.h"
#include "log.h"
#include "SL651_2014.h"
#include <math.h>

// 定义速度结构体
typedef struct {
    double east;    // 东分量 (m/s)
    double north;   // 北分量 (m/s)
    double up;      // 垂直分量 (m/s)
} Velocity3D;

// 新增：绝对流速计算结构体
typedef struct {
    float east_velocity;    // 东向绝对流速 (m/s)
    float north_velocity;   // 北向绝对流速 (m/s)
    float up_velocity;      // 垂直向绝对流速 (m/s)
    float speed_magnitude;  // 流速大小 (m/s)
    float direction;        // 流向 (度)
    float fAvg_Depth;       // 平均深度
    uint32_t start_distance; // 起点距
    uint32_t water_level;   // 水位
    time_t timestamp;       // 时间戳
    
    // 新增：分层流速信息
    LayerVelocity* layer_velocities; // 分层流速数组
    int layer_count;         // 层数
} AbsoluteVelocityData;

// 新增：全局变量存储最新的底跟踪数据
static ADCP_Data g_lastBottomTrack;   /* BSS 零初始化 */
static bool g_hasBottomTrackData = false;
float g_fAvg_Depth = 0.0f;

// FlowQuest 
const uint8_t *ADCP_POWER_ON = (const uint8_t *)"Ready\r\n";
const uint8_t UNUSE[] = {0XFF,0XFF,0X7B,0XF2};
const uint8_t UNUSE2[] = {0XFF,0XFF,0X7B,0XD2};
const uint8_t ADCP_CONFIG_1[] = {"0101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101!FQDL~&CMD%.9595"};
const uint8_t ADCP_CONFIG_2[] = {"0101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101010101!FQDL~&CMD%.8282"};
const uint8_t ADCP_START_RUN_1[] = {"#&!LQFQ.COMD8484"};
const uint8_t ADCP_START_RUN_2[] = {"#&!LQFQ.COMD0707#&!LQFQ.COMD3232#&!LQFQ.COMD0505#&!LQFQ.COMD0505!FQDL~&CMD%.8888!FQDL~&CMD%.8888"};
const uint8_t ADCP_CONFIG_1_REC[] = {"DSP_CONF"};
const uint8_t ADCP_CONFIG_2_REC[] = {"DL_CONF_14HR"};
const uint8_t ADCP_START_REC[] = {"DL_DSCH"};
const uint8_t ADCP_WATER_TRACK_HEAD_FLAG[] = {0X24, 0X23, 0X46, 0X51, 0X2E, 0X45, 0X4E, 0X53};
const uint8_t ADCP_BOTTOM_TRACK_HEAD_FLAG[] = {0X24, 0X23, 0X46, 0X51, 0X2E, 0X4E, 0X41, 0X56};
const uint8_t ADCP_WATER_TRACK_UNKNOWN_FLAG[] = {0X46, 0X51, 0X2E, 0X32, 0X4D, 0X2E};   
ADCP_Data g_stWater_track_result;
ADCP_Data g_stBottom_track_result;

// 新增：坐标系转换函数（根据文档中的转换方法）
void instrument_to_earth_coordinate(const int16_t instrument_vel[3], const int16_t rph[3], float earth_vel[3]) 
{
    // 将RPH值从原始数据转换为弧度
    // 根据文档,RPH值需要转换为实际角度值
    float roll, pitch, heading;
    
    // 根据文档,RPH值的转换方式：
    // 横摇和纵摇：原始值/100.0得到角度（度）,再转弧度
    // 航向：原始值/10.0得到角度（度）,再转弧度
    roll = (rph[0] / 100.0f) * M_PI / 180.0f;    // 横摇角
    pitch = (rph[1] / 100.0f) * M_PI / 180.0f;   // 纵摇角
    heading = (rph[2] / 10.0f) * M_PI / 180.0f;  // 航向角
    
    LOG(LOG_DEBUG, "RPH angles - Roll: %.2f°, Pitch: %.2f°, Heading: %.1f°", 
        rph[0]/100.0f, rph[1]/100.0f, rph[2]/10.0f);
    
    // 构建旋转矩阵（根据文档中的MATLAB代码）
    float M_roll[3][3] = {
        {1, 0, 0},
        {0, cosf(roll), -sinf(roll)},
        {0, sinf(roll), cosf(roll)}
    };
    
    float M_pitch[3][3] = {
        {cosf(pitch), 0, sinf(pitch)},
        {0, 1, 0},
        {-sinf(pitch), 0, cosf(pitch)}
    };
    
    float M_hd[3][3] = {
        {cosf(heading), -sinf(heading), 0},
        {sinf(heading), cosf(heading), 0},
        {0, 0, 1}
    };
    
    // 将仪器坐标系速度转换为米/秒
    float V_instrument[3] = {
        instrument_vel[0] / 1000.0f,  // 转换为 m/s
        instrument_vel[1] / 1000.0f,
        instrument_vel[2] / 1000.0f
    };
    
    LOG(LOG_DEBUG, "Instrument velocity: E=%.3f, N=%.3f, U=%.3f m/s", 
        V_instrument[0], V_instrument[1], V_instrument[2]);
    
    // 计算旋转：M_hd * M_pitch * M_roll * V_instrument
    float temp[3] = {0};
    float temp2[3] = {0};
    
    // M_roll * V_instrument
    for (int i = 0; i < 3; i++) {
        temp[i] = 0;
        for (int j = 0; j < 3; j++) 
        {
            temp[i] += M_roll[i][j] * V_instrument[j];
        }
    }
    
    // M_pitch * temp
    for (int i = 0; i < 3; i++) {
        temp2[i] = 0;
        for (int j = 0; j < 3; j++) {
            temp2[i] += M_pitch[i][j] * temp[j];
        }
    }
    
    // M_hd * temp2
    for (int i = 0; i < 3; i++) {
        earth_vel[i] = 0;
        for (int j = 0; j < 3; j++) {
            earth_vel[i] += M_hd[i][j] * temp2[j];
        }
    }
    
    LOG(LOG_DEBUG, "Earth velocity: E=%.3f, N=%.3f, U=%.3f m/s", 
        earth_vel[0], earth_vel[1], earth_vel[2]);
}

// 新增：计算每一层的深度（根据文档中的公式）
static float calculate_layer_depth(int layer_index, const ADCP_Data* water_track) 
{
    // 根据文档公式：第n层深度 = 入水深度 + 盲区长度 + 单元长度 × (n + 0.5)
    float depth_cm = water_track->depth + water_track->blind_zone + 
                    water_track->cell_length * (layer_index + 0.5f);
    return depth_cm / 100.0f; // 转换为米
}

// 修改：计算分层流速,使用底跟踪数据进行绝对流速计算
void calculate_layer_velocities(ADCP_Data* water_track, const ADCP_Data* bottom_track) 
{
    if (water_track == NULL || water_track->flow_data == NULL || 
        water_track->flow_layer_count == 0) {
        return;
    }


    
    // 分配内存存储分层流速数据
    if (water_track->layer_velocities != NULL) 
    {
        free(water_track->layer_velocities);
    }
    
    water_track->layer_velocities = (LayerVelocity*)malloc(water_track->flow_layer_count * sizeof(LayerVelocity));
    
    if (water_track->layer_velocities == NULL) 
    {
        LOG(LOG_ERROR, "Failed to allocate memory for layer velocities");
        return;
    }
    
    int16_t* flow_data = (int16_t*)water_track->flow_data;
    
    for (int i = 0; i < water_track->flow_layer_count; i++) 
    {
        LayerVelocity* layer = &water_track->layer_velocities[i];
        
        // 计算层深度
        layer->depth = calculate_layer_depth(i, water_track);
        
        // 获取原始流速数据（仪器坐标系）
        // 根据文档,每层6个字节：Vy Vx Vz（北、东、下）
        // 注意：水跟踪数据中的顺序是 Vy, Vx, Vz
        int16_t Vy = flow_data[i * 3];       // 北向速度（仪器坐标系）
        int16_t Vx = flow_data[i * 3 + 1];   // 东向速度（仪器坐标系）  
        int16_t Vz = flow_data[i * 3 + 2];   // 垂直速度（仪器坐标系）
        
        // 转换为仪器坐标系向量 [Vx, Vy, Vz]
        int16_t instrument_vel[3] = {Vx, Vy, Vz};
        
        // 转换到地球坐标系
        float earth_vel[3] = {0};
        instrument_to_earth_coordinate(instrument_vel, bottom_track->avg_rph, earth_vel);
        
        // 计算绝对流速：水跟踪流速 - 底跟踪船速
        if (g_hasBottomTrackData) {
            // 使用地球坐标系的底跟踪速度（船速）
            layer->east_velocity = earth_vel[0] - (g_lastBottomTrack.earth_velocity[0] / 1000.0f);
            layer->north_velocity = earth_vel[1] - (g_lastBottomTrack.earth_velocity[1] / 1000.0f);
            layer->up_velocity = earth_vel[2] - (g_lastBottomTrack.earth_velocity[2] / 1000.0f);
        } else 
        {
            // 没有底跟踪数据,使用相对流速
            layer->east_velocity = earth_vel[0];
            layer->north_velocity = earth_vel[1];
            layer->up_velocity = earth_vel[2];
        }
        
        // 计算流速大小和方向
        layer->speed_magnitude = sqrtf(layer->east_velocity * layer->east_velocity + 
                                      layer->north_velocity * layer->north_velocity);
        
        // 计算流向（0-360度,正北为0度,顺时针增加）
        if (fabsf(layer->east_velocity) > 0.001f || fabsf(layer->north_velocity) > 0.001f) {
            layer->direction = atan2f(layer->north_velocity, layer->east_velocity) * 180.0f / M_PI;
            if (layer->direction < 0) {
                layer->direction += 360.0f;
            }
        } else {
            layer->direction = 0.0f;
        }
        
        // 检查数据有效性
        layer->valid = (fabsf(layer->east_velocity) < 10.0f && 
                       fabsf(layer->north_velocity) < 10.0f &&
                       fabsf(layer->up_velocity) < 10.0f);
        
        if (layer->valid) {
            LOG(LOG_DEBUG, "Layer %d: depth=%.2fm, E=%.3f, N=%.3f, U=%.3f, speed=%.3f, dir=%.1f", 
                i, layer->depth, layer->east_velocity, layer->north_velocity, 
                layer->up_velocity, layer->speed_magnitude, layer->direction);
        }
    }
}

// 新增：计算平均流速
LayerVelocity calculate_average_velocity(const ADCP_Data* water_track) {
    LayerVelocity avg_vel = {0};
    
    if (water_track == NULL || water_track->layer_velocities == NULL || 
        water_track->flow_layer_count == 0) {
        return avg_vel;
    }
    
    int valid_layers = 0;
    
    for (int i = 0; i < water_track->flow_layer_count; i++) 
    {
        const LayerVelocity* layer = &water_track->layer_velocities[i];
        
        // 只使用有效数据
        if (!layer->valid) 
        {
            continue;
        }
        
        avg_vel.east_velocity += layer->east_velocity;
        avg_vel.north_velocity += layer->north_velocity;
        avg_vel.up_velocity += layer->up_velocity;
        avg_vel.speed_magnitude += layer->speed_magnitude;
        valid_layers++;
    }
    
    if (valid_layers > 0) 
    {
        avg_vel.east_velocity /= valid_layers;
        avg_vel.north_velocity /= valid_layers;
        avg_vel.up_velocity /= valid_layers;
        avg_vel.speed_magnitude /= valid_layers;
        
        // 计算平均流向
        if (fabsf(avg_vel.east_velocity) > 0.001f || fabsf(avg_vel.north_velocity) > 0.001f) 
        {
            avg_vel.direction = atan2f(avg_vel.north_velocity, avg_vel.east_velocity) * 180.0f / M_PI;
            if (avg_vel.direction < 0) 
            {
                avg_vel.direction += 360.0f;
            }
        } 
        else 
        {
            avg_vel.direction = 0.0f;
        }
        
        // 平均深度使用第一层深度（近似）
        avg_vel.depth = water_track->layer_velocities[0].depth;
    }
    
    LOG(LOG_DEBUG, "Average velocity: E=%.3f, N=%.3f, U=%.3f, speed=%.3f, dir=%.1f, valid_layers=%d", 
        avg_vel.east_velocity, avg_vel.north_velocity, avg_vel.up_velocity, 
        avg_vel.speed_magnitude, avg_vel.direction, valid_layers);
    
    return avg_vel;
}


// 时间解析辅助函数
static int parse_month_from_string(const char* month_str) {
    const char* months[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                           "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    
    for (int i = 0; i < 12; i++) {
        if (strncmp(month_str, months[i], 3) == 0) {
            return i + 1; // 返回1-12
        }
    }
    return 1; // 默认1月
}

// 解析24字节ASCII时间字符串
static int parse_ascii_timestamp(const uint8_t* ascii_data, int length, ADCP_Data* result) {
    if (length < 24) {
        return 0;
    }
    
    char time_str[25];
    memcpy(time_str, ascii_data, 24);
    time_str[24] = '\0';
    
    LOG(LOG_DEBUG, "Raw time string: %s", time_str);
    
    // 解析月份
    char month_str[4] = {0};
    memcpy(month_str, time_str + 4, 3);
    int month = parse_month_from_string(month_str);
    
    // 解析日期
    char day_str[3] = {0};
    memcpy(day_str, time_str + 8, 2);
    int day = atoi(day_str);
    
    // 解析时间
    char hour_str[3] = {0};
    char min_str[3] = {0};
    char sec_str[3] = {0};
    
    memcpy(hour_str, time_str + 11, 2);
    memcpy(min_str, time_str + 14, 2);
    memcpy(sec_str, time_str + 17, 2);
    
    int hour = atoi(hour_str);
    int minute = atoi(min_str);
    int second = atoi(sec_str);
    
    // 解析年份
    char year_str[5] = {0};
    memcpy(year_str, time_str + 20, 4);
    int year = atoi(year_str);
    
    // 存储解析后的时间
    result->parsed_time.tm_year = year - 1900;
    result->parsed_time.tm_mon = month - 1;
    result->parsed_time.tm_mday = day;
    result->parsed_time.tm_hour = hour;
    result->parsed_time.tm_min = minute;
    result->parsed_time.tm_sec = second;
    
    LOG(LOG_DEBUG, "Parsed time: %04d-%02d-%02d %02d:%02d:%02d", 
        year, month, day, hour, minute, second);
    
    return 24;
}








// 发送配置指令1
int send_Lingkuai_ADCP_CONFIG_1()
{
    int writeuint8_t = 0;
    
    writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, ADCP_CONFIG_1, sizeof(ADCP_CONFIG_1)-1);
    if(writeuint8_t < sizeof(ADCP_CONFIG_1)-1)
    {
        LOG(LOG_ERROR,"send_Linkuai_ADCP_CONFIG_1 ERROR");
        return ERROR;
    }
    LOG(LOG_DEBUG, "ADCP config1 sent, length: %d", writeuint8_t);
    return SUCCESS;
}

// 发送配置指令2
int send_Lingkuai_ADCP_CONFIG_2()
{
    int writeuint8_t = 0;
    
    writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, ADCP_CONFIG_2, sizeof(ADCP_CONFIG_2)-1);
    if(writeuint8_t < sizeof(ADCP_CONFIG_2)-1)
    {
        LOG(LOG_ERROR,"send_Linkuai_ADCP_CONFIG_2 ERROR");
        return ERROR;
    }
    LOG(LOG_DEBUG, "ADCP config2 sent, length: %d", writeuint8_t);
    return SUCCESS;
}

// 发送开始指令1
int send_Lingkuai_ADCP_Start_1()
{
    int writeuint8_t = 0;
    
    writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, ADCP_START_RUN_1, sizeof(ADCP_START_RUN_1)-1);
    if(writeuint8_t < sizeof(ADCP_START_RUN_1)-1)
    {
        LOG(LOG_ERROR,"send ADCP_START_RUN_1 ERROR");
        return ERROR;
    }
    LOG(LOG_DEBUG, "ADCP start1 sent, length: %d", writeuint8_t);
    return SUCCESS;
}

// 发送开始指令2
int send_Lingkuai_ADCP_Start_2()
{
    int writeuint8_t = 0;
    
    writeuint8_t = write(g_stDevicelist.UartList[g_stDevicelist.ADCP].i32fd, ADCP_START_RUN_2, sizeof(ADCP_START_RUN_2)-1);
    if(writeuint8_t < sizeof(ADCP_START_RUN_2)-1)
    {
        LOG(LOG_ERROR,"send ADCP_START_RUN_2 ERROR");
        return ERROR;
    }
    LOG(LOG_DEBUG, "ADCP start2 sent, length: %d", writeuint8_t);
    return SUCCESS;
}

// 灵快ADCP状态机全局状态变量
ADCP_StateMachine g_adcpSM = {
    .state = ADCP_STATE_IDLE,
    .config1RetryCount = 0,
    .config2RetryCount = 0,
    .stopConfig1RetryCount = 0,
    .stopConfig2RetryCount = 0,
    .timerStart = 0,
    .recvIndex = 0,
    .startSignal = false,
    .stopSignal = false,
    .u32StartDistance = 0,
    .isMeasuring = false,
    .config1AckReceived = false,
    .config2AckReceived = false,
    .startAckReceived = false,
    .GetMeasureDataFlag = false,
    .RestartCount = 0,
};

// 修改：强制重置ADCP状态机 - 优化重置逻辑
void force_reset_adcp_state_machine(void) {
    // 保存当前状态用于日志
    ADCP_State oldState = g_adcpSM.state;
    
    g_adcpSM.state = ADCP_STATE_IDLE;
    g_adcpSM.config1RetryCount = 0;
    g_adcpSM.config2RetryCount = 0;
    g_adcpSM.stopConfig1RetryCount = 0;
    g_adcpSM.stopConfig2RetryCount = 0;
    
    // 不清空接收缓冲区,保留可能的重要数据
    // g_adcpSM.recvIndex = 0;  // 注释掉这行,不清空缓冲区
    
    g_adcpSM.startSignal = false;
    g_adcpSM.stopSignal = false;
    g_adcpSM.isMeasuring = false;
    g_adcpSM.config1AckReceived = false;
    g_adcpSM.config2AckReceived = false;
    g_adcpSM.startAckReceived = false;
    g_adcpSM.RestartCount = 0;
    g_adcpSM.GetMeasureDataFlag = false;

    LOG(LOG_DEBUG, "ADCP state machine force reset from state %d to IDLE", oldState);
}

// 设置ADCP启动信号
void set_adcp_start_signal(bool signal) {
    if (signal) {
        // 强制重置状态机,确保重新开始流程
        force_reset_adcp_state_machine();
        

        g_adcpSM.startSignal = true;
        //g_adcpSM.u32StartDistance = g_stSensorSMContext.signal_info.u32StartDistence;
        LOG(LOG_DEBUG, "ADCP start signal set");
    }
}

// 设置ADCP停止信号
void set_adcp_stop_signal(bool signal) {
    if (signal) {
        g_adcpSM.stopSignal = true;
        LOG(LOG_DEBUG, "ADCP stop signal set");
    }
}


// 重置ADCP状态机（正常重置）
void reset_adcp_state_machine(void) {
    force_reset_adcp_state_machine();
}

// 状态机定时处理函数（无数据时调用）
void ADCP_StateMachine_TimerProcess(void) {
    ADCP_StateMachine_Process(NULL, 0);
}

// 状态机处理函数
int ADCP_StateMachine_Process(uint8_t* newData, int newDataLen) 
{
    int consumed = 0;
    ADCP_StateMachine* sm = &g_adcpSM;
    uint64_t currentTime = getCurrentTimeMs();
    
    // 如果有新数据,追加到缓冲区
    if (newData != NULL && newDataLen > 0) 
    {
        // 如果是空闲状态且没有开始信号,只保留少量数据用于检测设备状态
        if (sm->state == ADCP_STATE_IDLE && !sm->startSignal) 
        {
            // 只保留少量数据用于检测设备就绪状态,避免缓冲区溢出
            if (sm->recvIndex + newDataLen <= 256) 
            { // 限制空闲状态缓冲区大小
                memcpy(sm->recvBuffer + sm->recvIndex, newData, newDataLen);
                sm->recvIndex += newDataLen;
                consumed = newDataLen;
            } 
            else 
            {
                // 缓冲区快满时,丢弃旧数据,保留新数据
                int keepSize = 128; // 保留128字节用于检测
                if (sm->recvIndex > keepSize) 
                {
                    memmove(sm->recvBuffer, sm->recvBuffer + sm->recvIndex - keepSize, keepSize);
                    sm->recvIndex = keepSize;
                }
                // 添加新数据
                int addSize = (sizeof(sm->recvBuffer) - sm->recvIndex < newDataLen) ? 
                             (sizeof(sm->recvBuffer) - sm->recvIndex) : newDataLen;
                memcpy(sm->recvBuffer + sm->recvIndex, newData, addSize);
                sm->recvIndex += addSize;
                consumed = addSize;
            }
        } 
        else 
        {
            // 非空闲状态,正常处理数据
            if (sm->recvIndex + newDataLen <= sizeof(sm->recvBuffer)) 
            {
                memcpy(sm->recvBuffer + sm->recvIndex, newData, newDataLen);
                sm->recvIndex += newDataLen;
                consumed = newDataLen;
            } 
            else 
            {
                LOG(LOG_ERROR, "ADCP recv buffer overflow, state: %d", sm->state);
                // 缓冲区满时,尝试清理部分数据但保留重要状态
                if (sm->state >= ADCP_STATE_SEND_CONFIG1 && sm->state <= ADCP_STATE_WAIT_START_REC) 
                {
                    // 配置阶段,保留最近数据用于回码检测
                    int keepSize = 512;
                    if (sm->recvIndex > keepSize) 
                    {
                        memmove(sm->recvBuffer, sm->recvBuffer + sm->recvIndex - keepSize, keepSize);
                        sm->recvIndex = keepSize;
                        // 继续添加新数据
                        int addSize = (sizeof(sm->recvBuffer) - sm->recvIndex < newDataLen) ? 
                                     (sizeof(sm->recvBuffer) - sm->recvIndex) : newDataLen;
                        memcpy(sm->recvBuffer + sm->recvIndex, newData, addSize);
                        sm->recvIndex += addSize;
                        consumed = addSize;
                    }
                } 
                else 
                {
                    consumed = newDataLen; // 直接消耗掉,避免重复处理
                }
            }
        }
    }

    // 处理启动信号（优先级最高）
    if (sm->startSignal) 
    {
        LOG(LOG_DEBUG, "ADCP start signal received, force reset and start configuration");
        force_reset_adcp_state_machine();
        sm->startSignal = false;
        sm->state = ADCP_STATE_SEND_CONFIG1;
        sm->config1RetryCount = 0;
        DMA_5213_POWER_ON(RS232_COM);
        
        // 清空可能存在的旧数据,但保留最近的数据用于状态检测
        if (sm->recvIndex > 256) 
        {
            LOG(LOG_DEBUG, "Clearing old data, keeping recent %d bytes", 256);
            memmove(sm->recvBuffer, sm->recvBuffer + sm->recvIndex - 256, 256);
            sm->recvIndex = 256;
        }
    }
    
    // 检查各种回码（这些检查应该在所有状态下都进行）
    if (sm->recvIndex > 0) 
    {
        // 检查上电回码
        if (sm->recvIndex >= sizeof(ADCP_POWER_ON)-1) 
        {
            for (int i = 0; i <= sm->recvIndex - (sizeof(ADCP_POWER_ON)-1); i++) 
            {
                if (memcmp(sm->recvBuffer + i, ADCP_POWER_ON, sizeof(ADCP_POWER_ON)-1) == 0) 
                {
                    LOG(LOG_DEBUG, "ADCP Ready received");
                    consumed = i + sizeof(ADCP_POWER_ON)-1;
                    break;
                }
            }
        }
        
        // 检查配置1回码
        if (!sm->config1AckReceived && sm->recvIndex >= sizeof(ADCP_CONFIG_1_REC)-1) 
        {
            for (int i = 0; i <= sm->recvIndex - (sizeof(ADCP_CONFIG_1_REC)-1); i++) 
            {
                if (memcmp(sm->recvBuffer + i, ADCP_CONFIG_1_REC, sizeof(ADCP_CONFIG_1_REC)-1) == 0) 
                {
                    LOG(LOG_DEBUG, "ADCP config1 ack received");
                    consumed = i + sizeof(ADCP_CONFIG_1_REC)-1;
                    sm->config1AckReceived = true;
                    break;
                }
            }
        }
        
        // 检查配置2回码
        if (!sm->config2AckReceived && sm->recvIndex >= sizeof(ADCP_CONFIG_2_REC)-1) 
        {
            for (int i = 0; i <= sm->recvIndex - (sizeof(ADCP_CONFIG_2_REC)-1); i++) 
            {
                if (memcmp(sm->recvBuffer + i, ADCP_CONFIG_2_REC, sizeof(ADCP_CONFIG_2_REC)-1) == 0) 
                {
                    LOG(LOG_DEBUG, "ADCP config2 ack received");
                    consumed = i + sizeof(ADCP_CONFIG_2_REC)-1;
                    sm->config2AckReceived = true;
                    break;
                }
            }
        }
        
        // 检查开始回码
        if (!sm->startAckReceived && sm->recvIndex >= sizeof(ADCP_START_REC)-1) 
        {
            for (int i = 0; i <= sm->recvIndex - (sizeof(ADCP_START_REC)-1); i++) 
            {
                if (memcmp(sm->recvBuffer + i, ADCP_START_REC, sizeof(ADCP_START_REC)-1) == 0) 
                {
                    LOG(LOG_DEBUG, "ADCP start ack received");
                    consumed = i + sizeof(ADCP_START_REC)-1;
                    sm->startAckReceived = true;
                    break;
                }
            }
        }
    }
    //LOG(LOG_DEBUG,"sm->state = %d",sm->state);
    // 状态机主循环
    switch (sm->state) {
        case ADCP_STATE_IDLE:
        // 空闲状态,只处理设备就绪检测
        break;
        
    case ADCP_STATE_SEND_CONFIG1:
        if (send_Lingkuai_ADCP_CONFIG_1() == SUCCESS) 
        {
            LOG(LOG_DEBUG, "ADCP config1 sent, waiting for response");
            sm->state = ADCP_STATE_WAIT_CONFIG1_REC;
            sm->timerStart = currentTime;
        } 
        else 
        {
            LOG(LOG_ERROR, "Failed to send config1");
            sm->state = ADCP_STATE_ERROR;
        }
        break;
        
    case ADCP_STATE_WAIT_CONFIG1_REC:
            if (sm->config1AckReceived) 
            {
                LOG(LOG_DEBUG, "ADCP config1 ack confirmed");
                sm->config1AckReceived = false;
                sm->state = ADCP_STATE_SEND_CONFIG2;
                sm->config2RetryCount = 0;
            } 
            else if (currentTime - sm->timerStart > 1*1000) 
            {
                if (sm->config1RetryCount < ADCP_CONFIG_RETRY_COUNT) 
                {
                    sm->config1RetryCount++;
                    LOG(LOG_WARNING, "Config1 timeout, retry %d/%d", 
                        sm->config1RetryCount, ADCP_CONFIG_RETRY_COUNT);
                    sm->state = ADCP_STATE_SEND_CONFIG1;
                } 
                else 
                {
                    LOG(LOG_ERROR, "Config1 max retries reached");
                    sm->state = ADCP_STATE_ERROR;
                }
            }
            break;
            
        case ADCP_STATE_SEND_CONFIG2:
            if (send_Lingkuai_ADCP_CONFIG_2() == SUCCESS) 
            {
                LOG(LOG_DEBUG, "ADCP config2 sent, waiting for response");
                sm->state = ADCP_STATE_WAIT_CONFIG2_REC;
                sm->timerStart = currentTime;
            } 
            else 
            {
                LOG(LOG_ERROR, "Failed to send config2");
                sm->state = ADCP_STATE_ERROR;
            }
            break;
            
        case ADCP_STATE_WAIT_CONFIG2_REC:
            if (sm->config2AckReceived) 
            {
                LOG(LOG_DEBUG, "ADCP config2 ack confirmed");
                sm->config2AckReceived = false;
                sm->state = ADCP_STATE_SEND_START1;
            } 
            else if (currentTime - sm->timerStart > 3*1000) 
            {
                if (sm->config2RetryCount < ADCP_CONFIG_RETRY_COUNT) 
                {
                    sm->config2RetryCount++;
                    LOG(LOG_WARNING, "Config2 timeout, retry %d/%d", 
                        sm->config2RetryCount, ADCP_CONFIG_RETRY_COUNT);
                    sm->state = ADCP_STATE_SEND_CONFIG2;
                } 
                else 
                {
                    LOG(LOG_ERROR, "Config2 max retries reached");
                    sm->state = ADCP_STATE_ERROR;
                }
            }
            break;
            
        case ADCP_STATE_SEND_START1:
            if (send_Lingkuai_ADCP_Start_1() == SUCCESS) 
            {
                LOG(LOG_DEBUG, "ADCP start1 sent, waiting 60ms for start2");
                sm->state = ADCP_STATE_WAIT_START1_SENT;
                sm->timerStart = currentTime;
            } 
            else {
                LOG(LOG_ERROR, "Failed to send start1");
                sm->state = ADCP_STATE_ERROR;
            }
            break;
            
        case ADCP_STATE_WAIT_START1_SENT:
            if (currentTime - sm->timerStart >= 100) 
            {
                sm->state = ADCP_STATE_SEND_START2;
            }
            break;
            
        case ADCP_STATE_SEND_START2:
            if (send_Lingkuai_ADCP_Start_2() == SUCCESS) 
            {
                LOG(LOG_DEBUG, "ADCP start2 sent, waiting for start ack");
                sm->state = ADCP_STATE_WAIT_START_REC;
                sm->timerStart = currentTime;
            } 
            else 
            {
                LOG(LOG_ERROR, "Failed to send start2");
                sm->state = ADCP_STATE_ERROR;
            }
            break;
            
        case ADCP_STATE_WAIT_START_REC:
            if (sm->startAckReceived) 
            {
                LOG(LOG_DEBUG, "ADCP start ack confirmed, entering measuring state");
                sm->startAckReceived = false;
                sm->state = ADCP_STATE_MEASURING;
                sm->isMeasuring = true;
                sm->u64IntoMeasureStateTime = currentTime;
            } 
            else if (currentTime - sm->timerStart > 2* 1000) 
            {
                LOG(LOG_WARNING, "Start ack timeout, restarting configuration");
                sm->state = ADCP_STATE_SEND_CONFIG1;
                sm->config1RetryCount = 0;
            }
            break;
            
        case ADCP_STATE_MEASURING:
            // 测量状态,处理停止信号
            if (sm->stopSignal) 
            {
                LOG(LOG_DEBUG, "ADCP stop signal received in measuring state");
                sm->stopSignal = false;
                sm->state = ADCP_STATE_STOP_SEND_CONFIG1;
                sm->stopConfig1RetryCount = 0;
                sm->isMeasuring = false;
            }
            if( currentTime - sm->u64IntoMeasureStateTime > 5000)
            {
                if(sm->GetMeasureDataFlag == false && sm->RestartCount < 3)
                {
                    sm->state = ADCP_STATE_SEND_CONFIG1;
                    sm->RestartCount ++;
                }
                else if(sm->RestartCount > 3)
                {
                    LOG(LOG_ERROR, "ADCP restart max retries reached,into error State");
                    sm->state = ADCP_STATE_ERROR;
                    sm->RestartCount = 0;
                }

            }
            break;
            
        case ADCP_STATE_STOP_SEND_CONFIG1:
            if (send_Lingkuai_ADCP_CONFIG_1() == SUCCESS) 
            {
                LOG(LOG_DEBUG, "ADCP stop config1 sent, waiting for response");
                sm->state = ADCP_STATE_STOP_WAIT_CONFIG1_REC;
                sm->timerStart = currentTime;
            } 
            else 
            {
                LOG(LOG_ERROR, "Failed to send stop config1");
                sm->state = ADCP_STATE_ERROR;
            }
            break;
            
        case ADCP_STATE_STOP_WAIT_CONFIG1_REC:
            if (sm->config1AckReceived) 
            {
                LOG(LOG_DEBUG, "ADCP stop config1 ack confirmed");
                sm->config1AckReceived = false;
                sm->state = ADCP_STATE_STOP_SEND_CONFIG2;
                sm->stopConfig2RetryCount = 0;
            } 
            else if (currentTime - sm->timerStart > 1000) 
            {
                if (sm->stopConfig1RetryCount < ADCP_CONFIG_RETRY_COUNT) 
                {
                    sm->stopConfig1RetryCount++;
                    LOG(LOG_WARNING, "Stop config1 timeout, retry %d/%d", 
                        sm->stopConfig1RetryCount, ADCP_CONFIG_RETRY_COUNT);
                    sm->state = ADCP_STATE_STOP_SEND_CONFIG1;
                } 
                else 
                {
                    LOG(LOG_ERROR, "Stop config1 max retries reached");
                    sm->state = ADCP_STATE_ERROR;
                }
            }
            break;
            
        case ADCP_STATE_STOP_SEND_CONFIG2:
            if (send_Lingkuai_ADCP_CONFIG_2() == SUCCESS) 
            {
                LOG(LOG_DEBUG, "ADCP stop config2 sent, waiting for response");
                sm->state = ADCP_STATE_STOP_WAIT_CONFIG2_REC;
                sm->timerStart = currentTime;
            } 
            else 
            {
                LOG(LOG_ERROR, "Failed to send stop config2");
                sm->state = ADCP_STATE_ERROR;
            }
            break;
            
        case ADCP_STATE_STOP_WAIT_CONFIG2_REC:
            if (sm->config2AckReceived) 
            {
                LOG(LOG_DEBUG, "ADCP stop config2 ack confirmed, entering idle state");
                sm->config2AckReceived = false;
                sm->state = ADCP_STATE_STOP_END;
            } 
            else if (currentTime - sm->timerStart > 1000) 
            {
                if (sm->stopConfig2RetryCount < ADCP_CONFIG_RETRY_COUNT) 
                {
                    sm->stopConfig2RetryCount++;
                    LOG(LOG_WARNING, "Stop config2 timeout, retry %d/%d", 
                        sm->stopConfig2RetryCount, ADCP_CONFIG_RETRY_COUNT);
                    sm->state = ADCP_STATE_STOP_SEND_CONFIG2;
                } 
                else {
                    LOG(LOG_ERROR, "Stop config2 max retries reached");
                    sm->state = ADCP_STATE_ERROR;
                }
            }
            break;
            
        case ADCP_STATE_STOP_END:
            DMA_5213_POWER_OFF(RS232_COM); // 关闭ADCP电源
            sm->state = ADCP_STATE_IDLE;
            LOG(LOG_DEBUG, "ADCP stopped and powered off");
            break;
            
        case ADCP_STATE_ERROR:
            LOG(LOG_ERROR, "ADCP in error state, resetting");
            reset_adcp_state_machine();
            break;
    }

     // 从缓冲区移除已处理的数据
     if (consumed > 0) {
        int remaining = sm->recvIndex - consumed;
        if (remaining > 0) {
            memmove(sm->recvBuffer, sm->recvBuffer + consumed, remaining);
        }
        sm->recvIndex = remaining;
    }
    
    return consumed;
}




// 辅助函数：检查接收数据是否匹配预期
bool checkRecvData(uint8_t* recvData, int recvLen, const uint8_t* expectedData, int expectedLen) 
{
    if (recvLen < expectedLen) return false;
    return (memcmp(recvData, expectedData, expectedLen) == 0);
}

// 辅助函数：小端字节序转换
uint16_t le_to_uint16(const uint8_t* data) {
    return (data[1] << 8) | data[0];
}

int16_t le_to_int16(const uint8_t* data) {
    return (int16_t)le_to_uint16(data);
}

// 修改：水跟踪数据解析函数
int parse_water_track(const uint8_t* data, int length, ADCP_Data* result) 
{
    if (length < 94) 
    {
        LOG(LOG_ERROR, "Insufficient data for water track parsing");
        return 0;
    }
    
    // 清理之前的分层数据
    if (result->layer_velocities != NULL) 
    {
        free(result->layer_velocities);
        result->layer_velocities = NULL;
    }
    
    int index = 0;
    
    // 1. 头码 (8字节)
    memcpy(result->head, data, 8);
    index += 8;
    
    // 2. 呯集合计数 (2字节)
    result->ping_count = le_to_uint16(data + index);
    index += 2;
    
    // 3. 时间戳 (4字节) - 跳过
    index += 4;
    
    // 4. 水温 (2字节) 转换公式: raw/10.0
    result->water_temp = le_to_uint16(data + index) / 10.0f;
    index += 2;
    
    // 5. 供电电压 (2字节) 转换公式: raw/10.0
    result->voltage = le_to_uint16(data + index) / 10.0f;
    index += 2;
    
    // 6. 水跟踪呯数 (2字节)
    result->water_pings = le_to_uint16(data + index);
    index += 2;
    
    // 7. 未知字段1 (20字节) - 跳过
    index += 20;
    
    // 8. 水跟踪单元长度 (2字节)
    result->cell_length = le_to_uint16(data + index);
    index += 2;
    
    // 9. 未知字段2 (16字节) - 跳过
    index += 16;
    
    // 10. 入水深度 (2字节)
    result->depth = le_to_uint16(data + index);
    index += 2;
    
    // 11. 传感器盲区 (2字节)
    result->blind_zone = le_to_uint16(data + index);
    index += 2;
    
    // 12. 未知字段3 (12字节) - 跳过
    index += 10;
    
    // 13. 未知字段4 (16字节) - 跳过
    index += 16;
    
    // 14. 流速标示 (2字节)
    memcpy(result->flow_flag, data + index, 2);
    index += 2;
    
    // 15. 流速数据长度 (2字节)
    result->flow_data_len = le_to_uint16(data + index);
    LOG(LOG_DEBUG, "Flow data length: %d bytes", result->flow_data_len);
    index += 2;
    
    // 检查数据长度是否足够
    if (result->flow_data_len * 2 + index > length) 
    {
        LOG(LOG_ERROR, "Insufficient data for flow data, needed: %d, available: %d", result->flow_data_len * 2, length - index);
        return 0;
    }
    
    // 16. 流速数据
    // 每层3个流速数据(东、北、上),每个数据2字节
    result->flow_layer_count = result->flow_data_len * 2 / 6; // 6字节/层
    result->flow_data = (uint8_t*)(data + index);
    index += result->flow_data_len * 2;
    
    // 17. 未知字段 - 检查特定标志
    if (index + sizeof(ADCP_WATER_TRACK_UNKNOWN_FLAG) <= length && 
        memcmp(data + index, ADCP_WATER_TRACK_UNKNOWN_FLAG, sizeof(ADCP_WATER_TRACK_UNKNOWN_FLAG)) == 0) {
        index += 46;
    }
    
    // 18. CRC (2字节)
    result->crc = le_to_uint16(data + index);
    LOG(LOG_DEBUG, "CRC: %04x", result->crc);
    index += 2;
    
    // 19. 结束标志 (2字节)
    if (index + 2 > length || data[index] != 0x0D || data[index+1] != 0x0A) {
        LOG(LOG_ERROR, "water track Invalid end of data");
        return 0;
    }
    index += 2;
    
    LOG(LOG_DEBUG, "Parsed %d bytes of water track data, layers: %d", index, result->flow_layer_count);
    return index;
}





// 新增：解析老格式底跟踪数据
static int parse_old_bottom_track(const uint8_t* data, int length, ADCP_Data* result) {
    int index = 10; // 已经解析了头码和数据长度
    
    if (length < 70) 
    {
        return 0;
    }
    
    // 3. 呯集合计数 (2字节)
    result->ping_count = le_to_uint16(data + index);
    index += 2;
    
    // 4. 时间戳 (4字节) - 跳过
    index += 4;
    
    // 5. CRC传输情况 (2字节)
    index += 2;
    
    // 6. 4个方向传感器测量水深有效值 (8字节)
    index += 8;
    float tempdepth = 0;
    // 7. 4个方向传感器测量水深值 (8字节)
    for (int i = 0; i < 4; i++) 
    {
        result->bottom_depth[i] = le_to_uint16(data + index);
        index += 2;
        tempdepth += result->bottom_depth[i];   
    }
    
    g_fAvg_Depth = tempdepth / 400.0f;
    // 8. 4个方向的底跟踪速度 (8字节) - 跳过
    index += 8;
    
    // 9. 未知字段 (12字节) - 跳过
    index += 12;
    
    // 10. 底跟踪呯数 (2字节)
    index += 2;
    
    // 11. 供电电压 (2字节)
    result->voltage = le_to_uint16(data + index) / 10.0f;
    index += 2;
    
    // 12. 未知字段 (8字节) - 跳过
    index += 8;
    
    // 13. 仪器坐标系底跟踪速度 (8字节)
    for (int i = 0; i < 3; i++) 
    {
        result->instrument_velocity[i] = le_to_int16(data + index);
        index += 2;
    }
    index += 2; // 跳过状态字节
    
    // 14. 地球坐标系底跟踪速度 (8字节)
    for (int i = 0; i < 3; i++) 
    {
        result->earth_velocity[i] = le_to_int16(data + index);
        index += 2;
    }
    index += 2; // 跳过状态字节
    
    // 15. RPH值 (6字节)
    for (int i = 0; i < 3; i++) 
    {
        result->avg_rph[i] = le_to_int16(data + index);
        index += 2;
    }
    
    // 16. 未知字段 (2字节) - 跳过
    index += 2;
    
    // 17. 水深值 (2字节)
    index += 2;
    
    // 18. 水温 (2字节)
    result->water_temp = le_to_uint16(data + index) / 10.0f;
    index += 2;
    
    // 查找CRC和结束标志
    while (index + 4 < length) 
    {
        if (data[index] == 0x0D && data[index+1] == 0x0A) 
        {
            // 找到结束标记,CRC在前面2字节
            if (index >= 2) 
            {
                result->crc = le_to_uint16(data + index - 2);
            }
            index += 2;
            break;
        }
        index++;
    }
    
    // 解析时间字符串
    if (index + 24 <= length) 
    {
        parse_ascii_timestamp(data + index, 24, result);
        index += 24;
    }
    
    // 更新全局底跟踪数据
    memcpy(&g_lastBottomTrack, result, sizeof(ADCP_Data));
    g_hasBottomTrackData = true;
    
    LOG(LOG_DEBUG, "Old format bottom track - Instrument: [%d, %d, %d], Earth: [%d, %d, %d], RPH: [%d, %d, %d],ava_detph: [%04.f]", 
        result->instrument_velocity[0], result->instrument_velocity[1], result->instrument_velocity[2],
        result->earth_velocity[0], result->earth_velocity[1], result->earth_velocity[2],
        result->avg_rph[0], result->avg_rph[1], result->avg_rph[2], g_fAvg_Depth);
    
    return index;
}

// 新增：解析新格式底跟踪数据
static int parse_new_bottom_track(const uint8_t* data, int length, ADCP_Data* result) {
    int index = 10; // 已经解析了头码和数据长度
    
    if (length < 35) 
    {
        return 0;
    }
    
    // 3. 呯集合计数 (2字节)
    result->ping_count = le_to_uint16(data + index);
    index += 2;
    
    // 4. 电压 (2字节)
    result->voltage = le_to_uint16(data + index) / 10.0f;
    index += 2;
    
    // 5. 温度 (2字节) 转换公式: (raw - 2730)/10.0
    uint16_t temp_raw = le_to_uint16(data + index);
    result->water_temp = (temp_raw - 2730) / 10.0f;
    index += 2;
    
    // 6. 底跟踪状态 (2字节)
    uint16_t status = le_to_uint16(data + index);
    result->track_status = status & 0xFF; // 低8位为状态
    index += 2;
    
    // 7. 错误代码 (2字节)
    result->error_code = le_to_uint16(data + index);
    index += 2;
    
    // 8. 水深 (4个2字节值)
    float temp_depth = 0;
    for (int i = 0; i < 4; i++) 
    {
        result->bottom_depth[i] = le_to_uint16(data + index);
        index += 2;
        temp_depth += result->bottom_depth[i];
    }

    g_fAvg_Depth = temp_depth / 400.0f;
    
    // 9. 底跟踪速度 (3个2字节值) - 这是仪器坐标系的速度
    for (int i = 0; i < 3; i++) 
    {
        result->instrument_velocity[i] = le_to_int16(data + index);
        index += 2;
    }
    
    // 10. 平均RPH (3个2字节值)
    for (int i = 0; i < 3; i++) 
    {
        result->avg_rph[i] = le_to_int16(data + index);
        index += 2;
    }
    
    // 11. 辅助信息 (40字节) - 跳过
    index += 40;
    
    // 12. CRC (2字节)
    result->crc = le_to_uint16(data + index);
    index += 2;
    
    // 13. 结束标志 (2字节)
    if (index + 2 > length || data[index] != 0x0D || data[index+1] != 0x0A) {
        LOG(LOG_ERROR, "Invalid end of data in new format");
        return 0;
    }
    index += 2;
    
    // 对于新格式,我们需要将仪器坐标系速度转换到地球坐标系
    float earth_vel[3] = {0};
    instrument_to_earth_coordinate(result->instrument_velocity, result->avg_rph, earth_vel);
    
    // 将地球坐标系速度存储回结果（转换为毫米/秒）
    for (int i = 0; i < 3; i++) 
    {
        result->earth_velocity[i] = (int16_t)(earth_vel[i] * 1000.0f);
    }
    
    // 更新全局底跟踪数据
    memcpy(&g_lastBottomTrack, result, sizeof(ADCP_Data));
    g_hasBottomTrackData = true;
    
    LOG(LOG_DEBUG, "New format bottom track - Instrument: [%d, %d, %d], Earth: [%d, %d, %d], RPH: [%d, %d, %d],Avage Depth: %f", 
        result->instrument_velocity[0], result->instrument_velocity[1], result->instrument_velocity[2],
        result->earth_velocity[0], result->earth_velocity[1], result->earth_velocity[2],
        result->avg_rph[0], result->avg_rph[1], result->avg_rph[2],g_fAvg_Depth);
    //LOG(LOG_DEBUG,"Avage Depth: %f",g_fAvg_Depth);
    return index;
}


// 修改：底跟踪数据解析函数,支持新旧两种格式
int parse_bottom_track(const uint8_t* data, int length, ADCP_Data* result) {
    if (length < 10) {
        return 0; // 最小长度检查
    }
    
    int index = 0;
    
    // 1. 头码 (8字节)
    memcpy(result->head, data, 8);
    index += 8;
    
    // 2. 底跟踪数据长度 (2字节) - 用于区分新旧格式
    result->bottom_data_length = le_to_uint16(data + index);
    LOG(LOG_DEBUG, "Bottom track data length: 0x%04X", result->bottom_data_length);
    index += 2;
    
    // 根据数据长度判断格式
    if (result->bottom_data_length == 0x43) 
    {
        // 老格式底跟踪数据
        return parse_old_bottom_track(data, length, result);
    } 
    else if (result->bottom_data_length == 0x23) 
    {
        // 新格式底跟踪数据
        return parse_new_bottom_track(data, length, result);
    } 
    else 
    {
        LOG(LOG_ERROR, "Unknown bottom track format, length: 0x%04X", result->bottom_data_length);
        return 0;
    }
}










// 修改：专门处理测量数据的函数
static void process_measurement_data(KFIFO_ID pData) {
    uint8_t tempbuff[8192];
    uint32_t u32fifolen = kfifo_len(pData);
    LOG(LOG_DEBUG, "process_measurement_data: %d bytes", u32fifolen);   
    
    // 查找数据类型
    uint8_t datatype = Find_adcp_data_type(pData, ADCP_WATER_TRACK_HEAD_FLAG, ADCP_BOTTOM_TRACK_HEAD_FLAG);
    if(datatype != 0)
    {
        g_adcpSM.GetMeasureDataFlag = true;
    }
    int ProcDataLen = 0;
    uint32_t Check_len = u32fifolen > sizeof(tempbuff) ? sizeof(tempbuff) : u32fifolen;
    switch(datatype) {
        case PARSE_WATER_TRACK: 
            kfifo_preview(pData, tempbuff, Check_len);
            ProcDataLen = parse_water_track(tempbuff, Check_len, &g_stWater_track_result);
            if (ProcDataLen > 0) 
            {
                if (ProcDataLen > (int)sizeof(tempbuff)) ProcDataLen = (int)sizeof(tempbuff);
                
                kfifo_get(pData, tempbuff, ProcDataLen);
                
                // 计算分层流速和平均流速
                if (g_hasBottomTrackData) {
                    // 使用最新的底跟踪数据计算分层流速
                    calculate_layer_velocities(&g_stWater_track_result, &g_lastBottomTrack);
                    
                    // 计算平均流速
                    LayerVelocity avg_velocity = calculate_average_velocity(&g_stWater_track_result);
                    
                    // 计算平均水深
                    float avang_sum = 0;
                    for(int i = 0; i < 4; i++) {
                        avang_sum += (float)g_lastBottomTrack.bottom_depth[i];
                    }
                    
                    // 存储走航ADCP数据
                    VE_ADCPResult stResult;
                    stResult.fAbsoluteSpeed = avg_velocity.speed_magnitude;
                    stResult.fAvageDepth = g_fAvg_Depth;
                    stResult.u64GetDataTime = getCurrentTimeMs();
                    HEX_DATETIME stDateTime;
                    get_hex_time(&stDateTime);
                    AddVEADCPMeasurement(&stResult, &stDateTime);
                    
                    LOG(LOG_DEBUG, "Water track processed - Layers: %d, Avg Speed: %.3f m/s, Avg Depth: %.2f m", g_stWater_track_result.flow_layer_count, avg_velocity.speed_magnitude, g_fAvg_Depth);
                } 
                else {
                    LOG(LOG_WARNING, "No bottom track data available for absolute velocity calculation");
                }
            }
            break;
            
        case PARSE_BOTTOM_TRACK:
            kfifo_preview(pData, tempbuff, Check_len);
            ProcDataLen = parse_bottom_track(tempbuff, u32fifolen, &g_stBottom_track_result);
            if (ProcDataLen > 0) 
            {
                ProcDataLen  = ProcDataLen > sizeof(tempbuff) ? sizeof(tempbuff) : ProcDataLen;
                kfifo_get(pData, tempbuff, ProcDataLen);
                LOG(LOG_DEBUG, "Bottom track data parsed, format: %s", 
                    g_stBottom_track_result.bottom_data_length == 0x43 ? "OLD" : "NEW");
            }
            break;
            
        default:
            break;
    }
    
    // 更新剩余长度
    u32fifolen = kfifo_len(pData);
}


// ADCP数据接收处理函数
int lingkuai_adcp_recData_Proc(KFIFO_ID pData) 
{
    uint8_t tempbuff[8192];
    uint32_t u32fifolen = kfifo_len(pData);
    
    if(u32fifolen > MAX_FIFO_LEN) 
    {
        LOG(LOG_WARNING, "ADCP FIFO overflow, clearing");
        kfifo_clear(pData); 
        return ERROR;
    }

    if(u32fifolen > 0) 
    {
        // 步骤1: 处理状态机相关的数据
        int maxStateMachineData = 0;
        
        if (g_adcpSM.state == ADCP_STATE_IDLE && !g_adcpSM.startSignal) 
        {
            maxStateMachineData = 128;
        } 
        else if (g_adcpSM.state >= ADCP_STATE_SEND_CONFIG1 && g_adcpSM.state <= ADCP_STATE_WAIT_START_REC) 
        {
            maxStateMachineData = 512;
        } 
        else 
        {
            maxStateMachineData = 256;
        }
        
        int chunkSize = (u32fifolen > maxStateMachineData) ? maxStateMachineData : u32fifolen;
        
        kfifo_preview(pData, tempbuff, chunkSize);
        
        // 交给状态机处理
        int consumed = ADCP_StateMachine_Process(tempbuff, chunkSize);
        
        if(consumed > 0) 
        {
            int getSize = (consumed > u32fifolen) ? u32fifolen : consumed; 
            kfifo_get(pData, tempbuff, getSize);
        }
        
        // 步骤2: 处理测量数据（仅在测量状态处理）
        u32fifolen = kfifo_len(pData);
        if (u32fifolen > 0 && g_adcpSM.state == ADCP_STATE_MEASURING) 
        {
            LOG(LOG_DEBUG, "Processing measurement data: %d bytes", u32fifolen);
            process_measurement_data(pData);
        } 
        else if (u32fifolen > 0) 
        {
            // 非测量状态但有数据,根据状态决定是否保留
            if (g_adcpSM.state == ADCP_STATE_IDLE && !g_adcpSM.startSignal) 
            {
                if (u32fifolen > 1024) 
                {
                    LOG(LOG_DEBUG, "Clearing excess idle data: %d bytes", u32fifolen);
                    kfifo_clear(pData);
                }
            }
        }
    }
    
    return SUCCESS;
}




// 查找ADCP数据类型
uint8_t Find_adcp_data_type(KFIFO_ID pData, const uint8_t* pWater_trak_head, const uint8_t* pBottom_track_head) 
{
    uint8_t datatype = 0;
    uint8_t tempbuff[128];
    
    while (kfifo_len(pData) >= sizeof(ADCP_WATER_TRACK_HEAD_FLAG)) 
    {
        kfifo_preview(pData, tempbuff, sizeof(ADCP_WATER_TRACK_HEAD_FLAG)); 
        if (checkRecvData(tempbuff, sizeof(ADCP_WATER_TRACK_HEAD_FLAG), ADCP_WATER_TRACK_HEAD_FLAG, sizeof(ADCP_WATER_TRACK_HEAD_FLAG))) 
        {
            datatype = PARSE_WATER_TRACK;
            break;
        } 
        else if (checkRecvData(tempbuff, sizeof(ADCP_BOTTOM_TRACK_HEAD_FLAG), ADCP_BOTTOM_TRACK_HEAD_FLAG, sizeof(ADCP_BOTTOM_TRACK_HEAD_FLAG))) 
        {
            datatype = PARSE_BOTTOM_TRACK;
            break;
        } 
        else 
        {
            kfifo_get(pData, tempbuff, 1); 
        }
    }
    return datatype;
}



