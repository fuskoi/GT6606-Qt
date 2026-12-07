#include "UM982.h"
#include "Common.h"
#include "RDI_ADCP.h"
#include <time.h>
#include <sys/time.h>
#include "log.h"
#include "Encoder.h"

uint8_t g_LocationType = 0;      // 定位方式
uint8_t g_BasePotinType = 0;        // 基点类型
double g_baselatitude = 0;           // 基点纬度
double g_baselongtitude = 0;         // 基点经度
float g_basealtitude = 0;           // 基点高度

// 静态数据管理器实例
static UM982_DATA_MANAGER g_data_manager = {
    .nmea_mutex = PTHREAD_MUTEX_INITIALIZER,
    .base_mutex = PTHREAD_MUTEX_INITIALIZER,
    .buffer_index = 0,
    .buffer_filled = 0,
    .last_gga_time = 0,
    .nmea_data.fix_status = FIX_STATUS_NONE,
    .position_fault = POSITION_NORMAL,
    .displacement_callback = NULL,
    .last_latitude = 0.0,
    .last_longitude = 0.0,
    .last_calc_time = 0,
    .cumulative_distance = 0.0,
    .base_point_type = 0,
    // ===== 新增初始化 =====
    .jump_detected_flag = 0,
    .candidate_count = 0,
    .candidate_displacements_sum = 0.0f
};


// 初始化模块
void um982_init(void) {
    UM982_DATA_MANAGER *manager = &g_data_manager;  // 获取指针方便操作
    
    // 初始化互斥锁
    pthread_mutex_init(&manager->nmea_mutex, NULL);
    pthread_mutex_init(&manager->base_mutex, NULL);
    
    // 初始化数据
    memset(&manager->nmea_data, 0, sizeof(NMEA_DATA));
    memset(&manager->base_point, 0, sizeof(BASE_POINT_DATA));
    
    // ===== 新增：初始化跳变检测状态机字段 =====
    manager->jump_detected_flag = 0;
    manager->candidate_count = 0;
    manager->candidate_displacements_sum = 0.0f;
    memset(manager->candidate_displacements, 0, sizeof(manager->candidate_displacements));
    
    // 从全局变量同步基准点类型
    manager->base_point_type = g_BasePotinType;
    // 初始化跳点检测字段
    manager->last_total_displacement = 0.0f;
    LOG(LOG_DEBUG,"UM982 init Complete,base point type : %d\n", manager->base_point_type);
}


// 从全局变量初始化基准点
void um982_init_base_point(void) 
{
    UM982_DATA_MANAGER *manager = &g_data_manager;
    
    pthread_mutex_lock(&manager->base_mutex);
    
    // 更新基准点类型
    manager->base_point_type = g_BasePotinType;
    
    if (manager->base_point_type == BASE_POINT_FROM_CONFIG) 
    {
        // 从全局变量设置基准点
        if (g_baselatitude != 0.0 && g_baselongtitude != 0.0) 
        {
            manager->base_point.latitude = g_baselatitude;
            manager->base_point.longitude = g_baselongtitude;
            manager->base_point.altitude = g_basealtitude;
            manager->base_point.type = BASE_POINT_FROM_CONFIG;
            manager->base_point.is_valid = 1;
            manager->base_point.setup_time = time(NULL);
            strcpy(manager->base_point.source, "Config_file");
            
            LOG(LOG_DEBUG,"base point has lunch from configfile: latitude=%.6f, longtitude=%.6f, altitude=%.2f",
                                    g_baselatitude, g_baselongtitude, g_basealtitude);
        } 
        else 
        {
            LOG(LOG_ERROR,"base point data error from config file");
            manager->base_point.is_valid = 0;
        }
    } 
    else if (manager->base_point_type == BASE_POINT_FROM_DEVICE) 
    {
        // 开始从设备采集
        LOG(LOG_DEBUG,"collecting base point data ,wait 1 minutes...");
        
        // 重置缓冲区
        manager->buffer_index = 0;
        manager->buffer_filled = 0;
        
        // 基准点暂时无效,等待采集完成
        manager->base_point.is_valid = 0;
        manager->base_point.type = BASE_POINT_FROM_DEVICE;
        manager->base_point.setup_time = 0;
        strcpy(manager->base_point.source, "device collecting)");
    } 
    else 
    {
        LOG(LOG_ERROR,"unknown base point type: %d", manager->base_point_type);
        manager->base_point.is_valid = 0;
    }
    
    pthread_mutex_unlock(&manager->base_mutex);
}



// 度分转十进制度 (4807.038 -> 48.1173)
static double parse_degmin(const char *degmin) 
{
    if (!degmin || strlen(degmin) < 4) return 0.0;

    char *dot = strchr(degmin, '.');
    if (!dot) return 0.0;

    int int_part_len = dot - degmin; // 小数点前的数字个数
    int deg;
    double min;

    if (int_part_len == 5) 
    { // 经度：三位度 + 两位分
        char deg_str[4] = {0};
        strncpy(deg_str, degmin, 3);
        deg = atoi(deg_str);
        min = atof(degmin + 3);
    } 
    else if (int_part_len == 4) 
    { // 纬度：两位度 + 两位分
        char deg_str[3] = {0};
        strncpy(deg_str, degmin, 2);
        deg = atoi(deg_str);
        min = atof(degmin + 2);
    } 
    else 
    {
        LOG(LOG_ERROR,"invalid degree format: %s", degmin);
        return 0.0;
    }

    return deg + min / 60.0;
}

// 椭球参数（WGS84）
#define WGS84_A 6378137.0
#define WGS84_B 6356752.3142
#define WGS84_E2 (1.0 - (WGS84_B*WGS84_B)/(WGS84_A*WGS84_A))        // 第一偏心率平方
#define WGS84_E12 (WGS84_E2/(1.0 - WGS84_E2))            // 第二偏心率平方

// 中央子午线经度（度）
#define CENTRAL_MERIDIAN 111.0
#define ZONE 37                         // 3度带带号

/**
 * @brief 高斯投影正算：WGS84经纬度 → 高斯平面坐标（含带号和500km）
 * @param lat 纬度（度）
 * @param lon 经度（度）
 * @param x   北向坐标（米）
 * @param y   东向坐标（米,含带号+500km）
 */
static void wgs84_to_gauss(double lat, double lon, double *x, double *y) {
    double B = lat * M_PI / 180.0;          // 纬度弧度
    double L = lon * M_PI / 180.0;          // 经度弧度
    double L0 = CENTRAL_MERIDIAN * M_PI / 180.0;
    double l = L - L0;                       // 经差弧度

    double sinB = sin(B);
    double cosB = cos(B);
    double tanB = tan(B);
    double t = tanB;
    double N = WGS84_A / sqrt(1 - WGS84_E2 * sinB * sinB);
    double eta2 = WGS84_E12 * cosB * cosB;

    // 子午线弧长系数（展开至e^8）
    double e2 = WGS84_E2;
    double e4 = e2 * e2;
    double e6 = e4 * e2;
    double e8 = e6 * e2;

    double A0 = 1.0 + 3.0/4.0*e2 + 45.0/64.0*e4 + 175.0/256.0*e6 + 11025.0/16384.0*e8;
    double A2 = 3.0/4.0*e2 + 15.0/16.0*e4 + 525.0/512.0*e6 + 2205.0/2048.0*e8;
    double A4 = 15.0/64.0*e4 + 105.0/256.0*e6 + 2205.0/4096.0*e8;
    double A6 = 35.0/512.0*e6 + 315.0/2048.0*e8;
    double A8 = 315.0/16384.0*e8;

    // 子午线弧长 X
    double X = WGS84_A * (1 - e2) * (A0 * B
                - A2 * sin(2*B) / 2.0
                + A4 * sin(4*B) / 4.0
                - A6 * sin(6*B) / 6.0
                + A8 * sin(8*B) / 8.0);

    // 计算 x, y（高斯投影正算,保留至 l^5 项）
    double l2 = l * l;
    double l3 = l2 * l;
    double l4 = l3 * l;
    double l5 = l4 * l;

    double x_ = X
                + N * sinB * cosB * l2 / 2.0
                + N * sinB * cosB * cosB * cosB * (5.0 - t*t + 9.0*eta2 + 4.0*eta2*eta2) * l4 / 24.0;

    double y_ = N * cosB * l
                + N * cosB * cosB * cosB * (1.0 - t*t + eta2) * l3 / 6.0
                + N * cosB * cosB * cosB * cosB * cosB * (5.0 - 18.0*t*t + t*t*t*t + 14.0*eta2 - 58.0*eta2*t*t) * l5 / 120.0;

    // 东向坐标加500km和带号
    *x = x_;
    *y = y_ + 500000.0 + ZONE * 1000000.0;

}

/**
 * @brief 使用高斯平面坐标计算北向和东向位移（替换原有函数）
 */
static void calculate_displacement_internal(double current_lat, double current_lon,
                                            double base_lat, double base_lon,
                                            double *north, double *east) {
    double base_x, base_y, curr_x, curr_y;

    // 将基准点和当前点转换为高斯平面坐标
    wgs84_to_gauss(base_lat, base_lon, &base_x, &base_y);
    wgs84_to_gauss(current_lat, current_lon, &curr_x, &curr_y);

    // 计算坐标差（北向和东向位移,单位米）
    *north = (double)(curr_x - base_x);
    *east  = (double)(curr_y - base_y);
}

// 计算两点间的方位角
static float calculate_azimuth(double lat1, double lon1, double lat2, double lon2) 
{
    // 转换为弧度
    double lat1_rad = lat1 * M_PI / 180.0;
    double lon1_rad = lon1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double lon2_rad = lon2 * M_PI / 180.0;
    
    double dLon = lon2_rad - lon1_rad;
    
    double y = sin(dLon) * cos(lat2_rad);
    double x = cos(lat1_rad) * sin(lat2_rad) - sin(lat1_rad) * cos(lat2_rad) * cos(dLon);
    
    double azimuth_rad = atan2(y, x);
    double azimuth_deg = azimuth_rad * 180.0 / M_PI;
    
    // 转换为0-360度范围
    if (azimuth_deg < 0) {
        azimuth_deg += 360.0;
    }
    
    return (float)azimuth_deg;
}


// 解析GGA语句（内部使用,不直接加锁）
static int parse_gga_internal(const char *nmea_str, NMEA_DATA *data, UM982_DATA_MANAGER *manager) 
{
    if (strncmp(nmea_str, "$GNGGA", 6) != 0 && strncmp(nmea_str, "$GPGGA", 6) != 0) 
    {
        return -1; // 非GGA语句
    }
    
    char buffer[256];
    strcpy(buffer, nmea_str);
    
    char *token = strtok(buffer, ",");          // 解析GGA语句,按照逗号分隔
    int field_idx = 0;
    
    while (token != NULL && field_idx < 15) 
    {
        switch (field_idx) 
        {
            case 1: // UTC时间
                if (strlen(token) >= 6) 
                {
                    data->utc_hour = (token[0] - '0') * 10 + (token[1] - '0');
                    data->utc_min  = (token[2] - '0') * 10 + (token[3] - '0');
                    data->utc_sec  = (token[4] - '0') * 10 + (token[5] - '0');
                }
                break;
                
            case 2: // 纬度
                if (token && strlen(token) >= 4) {
                    data->latitude = parse_degmin(token);
                } else {
                    LOG(LOG_DEBUG, "Invalid latitude field");
                    return -1;
                }
                break;
            case 3: // 纬度半球
                if (token && (token[0] == 'N' || token[0] == 'S')) {
                    if (token[0] == 'S') data->latitude *= -1;
                } else {
                    LOG(LOG_DEBUG, "Invalid latitude hemisphere");
                    return -1;
                }
                break;
            case 4: // 经度
                if (token && strlen(token) >= 5) { // 经度至少5位数字（含小数点前5位）
                    data->longitude = parse_degmin(token);
                } else {
                    LOG(LOG_DEBUG, "Invalid longitude field");
                    return -1;
                }
                break;
            case 5: // 经度半球
                if (token && (token[0] == 'E' || token[0] == 'W')) {
                    if (token[0] == 'W') data->longitude *= -1;
                } else {
                    LOG(LOG_DEBUG, "Invalid longitude hemisphere");
                    return -1;
                }
                break;
                
            case 6: // 定位状态
                // 修改定位状态映射关系
                switch(atoi(token)) 
                {
                    case 0: data->fix_status = 0; break;  // 未定位
                    case 1: data->fix_status = 1; break;  // 单点定位
                    case 2: data->fix_status = 2; break;  // 差分定位
                    case 4: data->fix_status = 4; break;  // RTK固定解
                    case 5: data->fix_status = 5; break;  // RTK浮点解
                    default: data->fix_status = 0; break;
                }
                break;
                
            case 7: // 卫星数
                data->satellites = atoi(token);
                break;
                
            case 8: // HDOP
                data->hdop = atof(token);
                break;
                
            case 9: // 海拔高度
                data->altitude = atof(token);
                break;
                
            case 11: // 大地水准面差距
                data->geoid_sep = atof(token);
                break;
        }
        token = strtok(NULL, ",");
        field_idx++;
    }
    
    data->has_gga = 1;
    data->last_update_time = time(NULL); // 更新最后接收时间
    
    // 更新最后GGA接收时间
    manager->last_gga_time = time(NULL);

    //LOG(LOG_DEBUG,"gga data received,fix_status: %d,longitude : %08f,latitude : %08f",data->fix_status,data->longitude,data->latitude);
    return 0;
}

// 解析VTG语句（内部使用,不直接加锁）
static int parse_vtg_internal(const char *nmea_str, NMEA_DATA *data) 
{
    if (strncmp(nmea_str, "$GNVTG", 6) != 0 && strncmp(nmea_str, "$GPVTG", 6) != 0) 
    {
        return -1; // 非VTG语句
    }
    
    char buffer[256];
    strcpy(buffer, nmea_str);
    
    char *token = strtok(buffer, ",");
    int field_idx = 0;
    
    while (token != NULL && field_idx < 10) 
    {
        switch (field_idx) 
        {
            case 1:  // 真北航迹角
                data->track_true = atof(token);
                break;
            case 3:  // 磁北航迹角
                data->track_magnetic = atof(token);
                break;
            case 5:  // 速度 (节)
                data->speed_knots = atof(token);
                break;
            case 7:  // 速度 (km/h)
                data->speed_kmh = atof(token);
                data->speed_mps = data->speed_kmh / 3.6; // 转 m/s
                break;
            case 9:  // 模式指示符
                data->mode = token[0];
                break;
        }
        token = strtok(NULL, ",");
        field_idx++;
    }
    
    data->has_vtg = 1;
    return 0;
}

// 计算两点间距离（Haversine公式）(未使用)
float calculate_distance(float lat1, float lon1, float lat2, float lon2) 
{
    // 转换为弧度
    double lat1_rad = lat1 * M_PI / 180.0;
    double lon1_rad = lon1 * M_PI / 180.0;
    double lat2_rad = lat2 * M_PI / 180.0;
    double lon2_rad = lon2 * M_PI / 180.0;
    
    // Haversine公式
    double dlat = lat2_rad - lat1_rad;
    double dlon = lon2_rad - lon1_rad;
    
    double a = sin(dlat/2) * sin(dlat/2) +
               cos(lat1_rad) * cos(lat2_rad) *
               sin(dlon/2) * sin(dlon/2);
    double c = 2 * atan2(sqrt(a), sqrt(1-a));
    
    return EARTH_RADIUS * c; // 距离（米）
}


// 从设备采集基准点坐标（运行1分钟,滤波处理）
static int acquire_base_point_from_device_internal(UM982_DATA_MANAGER *manager, double *lat, double *lon, float *alt) 
{
    // 等待1分钟数据采集完成
    if (!manager->buffer_filled) 
    {
        return 0; // 数据尚未采集完成
    }
    
    // 对1分钟的数据进行滤波处理（这里使用简单均值滤波）
    double sum_lat = 0.0f;
    double sum_lon = 0.0f;
    
    for (int i = 0; i < 60; i++) {
        sum_lat += manager->lat_buffer[i];
        sum_lon += manager->lon_buffer[i];
    }
    
    *lat = manager->lat_buffer[58];
    *lon = manager->lon_buffer[58];
    
    // 获取当前海拔数据（需要锁定nmea数据）
    pthread_mutex_lock(&manager->nmea_mutex);
    *alt = manager->nmea_data.altitude;
    pthread_mutex_unlock(&manager->nmea_mutex);
    
    // 清空缓冲区,准备下次使用
    manager->buffer_index = 0;
    manager->buffer_filled = 0;
    
    return 1; // 成功获取
}







int GetFixStatusDescription(void ) 
{
    UM982_DATA_MANAGER *manager = &g_data_manager;
    int fix_status;
    
    // 加锁以保护对共享数据的访问
    pthread_mutex_lock(&manager->nmea_mutex);
    fix_status = manager->nmea_data.fix_status;
    // 解锁以允许其他线程访问
    pthread_mutex_unlock(&manager->nmea_mutex);
    
    return fix_status;
}

// 解析NMEA数据主函数（集成位移计算）
int UM982DataProc(KFIFO_ID pData) 
{
    UM982_DATA_MANAGER *manager = &g_data_manager;
    char buffer[256];
    int len = 0;
    char c;
    int result = -1;
    uint32_t u32fifolen = kfifo_len(pData);
    
    if(u32fifolen < 15)
        return ERROR;
    if(u32fifolen > MAX_FIFO_LEN - 100) {
        kfifo_clear(pData);
        return ERROR;
    }
    
    bool bheadFlag = uartFindFrameHead(pData, '$', 'G');
    if(!bheadFlag)
        return ERROR;

    // 读取一行数据
    while (len < sizeof(buffer) - 1) {
        if (kfifo_get(pData, (uint8_t *)&c, 1) <= 0) 
            break;
        if (c == '\n') 
            break;
        buffer[len++] = c;
    }
    buffer[len] = '\0';
    
    if (len == 0) {
        LOG(LOG_ERROR, "No data received");
        return -1;
    }
    LOG(LOG_DEBUG, "GGA sentence :");
    LOG_ARRAY(LOG_DEBUG, buffer, len,"%c");
    // 处理GGA语句
    if (strncmp(buffer, "$GNGGA", 6) == 0 || strncmp(buffer, "$GPGGA", 6) == 0) 
    {
        
        pthread_mutex_lock(&manager->nmea_mutex);
        
        NMEA_DATA new_data = manager->nmea_data;
        int gga_result = parse_gga_internal(buffer, &new_data, manager);
        
        // 坐标合理性检查
        if (new_data.longitude < 70.0 || new_data.longitude > 140.0 ||
            new_data.latitude <= 0.0 || new_data.latitude > 60.0) 
        {
            LOG(LOG_ERROR, "Discard unreasonable coordinates: lon=%.6f, lat=%.6f",
                new_data.longitude, new_data.latitude);
            pthread_mutex_unlock(&manager->nmea_mutex);
            return -2;
        }
        pthread_mutex_unlock(&manager->nmea_mutex);

        if (gga_result == 0) 
        {
            // 更新基本信息（经纬度、时间等）
            manager->nmea_data = new_data;
            
            pthread_mutex_lock(&manager->base_mutex);
            
            // 基准点采集逻辑（保持不变）
            if (manager->base_point_type == BASE_POINT_FROM_DEVICE && !manager->base_point.is_valid) 
            {
                if (manager->buffer_index < 60) {
                    manager->lat_buffer[manager->buffer_index] = new_data.latitude;
                    manager->lon_buffer[manager->buffer_index] = new_data.longitude;
                    manager->buffer_index++;
                    
                    if (manager->buffer_index % 6 == 0) {
                        LOG(LOG_DEBUG,"Base point Collecting : %d%%", (manager->buffer_index*100)/60);
                    }
                    
                    if (manager->buffer_index >= 60) {
                        manager->buffer_filled = 1;
                        double lat, lon;
                        float alt;
                        if (acquire_base_point_from_device_internal(manager, &lat, &lon, &alt)) {
                            manager->base_point.latitude = new_data.latitude;
                            manager->base_point.longitude = new_data.longitude;
                            manager->base_point.altitude = alt;
                            manager->base_point.is_valid = 1;
                            manager->base_point.setup_time = time(NULL);
                            strcpy(manager->base_point.source, "device collection");
                            LOG(LOG_DEBUG,"base point collected at %s: latitude=%.6f, longitude=%.6f, altitude=%.2f.",
                                ctime(&manager->base_point.setup_time), new_data.latitude, new_data.longitude, alt);
                        }
                    }
                }
            }
            
            // ===== 修改：位移计算和跳变检测状态机 =====
            // 如果基准点有效且定位质量满足要求,计算位移
            if (manager->base_point.is_valid && 
                new_data.fix_status >= 4 && 
                new_data.satellites >= 6) 
            {  
                double north, east;

                calculate_displacement_internal(new_data.latitude, new_data.longitude,
                                               manager->base_point.latitude,
                                               manager->base_point.longitude,
                                               &north, &east);
                
                double new_total = sqrt(north*north + east*east);
                double delta = fabs(new_total - manager->last_total_displacement);

                const double JUMP_THRESHOLD = 2.0f;      // 跳点阈值
                const double STABLE_THRESHOLD = 0.8f;    // 验证稳定阈值

                if (delta <= JUMP_THRESHOLD) {
                    // 正常情况：位移增量在允许范围内
                    // 清除任何跳变检测状态
                    manager->jump_detected_flag = 0;
                    manager->candidate_count = 0;
                    manager->candidate_displacements_sum = 0.0f;

                    // 更新位移数据
                    manager->nmea_data.north_displacement = north;
                    manager->nmea_data.east_displacement = east;
                    manager->nmea_data.total_displacement = new_total;
                    manager->nmea_data.azimuth = calculate_azimuth(manager->base_point.latitude, manager->base_point.longitude,
                                                                    new_data.latitude, new_data.longitude);
                    // ===== 新增：计算海拔差 =====
                    manager->nmea_data.altitude_diff = (manager->base_point.altitude - new_data.altitude )* 100 ;
                    
                    manager->last_total_displacement = new_total;

                    //LOG(LOG_DEBUG, "RTK generate Distance: %.2f m, azimuth: %.02f deg, altitude diff: %.2f cm",
                    //    new_total, manager->nmea_data.azimuth, manager->nmea_data.altitude_diff );

                    // RTK定位模式下的行车位置计算（原有代码）
                    if(g_LocationType == RTK_LOCATION_MODE) {
                        /* if(g_stDIStatusFlag.u8Original_flag == 1) {
                            g_stDIStatusFlag.u8OriginalFlagCount++;
                            if(g_stDIStatusFlag.u8OriginalFlagCount > 5) {
                                g_stDIStatusFlag.u8OriginalFlagCount = 0;
                                g_stEncoderPara.fZeroPointSpace = new_total;
                                g_stEncoderPara.fCarLastPointSpace = 0;
                                manager->base_point.latitude = new_data.latitude;
                                manager->base_point.longitude = new_data.longitude;
                                LOG(LOG_DEBUG,"ZERO POINT SPACE IS %f, Car last position is %f",
                                    g_stEncoderPara.fZeroPointSpace, g_stEncoderPara.fCarLastPointSpace);
                            }
                        } */
                        g_stEncoderPara.fCarTotalSpace = new_total * 100 - g_stEncoderPara.fZeroPointSpace ;
                        g_stEncoderPara.fCableSag = (manager->nmea_data.altitude_diff + 10) ;
                    }
                } 
                else 
                {
                    // 检测到跳变,进入验证模式
                    if (!manager->jump_detected_flag) {
                        // 第一次跳变,开始收集候选
                        manager->jump_detected_flag = 1;
                        manager->candidate_count = 1;
                        manager->candidate_displacements[0] = new_total;
                        manager->candidate_displacements_sum = new_total;
                        LOG(LOG_WARNING, "RTK jump detected (delta=%.2f), start verification...", delta);
                    } else {
                        // 已经在验证模式,检查当前候选是否稳定
                        // 计算当前候选值的最小最大值（含当前值）
                        double min_val = manager->candidate_displacements[0];
                        double max_val = manager->candidate_displacements[0];
                        for (int i = 0; i < manager->candidate_count; i++) {
                            if (manager->candidate_displacements[i] < min_val) min_val = manager->candidate_displacements[i];
                            if (manager->candidate_displacements[i] > max_val) max_val = manager->candidate_displacements[i];
                        }
                        double new_min = (new_total < min_val) ? new_total : min_val;
                        double new_max = (new_total > max_val) ? new_total : max_val;
                        double range = new_max - new_min;

                        if (range <= STABLE_THRESHOLD) {
                            // 仍在稳定范围内,继续收集
                            if (manager->candidate_count < 3) {
                                manager->candidate_displacements[manager->candidate_count] = new_total;
                                manager->candidate_count++;
                                manager->candidate_displacements_sum += new_total;
                                LOG(LOG_DEBUG, "Verification: collected %d/3, range=%.2f", manager->candidate_count, range);
                            }
                            if (manager->candidate_count == 3) {
                                // 收集满3个且稳定,接受新位移
                                double accepted_total = manager->candidate_displacements_sum / 3.0f; // 或取最后一个
                                // 使用最新的经纬度更新位移相关量（north/east等）
                                manager->nmea_data.north_displacement = north;
                                manager->nmea_data.east_displacement = east;
                                manager->nmea_data.total_displacement = accepted_total;
                                manager->nmea_data.azimuth = calculate_azimuth(manager->base_point.latitude, manager->base_point.longitude,
                                                                                new_data.latitude, new_data.longitude);
                                manager->nmea_data.altitude_diff = (manager->base_point.altitude - new_data.altitude) * 100 ;
                                manager->last_total_displacement = accepted_total;

                                // 清除验证状态
                                manager->jump_detected_flag = 0;
                                manager->candidate_count = 0;
                                manager->candidate_displacements_sum = 0.0f;

                                LOG(LOG_WARNING, "Verification passed, new total displacement accepted: %.2f m", accepted_total);

                                // RTK定位模式下的行车位置计算（同样需要更新）
                                if(g_LocationType == RTK_LOCATION_MODE) 
                                {
                                    g_stEncoderPara.fCarTotalSpace = accepted_total * 100 - g_stEncoderPara.fZeroPointSpace;
                                    g_stEncoderPara.fCableSag = manager->nmea_data.altitude_diff + 10;
                                }
                            }
                        } 
                        else 
                        {
                            // 候选值不稳定（漂移过大）,放弃本次验证,重新开始
                            LOG(LOG_WARNING, "Verification failed: range too large (%.2f), restarting", range);
                            manager->jump_detected_flag = 1;  // 仍处于跳变状态,但重新收集
                            manager->candidate_count = 1;
                            manager->candidate_displacements[0] = new_total;
                            manager->candidate_displacements_sum = new_total;
                        }
                    }

                }
            }
            else 
            {
                LOG(LOG_ERROR, "Invalid RTK data: fix_status=%d, satellites=%d", 
                    new_data.fix_status, new_data.satellites);
            }
            
            pthread_mutex_unlock(&manager->base_mutex);
            
            // 数据质量判定（水文要求）
            if (manager->nmea_data.fix_status >= 4 && 
                manager->nmea_data.hdop <= 1.5 && 
                manager->nmea_data.satellites >= 6) 
                result = 0;
            else 
                result = -2;
        } 
        else 
        {
            result = -3; // GGA解析失败
        }
    }
    // 处理VTG语句（保持不变）
    else if (strncmp(buffer, "$GNVTG", 6) == 0 || strncmp(buffer, "$GPVTG", 6) == 0) 
    {
        if (parse_vtg_internal(buffer, &manager->nmea_data) == 0) 
            result = 1;
        else 
            result = -4;
    }
    else 
    {
        result = -5; // 未知语句
    }
    
    return result;
}


// 获取当前NMEA数据（线程安全版本）
void get_nmea_data_threadsafe(NMEA_DATA *out_data) {
    UM982_DATA_MANAGER *manager = &g_data_manager;
    
    pthread_mutex_lock(&manager->nmea_mutex);
    *out_data = manager->nmea_data;
    pthread_mutex_unlock(&manager->nmea_mutex);
}



// 检查基准点是否有效（线程安全版本）
int is_base_point_valid_threadsafe(void) {
    UM982_DATA_MANAGER *manager = &g_data_manager;
    int valid;
    
    pthread_mutex_lock(&manager->base_mutex);
    valid = manager->base_point.is_valid;
    pthread_mutex_unlock(&manager->base_mutex);
    
    return valid;
}





// 辅助：计算 NMEA 校验和（从 $ 之后到 * 之前）
static uint8_t nmea_checksum(const char *sentence) {
    uint8_t checksum = 0;
    for (const char *p = sentence; *p && *p != '*'; p++) {
        checksum ^= *p;
    }
    return checksum;
}

// 辅助：十进制度转度分格式
static void format_degmin(double deg, char *buffer, size_t buffer_size, int is_lat) {
    double abs_deg = fabs(deg);
    int deg_int = (int)abs_deg;
    double minutes = (abs_deg - deg_int) * 60.0;
    if (is_lat) {
        snprintf(buffer, buffer_size, "%02d%08.5f", deg_int, minutes);
    } else {
        snprintf(buffer, buffer_size, "%03d%08.5f", deg_int, minutes);
    }
}

// 获取当前 GPGGA 字符串
int get_current_gpgga_string(char *buffer, size_t buffer_size) {
    NMEA_DATA nmea_data;
    get_nmea_data_threadsafe(&nmea_data);

    if (!nmea_data.has_gga || nmea_data.fix_status < 4) {
        buffer[0] = '\0';
        return 0;
    }

    // UTC 时间：hhmmss.ss
    int utc_sec_int = (int)nmea_data.utc_sec;
    int utc_sec_frac = (int)((nmea_data.utc_sec - utc_sec_int) * 100);
    char time_str[10];
    snprintf(time_str, sizeof(time_str), "%02d%02d%02d.%02d",
             nmea_data.utc_hour, nmea_data.utc_min, utc_sec_int, utc_sec_frac);

    // 经纬度转换
    char lat_str[20], lon_str[20];
    format_degmin(nmea_data.latitude, lat_str, sizeof(lat_str), 1);
    format_degmin(nmea_data.longitude, lon_str, sizeof(lon_str), 0);
    char lat_dir = (nmea_data.latitude >= 0) ? 'N' : 'S';
    char lon_dir = (nmea_data.longitude >= 0) ? 'E' : 'W';

    // 定位质量映射
    int fix_quality;
    switch (nmea_data.fix_status) {
        case 1: fix_quality = 1; break;
        case 2: fix_quality = 2; break;
        case 4: fix_quality = 4; break;
        case 5: fix_quality = 5; break;
        default: fix_quality = 0; break;
    }

    // 构造临时字符串（不含校验和）
    char temp[256];
    snprintf(temp, sizeof(temp),
             "GPGGA,%s,%s,%c,%s,%c,%d,%02d,%.1f,%.1f,M,%.1f,M,,",
             time_str, lat_str, lat_dir, lon_str, lon_dir,
             fix_quality, nmea_data.satellites, nmea_data.hdop,
             nmea_data.altitude, nmea_data.geoid_sep);

    uint8_t checksum = nmea_checksum(temp);
    return snprintf(buffer, buffer_size, "$%s*%02X\r\n", temp, checksum);
}