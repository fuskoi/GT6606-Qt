#include "SL651_2014.h"
#include "CRC.h"
#include "timer_manager.h"
#include "log.h"
#include "sensor_proc.h"
#include "math.h"
#include "Relay.h"
#include "ringfifo.h"
#include "record_data.h"
#include "Sensor_data.h"
#include "sensor_proc.h"
#include "task_queue.h"
#include "tcp_interface.h"
#include "Common.h"
uint8_t g_RespondFlag = 0;
M2UPFramePara g_stM2UpFramepara;
// ------------------------- 时间转换函数 -------------------------
void get_bcd_time(uint8_t *buffer) 
{
    time_t now = time(NULL);
    if (now == (time_t)(-1)) {
        // 处理时间获取失败的情况
        return;
    }

    struct tm *tm = localtime(&now);   // 使用 localtime 获取本地时间（北京时间）
    if (tm == NULL) {
        // 处理时间转换失败的情况
        return;
    }

    // 确保缓冲区足够大
    if (buffer == NULL) {
        return;
    }

    // 将时间转换为BCD格式
    buffer[0] = (uint8_t)((tm->tm_year % 100) / 10) << 4 | (tm->tm_year % 10);  // YY
    buffer[1] = (uint8_t)((tm->tm_mon + 1) / 10) << 4 | ((tm->tm_mon + 1) % 10); // MM
    buffer[2] = (uint8_t)(tm->tm_mday / 10) << 4 | (tm->tm_mday % 10);          // DD
    buffer[3] = (uint8_t)(tm->tm_hour / 10) << 4 | (tm->tm_hour % 10);          // HH
    buffer[4] = (uint8_t)(tm->tm_min / 10) << 4 | (tm->tm_min % 10);            // mm
    buffer[5] = (uint8_t)(tm->tm_sec / 10) << 4 | (tm->tm_sec % 10);            // SS
}
void get_hex_time(HEX_DATETIME *hextime) 
{

    time_t now = time(NULL);
    if (now == (time_t)(-1)) {
        // 处理时间获取失败的情况
        return;
    }

    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm *tm = localtime(&ts.tv_sec);
    hextime->u8Year = tm->tm_year -100;
    hextime->u8Month = tm->tm_mon + 1;
    hextime->u8Day = tm->tm_mday;
    hextime->u8Hour = tm->tm_hour;
    hextime->u8Minutes = tm->tm_min;
    hextime->u8Second = tm->tm_sec;
    LOG(LOG_DEBUG,"GET HEX TIME IS %04d-%02d-%02d %02d:%02d:%02d",hextime->u8Year,hextime->u8Month,hextime->u8Day
                                ,hextime->u8Hour,hextime->u8Minutes,hextime->u8Second);
    
}


// ------------------------- 构造测试报 -------------------------




unsigned char* float_to_bcd(float originalData, int datalen, int ndp) {
    // 1. 计算缩放因子并四舍五入到整数
    double scale = pow(10, ndp);
    long long scaled_value = (long long)roundf(originalData * scale);
    
    // 2. 计算需要的总位数并验证长度
    int total_digits = 2 * datalen;  // 每个字节存储2位BCD码
    if (scaled_value < 0) {
        fprintf(stderr, "Error: Negative values not supported\n");
        return NULL;
    }
    
    // 3. 将整数转换为字符串并补零
    char buffer[total_digits + 1];  // +1 for null terminator
    snprintf(buffer, sizeof(buffer), "%0*lld", total_digits, scaled_value);
    
    // 4. 转换为压缩BCD码
    unsigned char* bcd_array = (unsigned char*)malloc(datalen);
    int i = 0;
    for (i = 0; i < datalen; i++) {
        char high_nibble = buffer[2*i] - '0';
        char low_nibble = buffer[2*i + 1] - '0';
        bcd_array[i] = (high_nibble << 4) | low_nibble;
    }
    
    return bcd_array;
}


void sl651_send_report_structure(void * arg,uint8_t * inputdata,int inputdatalen,uint8_t reporttype)
{ 
    bool dtu_locked = false;
    if (IsDtuChannelReady()) {
        pthread_mutex_lock(&g_lock[g_stDevicelist.DTU]);
        dtu_locked = true;
    }
    uint8_t tempbuffer[1024];
    HexFrameHeader head;//651上行帧头
    ReportBodyHead bodyhead; // 正文结构通用帧头
    VoltageElement voltage; 
    uint8_t end_marker;        // 结束符ETX/ETB
    uint16_t crc16;            // CRC16校验（大端序）
    M2UPFramePara stUpframepara =*(M2UPFramePara *)arg;//上行参数
    int datalen = 0;
    // struct timespec ts;
    // clock_gettime(CLOCK_REALTIME, &ts);
    // struct tm *tm = localtime(&ts.tv_sec);
    // // 如果当前时间的分钟或秒不为0,解锁并返回,因为小时报应在整点发送
    // if (tm->tm_min != 0x00 || tm->tm_sec != 0x00)
    // {
    //     pthread_mutex_unlock(&g_lock[g_stDevicelist.DTU]);
    //     return ;
    // }
    // 填充报文头
    //LOG(LOG_DEBUG,"build_hourly_report");
    head.frame_start = HEX_FRAME_START;
    head.center_addr = stUpframepara.center_addr;
    memcpy(head.telemetry_addr, stUpframepara.tele_addr, ADDR_BCD_LEN);
    stUpframepara.password = swap_u16(stUpframepara.password);  
    memcpy(head.password, &stUpframepara.password, PASSWORD_HEX_LEN);
   
    head.func_code = reporttype;  // 功能码
    head.msg_flag_len = (0x0000 << 12) | (sizeof(ReportBodyHead)  + inputdatalen +  sizeof(VoltageElement) ) ; // 上行标识
    head.msg_flag_len = swap_u16(head.msg_flag_len);
    head.stx = STX;
    LOG(LOG_DEBUG,"head.msg_flag_len is %04x",head.msg_flag_len);

    //填充报帧头

    //报正文
    bodyhead.serial_num = ++g_u32CommansSeri;   
    bodyhead.serial_num = swap_u16(bodyhead.serial_num);
    get_bcd_time(bodyhead.report_time);
    bodyhead.addr_identifier = 0xF1F1;// 地址标识符
    memcpy(&bodyhead.Stationid,&stUpframepara.tele_addr,ADDR_BCD_LEN);
    bodyhead.station_type = 0x48;
	bodyhead.obs_identifier = 0xF0F0;//观测时间标识符
    memcpy(bodyhead.obs_time,bodyhead.report_time,5);        // 观测时间


    voltage.u8Element_identifier = POWER_VOLTAGE;
    voltage.DataFmt.dataSize = 2;
    voltage.DataFmt.decimalPlaces = 2;
    /* 电源电压用本机 RTU 采样 */
    unsigned char * tempvol = float_to_bcd(g_fRelay_RtuVoltage, 2, 2);
    memcpy(voltage.data,tempvol,2);


    
    memcpy(tempbuffer,(uint8_t *)&head,sizeof(HexFrameHeader));//填充帧头
    datalen = sizeof(HexFrameHeader);
    
    memcpy(tempbuffer + datalen,(uint8_t *)&bodyhead,sizeof(ReportBodyHead));//填充小时报帧头
    datalen += sizeof(ReportBodyHead);
    memcpy(tempbuffer + datalen,inputdata,inputdatalen);
    datalen += inputdatalen;
    
    memcpy(tempbuffer + datalen,(uint8_t *)&voltage,sizeof(VoltageElement));
    datalen += sizeof(VoltageElement);
    
    end_marker = ETX;
    memcpy(tempbuffer + datalen,&end_marker,sizeof(uint8_t));
    datalen += sizeof(uint8_t) ;  //这一个字节是结束符
    
    // 计算并设置CRC校验
    crc16 = CRC16_Modbus(tempbuffer, datalen);
    //frame.crc16 = swap_u16(frame.crc16);
    memcpy(tempbuffer + datalen,(uint8_t *)&crc16,sizeof(uint16_t));
    datalen += sizeof(uint16_t);
    LOG_ARRAY(LOG_DEBUG,tempbuffer,datalen,"%02x");
    RECORD_ARRAY(tempbuffer,datalen,"%02x");
    /* 优先 TCP（板载 4G）；仅串口 DTU 可用时写 UART */
    if (g_stTcpConfig.mode == TCP_MODE_CLIENT) {
        int tcp_ret = SafeTcpSendData(tempbuffer, datalen);
        if (tcp_ret <= 0 && IsDtuSerialEnabled() && stUpframepara.fd >= 0) {
            ssize_t n = write(stUpframepara.fd, tempbuffer, datalen);
            if (n != datalen)
                LOG(LOG_DEBUG, "Error writing SL651 via UART: %zd", n);
        } else if (tcp_ret <= 0) {
            LOG(LOG_WARNING, "SL651 send via TCP failed/queued (no serial DTU)");
        }
    } else if (IsDtuSerialEnabled() && stUpframepara.fd >= 0) {
        ssize_t uint8_ts_written = write(stUpframepara.fd, tempbuffer, datalen);
        if (uint8_ts_written != datalen)
            LOG(LOG_DEBUG, "Error writing frame: %zd uint8_ts written", uint8_ts_written);
    } else {
        LOG(LOG_ERROR, "SL651: no TCP and no serial DTU");
    }
    if (dtu_locked)
        pthread_mutex_unlock(&g_lock[g_stDevicelist.DTU]);



}





/**
 * 发送指定元素报告的函数
 * 
 * 该函数负责构造并发送一个包含特定元素数据的报告它将元素标识符、数据格式和值打包到一个数据结构中,
 * 并调用底层函数sl651_send_report_structure来发送这个数据结构
 * 
 * @param arg 传递给报告发送函数的参数,表示设备或连接的句柄
 * @param element_identifier 要发送报告的元素的标识符
 * @param st_dfmt 数据格式结构体,包含数据的大小和小数位数信息
 * @param value 要报告的元素的值,类型为float
 */
void sl651_send_specified_element_report(void *arg,uint8_t element_identifier,DataFormat st_dfmt,float value)
{ 
    assert(arg != NULL);
    
    // 验证数据大小参数的合理性
    if (st_dfmt.dataSize > 1024 - sizeof(uint8_t) - sizeof(DataFormat)) {
        LOG(LOG_ERROR, "dataSize too large");
        return;
    }
    
    unsigned char inputData[1024];
    // 将浮点数转换为BCD格式
    unsigned char * bcdResult = float_to_bcd((float)value,st_dfmt.dataSize,st_dfmt.decimalPlaces);
    unsigned char valueBuffer[1024]; // 使用栈变量避免野指针问题
    unsigned char *pvalue = valueBuffer; // 初始化指针
    
    if (bcdResult != NULL) {
        memcpy(pvalue, bcdResult, st_dfmt.dataSize);
        memcpy(inputData, &element_identifier, sizeof(uint8_t));
        memcpy(inputData + sizeof(uint8_t), &st_dfmt, sizeof(DataFormat));
        memcpy(inputData + sizeof(uint8_t) + sizeof(DataFormat), pvalue, st_dfmt.dataSize);
        sl651_send_report_structure(arg, inputData, sizeof(DataFormat) + sizeof(uint8_t) + st_dfmt.dataSize, FUNCTION_CODE_QUERY_SPECIFIED_ELEMENT_DATA);
        LOG(LOG_DEBUG, "send specified_element_report");
        
        // 如果 float_to_bcd 动态分配了内存,需要在这里释放
        // free(bcdResult); // 根据 float_to_bcd 的实现决定是否需要释放
    } else {
        LOG(LOG_ERROR, "float_to_bcd conversion failed");
    }
}







void GetResponceFLag(uint8_t *flag)
{
    if (IsDtuChannelReady())
        pthread_mutex_lock(&g_lock[g_stDevicelist.DTU]);
    *flag = g_RespondFlag ;
    if (IsDtuChannelReady())
        pthread_mutex_unlock(&g_lock[g_stDevicelist.DTU]);
    LOG(LOG_DEBUG, "GetResponceFLag is %d",*flag);
}








// 将BCD字节转换为十进制
unsigned char bcd_to_dec(unsigned char bcd) {
    return ((bcd >> 4) * 10) + (bcd & 0x0F);
}

// 设置系统时间
int set_system_time(const BCD_TIME *bcd_time) {

    if (bcd_time == NULL) {
        LOG(LOG_ERROR, "set_system_time: bcd_time is NULL");
        return ERROR;
    }
    
    // 1. 将BCD时间转换为struct tm
    struct tm timeinfo;
    memset(&timeinfo, 0, sizeof(struct tm));
    
    timeinfo.tm_year = bcd_to_dec(bcd_time->u8Year) + 100; // 2000-2099年
    timeinfo.tm_mon  = bcd_to_dec(bcd_time->u8Month) - 1;  // 月份范围0-11
    timeinfo.tm_mday = bcd_to_dec(bcd_time->u8Day);
    timeinfo.tm_hour = bcd_to_dec(bcd_time->u8Hour);
    timeinfo.tm_min  = bcd_to_dec(bcd_time->u8Minutes);
    timeinfo.tm_sec  = bcd_to_dec(bcd_time->u8Second);
    
    // 2. 转换为time_t
    time_t new_time = mktime(&timeinfo);
    if (new_time == -1) {
        perror("mktime failed");
        return ERROR;
    }
    
    // 3. 设置系统时间
    struct timeval tv;
    tv.tv_sec = new_time;
    tv.tv_usec = 0;
    
    if (settimeofday(&tv, NULL) != 0) {
        perror("settimeofday failed");
        return ERROR;
    }
    
    // 4. 同步硬件时钟（重要：调用hwclock命令）
    int ret = system("hwclock -u -w");
    if (ret != 0) {
        LOG(LOG_ERROR, "hwclock command failed with return code: %d", ret);
        // 可以根据需要决定是否返回错误
        // 有些系统可能没有hwclock命令,或者权限不足
    }
    
    return SUCCESS;
}
