#include "sichuan_center_modbus.h"
#include "CRC.h"
#include "log.h"
#include "UartProcess.h"
#include "Sensor_data.h"
#include "WaterLevel.h"
#include "traditional_rotator.h"
#include "Radar_Speed.h"
#include <pthread.h>
#include "MeasureStateMachine.h"
#include "dacai.h"
#include "Encoder.h"
// ---------------------------------------------------------------------
// 获取中心站设备对应的串口文件描述符（只初始化一次）
// ---------------------------------------------------------------------
static int get_center_uart_fd(void)
{
    static int center_fd = -2;  // -2 表示未初始化
    if (center_fd == -2) {
        center_fd = -1;
        for (int i = 0; i < MAX_UART_NUM; i++) {
            if (g_stDevicelist.UartList[i].staticUartType == CENTER_DEVICE) {
                center_fd = g_stDevicelist.UartList[i].i32fd;
                LOG(LOG_DEBUG, "Found CENTER_DEVICE on UART%d, fd=%d", i, center_fd);
                break;
            }
        }
        if (center_fd == -1) {
            LOG(LOG_ERROR, "CENTER_DEVICE not found in UART list, Modbus disabled");
        }
    }
    return center_fd;
}

// ---------------------------------------------------------------------
// 根据寄存器地址读取实际物理量（16位无符号整型）
// 返回 true 表示成功,false 表示地址无效
// ---------------------------------------------------------------------
static bool read_register_value(uint16_t reg_addr, uint16_t *value)
{
    if (value == NULL) return false;

    // 外部变量声明（请确保这些变量在对应模块中定义并实时更新）
    
    float rawCarPos = g_stEncoderPara.fCarTotalSpace - g_stSetCableway.stSetCablewayBody.i16StartPointDes;
    float carPos = rawCarPos - g_fCarManualZeroOffset - g_fCarManualInputOffset;
    switch (reg_addr) 
    {
        case WATER_LEVEL_H:
        *value = (uint16_t)((g_u32waterLevel >> 16) & 0xFFFF);
            break;
        case WATER_LEVEL_L:
        *value = (uint16_t)(g_u32waterLevel & 0xFFFF);
        break;

        case ROTATOR_SPEED:
            // 转子流速：m/s → cm/s,乘以 100
            *value = (uint16_t)(g_rotator_vertical_flow_rate * 100.0f );
            break;

        case ROTATOR_STARTDESTENCE_H:
            // 起始位置高16位
            *value = (uint16_t)(((int32_t)carPos >> 16) & 0xFFFF);
            break;

        case ROTATOR_STARTDESTENCE_L:
            // 起始位置低16位
            *value = (uint16_t)((int32_t)carPos & 0xFFFF);
            break;

        case ROTATOR_INWATERDEPTH:
        {
            // 转子水深 = (铅鱼编码器高度 - 空气高度) / 10,单位 cm
            // 注意：g_i16CarReportEncoderFishHigh 可能是 0.1cm 单位,g_fAirHight 是 cm
            float depth = (g_i16CarReportEncoderFishHigh / 10.0f) - g_fAirHight;
            if (depth < 0) depth = 0;
            *value = (uint16_t)(depth );
            break;
        }

        case RADAR_SPEED:
            // 雷达速度：m/s → cm/s,乘以 100
            *value = (uint16_t)(g_stRadar_Manager.fSpeed * 100.0f );
            break;

        case RADAR_ANGLE:
            // 角度精确到 1°,四舍五入取整
            *value = (uint16_t)(g_stRadar_Manager.fangle);
            break;
        case RADAR_INSTANT:
            // 信号强度（0~100）
            *value = (uint8_t)g_stRadar_Manager.fSignalIntensity
            ;
            break;

        case WATER_FLOW_H:
            // 流量高16位（流量单位：m³/s × 100）
            *value = (uint16_t)((g_final_u32WaterFlow >> 16) & 0xFFFF);
            break;

        case WATER_FLOW_L:
            // 流量低16位
            *value = (uint16_t)(g_final_u32WaterFlow & 0xFFFF);
            break;

        default:
            return false;
    }
    return true;
}

// ---------------------------------------------------------------------
// 发送 Modbus 异常响应
// ---------------------------------------------------------------------
static void send_modbus_exception(int fd, uint8_t slave_addr, uint8_t func_code, uint8_t exception_code)
{
    if (fd < 0) return;
    uint8_t rsp[5];
    rsp[0] = slave_addr;
    rsp[1] = func_code | 0x80;   // 功能码最高位置1表示异常
    rsp[2] = exception_code;
    uint16_t crc = CRC16_Modbus(rsp, 3);
    rsp[3] = crc & 0xFF;
    rsp[4] = (crc >> 8) & 0xFF;
    UartWrite(fd, rsp, 5);
    LOG(LOG_DEBUG, "Modbus exception: addr=0x%02X, func=0x%02X, code=0x%02X",
        slave_addr, func_code, exception_code);
}

// ---------------------------------------------------------------------
// 处理单条 Modbus 请求（功能码 0x03）
// ---------------------------------------------------------------------
static void process_modbus_request(const uint8_t *req, int req_len, int fd)
{
    if (fd < 0 || req_len < 8) return;

    uint8_t slave_addr = req[0];
    uint8_t func_code = req[1];
    uint16_t start_addr = (req[2] << 8) | req[3];
    uint16_t reg_count = (req[4] << 8) | req[5];
    uint16_t recv_crc = (req[req_len-1] << 8) | req[req_len-2];

    // 1. 检查从站地址
    if (slave_addr != CENTER_MODBUS_ADDRESS) {
        return;   // 不是发给本设备的帧,静默丢弃
    }

    // 2. 校验 CRC
    uint16_t calc_crc = CRC16_Modbus((uint8_t*)req, req_len - 2);
    if (calc_crc != recv_crc) {
        LOG(LOG_WARNING, "Modbus CRC error: calc=0x%04X, recv=0x%04X", calc_crc, recv_crc);
        return;   // CRC错误,丢弃不响应
    }

    // 3. 仅支持功能码 0x03
    if (func_code != 0x03) {
        send_modbus_exception(fd, slave_addr, func_code, 0x01); // 非法功能
        return;
    }

    // 4. 检查寄存器数量（Modbus 标准限制 1~125）
    if (reg_count == 0 || reg_count > 125) {
        send_modbus_exception(fd, slave_addr, func_code, 0x03); // 非法数据值
        LOG(LOG_WARNING, "Invalid register count: %d", reg_count);
        return;
    }

    // 5. 检查地址范围（本设备寄存器地址 0x0001 ~ 0x000A）
    uint16_t max_addr = WATER_FLOW_L;
    if (start_addr < WATER_LEVEL_H || (start_addr + reg_count - 1) > max_addr) {
        send_modbus_exception(fd, slave_addr, func_code, 0x02); // 非法数据地址
        LOG(LOG_WARNING, "Illegal register address: 0x%04X, count=%d", start_addr, reg_count);
        return;
    }

    // 6. 读取寄存器值,构建正常响应帧
    uint8_t response[256];
    response[0] = slave_addr;
    response[1] = func_code;
    response[2] = reg_count * 2;   // 数据字节数

    int idx = 3;
    bool read_ok = true;
    for (int i = 0; i < reg_count; i++) {
        uint16_t reg_val;
        if (read_register_value(start_addr + i, &reg_val)) {
            response[idx++] = (reg_val >> 8) & 0xFF;
            response[idx++] = reg_val & 0xFF;
        } else {
            read_ok = false;
            break;
        }
    }

    if (!read_ok) {
        // 理论上地址已检查,但若内部读取失败,返回非法数据地址
        send_modbus_exception(fd, slave_addr, func_code, 0x02);
        LOG(LOG_ERROR, "Read register value failed at address 0x%04X", start_addr);
        return;
    }

    // 计算 CRC 并发送
    uint16_t crc = CRC16_Modbus(response, idx);
    response[idx++] = crc & 0xFF;
    response[idx++] = (crc >> 8) & 0xFF;

    int ret = UartWrite(fd, response, idx);
    if (ret > 0) {
        LOG(LOG_DEBUG, "Modbus response sent: addr=0x%04X, count=%d, bytes=%d",
            start_addr, reg_count, idx);
        LOG_ARRAY(LOG_DEBUG, response, idx, "%02x");
    } else {
        LOG(LOG_ERROR, "Failed to send Modbus response, fd=%d", fd);
    }
}

// ---------------------------------------------------------------------
// 主处理函数：从 FIFO 中提取完整的 Modbus 请求帧（基于 CRC 校验）
// 参考 dma_5213.c 的逐字节累积+CRC校验模式
// ---------------------------------------------------------------------
int sichuan_center_modbus_Dataproc(KFIFO_ID fifo)
{
    if (fifo == NULL) return ERROR;

    int uart_fd = get_center_uart_fd();
    if (uart_fd < 0) {
        // 没有配置中心站串口,清空 FIFO 避免数据堆积
        kfifo_clear(fifo);
        return ERROR;
    }

    static uint8_t buf[256];
    static int buf_len = 0;
    uint8_t byte;
    int processed = 0;

    while (kfifo_len(fifo) > 0) {
        if (kfifo_get(fifo, &byte, 1) != 1) break;

        // 添加到缓冲区
        if (buf_len < (int)sizeof(buf)) {
            buf[buf_len++] = byte;
        } else {
            // 缓冲区溢出,重置状态
            LOG(LOG_WARNING, "Modbus receive buffer overflow, reset");
            buf_len = 0;
            continue;
        }

        // Modbus RTU 帧最小长度为 8 字节
        if (buf_len >= 8) {
            uint16_t recv_crc = (buf[buf_len-1] << 8) | buf[buf_len-2];
            uint16_t calc_crc = CRC16_Modbus(buf, buf_len - 2);
            if (calc_crc == recv_crc) {
                // 找到有效帧,进行处理
                process_modbus_request(buf, buf_len, uart_fd);
                buf_len = 0;   // 清空缓冲区,准备下一帧
                processed++;
            } else {
                // CRC 错误,说明字节未对齐,移除第一个字节继续搜索
                if (buf_len > 1) {
                    memmove(buf, buf + 1, buf_len - 1);
                    buf_len--;
                } else {
                    buf_len = 0;
                }
            }
        }
    }

    // 防止缓冲区长期残留不完整帧
    if (buf_len >= sizeof(buf)) {
        LOG(LOG_WARNING, "Modbus partial frame too long, reset buffer");
        buf_len = 0;
    }

    return (processed > 0) ? SUCCESS : ERROR;
}