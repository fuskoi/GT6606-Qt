#ifndef __SICHUAN_CENTER_MODBUS_H__
#define __SICHUAN_CENTER_MODBUS_H__

#ifdef __cplusplus
extern "C" {
#endif 

#include "Common.h"
#include "ringfifo.h"

#define CENTER_MODBUS_ADDRESS 0x01      // 中心站Modbus从站地址
#define CENTER_MODBUS_FUNCTION  0X03    // 支持的功能码（读保持寄存器）

// 寄存器地址定义（注意：32位数据占用连续两个16位寄存器）
typedef enum _CENTER_MODBUS_REG_ADDRESS { 
    WATER_LEVEL_H = 0X0001,               // 水位 (cm)                     uint16
    WATER_LEVEL_L = 0X0002,                 // 水位 (cm)                     uint16
    ROTATOR_SPEED = 0X0003,             // 转子流速 (cm/s)               uint16
    ROTATOR_STARTDESTENCE_H = 0X0004,   // 转子起始位置高16位 (cm)       int32 高字
    ROTATOR_STARTDESTENCE_L = 0X0005,   // 转子起始位置低16位 (cm)       int32 低字
    ROTATOR_INWATERDEPTH = 0X0006,      // 转子水深 (cm)                 uint16
    RADAR_SPEED = 0X0007,               // 雷达速度 (cm/s)               uint16
    RADAR_ANGLE = 0X0008,               // 雷达角度 (1°)                 uint16
    RADAR_INSTANT = 0X0009,             // 雷达信号强度 (0~100)          uint16
    WATER_FLOW_H = 0X000A,              // 流量高16位 (m³/s × 100)      uint32 高字
    WATER_FLOW_L = 0X000B,              // 流量低16位                    uint32 低字
} CENTER_MODBUS_REG_ADDRESS;

// 处理从FIFO中接收到的Modbus请求,解析并回复
int sichuan_center_modbus_Dataproc(KFIFO_ID fifo);

#ifdef __cplusplus
}
#endif 

#endif