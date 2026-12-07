#ifndef _SENSOR_DATA_H_
#define _SENSOR_DATA_H_ 
#include "Common.h"
#include "Radar_Speed.h"
#include "sediment.h"
typedef struct _SENSOR_DATA_GROUP
{
    float fRotatorSignals;              // 转子信号数
    uint16_t u16SedimentValueNum;       // 泥沙值数量
    SEDIMENT_VALUE stSedimentValue ;              // 泥沙含量 
    uint16_t u16TemperatureNum;         //  温度值数量
    float fTemperature;                 // 温度
    uint16_t u16RadorValueNum ;         // 雷达流速值数量
    NCSWaterData stRadorValue;                  // 雷达流速仪
    uint16_t u16DopplerValueNum;        // 单点adcp值数量
    float fDopplerValue;                // 单点adcp
    uint16_t u16WaterLevelNum;          // 水位值数量
    float fWaterLevel;                  // 水位
    uint16_t u16ADCP_layerNum;          // adcp层数
    float* fADCPValue;                  // adcp数据
}SENSOR_DATA_GROUP;                     // 传感器数据集合

extern SENSOR_DATA_GROUP g_stSensorData;





#endif