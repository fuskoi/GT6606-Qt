#include <stdio.h>
#include <stdint.h>
#include <stddef.h>

#pragma pack(push,1)

typedef struct { uint8_t y,m,d,h,mi,s; } HEX_DATETIME;

typedef struct { uint64_t t; float fSpeed; uint8_t sig; uint16_t ang; } NCSSpeedData;
typedef struct { uint64_t t; float fResult; } SedimentResult;
typedef struct { uint64_t t; uint32_t n; } RotatorResult;
typedef struct { uint64_t t; float f; } DopplorResult;
typedef struct { uint64_t t; float d; float s; } VE_ADCPResult;
typedef struct { uint64_t t; float temp; } TemperatureResult;

typedef union {
    NCSSpeedData ncsData; SedimentResult mudsData; RotatorResult rotatorData;
    DopplorResult dopplorData; VE_ADCPResult veAdcpData; TemperatureResult tempData;
} MeasurementData;

/* 32-bit ARM emulation: time_t = 4 bytes, pointer = 4 bytes */
typedef struct {
    int32_t type;          /* enum AUTO_MEASUREMENT_TYPE */
    HEX_DATETIME mt;
    int32_t timestamp;
    int32_t acquisitionTime;
} Hdr32;
typedef struct { Hdr32 header; MeasurementData data; int32_t next; int32_t prev; } Node32;
typedef struct { Hdr32 header; MeasurementData data; void* next; void* prev; } Node64;

typedef struct {
    uint8_t u8Source, u8Dest; uint32_t u32SensorType, u32DataCount;
    uint16_t u16SingleDataLength; uint8_t isTotalData;
    uint16_t u16TotalPackets, u16CurrentPacketIndex;
} ReportSensorData;

#pragma pack(pop)

int main(void){
    printf("sizeof(HEX_DATETIME)=%zu\n", sizeof(HEX_DATETIME));
    printf("sizeof(NCSSpeedData)=%zu Sediment=%zu Rotator=%zu Dopplor=%zu VE_ADCP=%zu Temp=%zu\n",
        sizeof(NCSSpeedData), sizeof(SedimentResult), sizeof(RotatorResult),
        sizeof(DopplorResult), sizeof(VE_ADCPResult), sizeof(TemperatureResult));
    printf("sizeof(MeasurementData union)=%zu\n", sizeof(MeasurementData));
    printf("sizeof(Hdr32)=%zu\n", sizeof(Hdr32));
    printf("sizeof(AutoMeasurementNode) 32-bit ARM = %zu\n", sizeof(Node32));
    printf("sizeof(AutoMeasurementNode) 64-bit     = %zu\n", sizeof(Node64));
    printf("sizeof(ReportSensorData)=%zu\n", sizeof(ReportSensorData));
    return 0;
}
