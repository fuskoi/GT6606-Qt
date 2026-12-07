#ifndef DEEPTH_TEMP_H
#define DEEPTH_TEMP_H 

#include "Common.h"

typedef enum _DEEPTH_TEMP_ERROR_CODE {
    DEEPTH_TEMP_FUNC_CODE_ERROR = 0X01,     //功能码错误
    DEEPTH_TEMP_REG_ADDR_ERROR,             //寄存器地址错误
    DEEPTH_TEMP_REG_NUM_ERROR               //寄存器数量错误
   
}DEEPTH_TEMP_ERROR_CODE;        //深度温度传感器错误码

typedef enum _DEEPTH_TEMP_BAUDRATE {
    DT_BAUDRATE_9600 = 0X0001,
    DT_BADURATE_19200,
    DT_BAUDRATE_38400,
    DT_BAUDRATE_57600,
}DEEPTH_TEMP_BAUDRATE;      //深度温度传感器波特率

typedef enum _DEEPTH_TEMP_CHECHMODE {
    DT_CHECK_ODD = 0,       //奇校验
    DT_CHECK_EVEN,          //偶数校验
    DT_CHECK_NONE_2_STOP,   //无校验（2停止位）
    DT_CHECK_NONE_1_STOP    //无校验（1停止位）
}DEEPTH_TEMP_CHECKMODE;     //深度温度传感器校验模式


typedef enum _DEEPTH_TEMP_REG_ADDR {
    DEEPTH_TEMP_DEEPTH_REG  = 0X0001,   //水深（int32,单位 毫米）
    DEEPTH_TEMP_TEMP_REG = 0X0003,          //温度 (int16,单位 0.1 摄氏度）)
    DEEPTH_TEMP_PRESSURE_REG = 0X0004,      //压力（ int32,单位 pa）
    DEEPTH_TEMP_DEVICE_SERI_REG = 0X0012,   //设备序列号(6字节)
    DEEPTH_TEMP_TRANSADDR_REG = 0X0018,     //传输地址（4字节）
    DEEPTH_TEMP_BAUD_REG = 0X0019,          //波特率（2字节）
    DEEPTH_TEMP_CHECK_REG = 0X0020          //校验方式（2字节）
    
}DEEPTH_TEMP_REG_ADDR;      //  深度温度传感器寄存器地址


typedef struct _DEEPTH_VALUE_FRAME
{
    uint8_t u8SlaveAddr;
    uint8_t u8FunctionCode;
    uint8_t u8Datalen;
    uint32_t u32value;
    uint16_t u16CRC; 
}DEEPTH_VALUE_FRAME;


typedef struct _TEMP_VALUE_FRAME
{
    uint8_t u8SlaveAddr;
    uint8_t u8FunctionCode;
    uint8_t u8Datalen;
    uint16_t i16value;
    uint16_t u16CRC; 
}TEMP_VALUE_FRAME;



#endif







void deepth_temp_get_temp_value();

void deepth_temp_error_process(uint8_t u8ErrorCode);

int Tempeture_recData_Proc(KFIFO_ID pData);

