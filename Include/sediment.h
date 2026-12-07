#ifndef SEDIMENT_H
#define SEDIMENT_H 

#include "Common.h"
#include "WebSeriver.h"

#define START_CLEAN 0XFFFF      //开始清理
#define START_ZERO  0XFFFF      //开始校零
#define START_MEASURE 0XFFFF    //开始测量
#define STOP_MEASURE  0X0000    //停止测量
#pragma pack(push, 1)



typedef enum _BAUDRATE {
    BAUDRATE_9600  = 0XAA02,
    BAUDRATE_14400 = 0XAA03,
    BAUDRATE_19200 = 0XAA04,
    BAUDRATE_38400 = 0XAA05

}SED_BAUDRATE_VALUE;    // 泥沙波特率


typedef enum _CHECK {
    CHECK_NONE    = 0XAA00,
    CHECK_ODD     = 0XAA01,
    CHECK_EVEN    = 0XAA02
}SED_CHECK_VALUE;        // 泥沙校验值  


typedef enum _SED_ERROR_CODE
{
    FUNC_CODE_ERROR = 0X01, //功能码错误
    START_ADDR_ERROR,       //起始地址错误
    VALUE_ERROR,            //数据值错误
    SUB_ADDR_ERROR,         //子地址错误
    SUB_PAULSE,             //子地址暂停
    SUB_IN_DEALING          //子地址正在处理
}SED_ERROR_CODE;            //泥沙传感器错误码




typedef enum _SED_REG_ADDR
{
    SED_TRANS_MODE_REG = 300,           //(ushort)通信方式
    SED_TRANS_BAUDRATE_REG = 301,       //(ushort)波特率
    SED_TRANS_CHECK_REG = 305,          //(ushort)校验方式
    SED_SERI_NUM_REG = 4000,            //(8字节)序号
    SED_ERROR_ITEM_REG = 4132,          //(ushort)错误项目
    SED_ERROR_DETAIL_REG = 4133,        //(ushort)错误详细内容
    SED_MEASURE_VALUE   = 4200,         //(float)测量值
    SED_SPAN_FACTOR_REG = 4249,         //(float)span系数
    SED_WIPE_LENS_REG = 6582,           //(ushort)清洗镜头
    SED_ZERO_REG = 6600,                //(ushort)校零
    SED_MEASURE_CTRL = 6671             //(ushort)开始/停止测量
}SED_REG_ADDR;     //泥沙传感器寄存器地址(型号：TES—XD)

typedef struct _SEDIMENT_VALUE_FRAME
{
    uint8_t u8SlaveAddr;
    uint8_t u8FunctionCode;
    uint8_t u8Datalen;
    float   fSedimentValue;
    uint16_t u16CRC; 
}SEDIMENT_VALUE_FRAME;

typedef struct _SEDIMENT_VALUE
{
    float fAvagMuds;							//平均含沙量
	uint8_t u8detailResultNum;						//详细数据数量
	MudsDetailResult atDtailResult[MAX_DETAIL_NUM];	//详细数据
}SEDIMENT_VALUE;

#pragma pack(pop)





void sed_wipe_lens();



void sed_get_measure_value();

void sed_error_process(uint8_t errorCode);

int Sediment_recData_Proc(KFIFO_ID pData);

int Sediment_depth_temp_Rec_Proc(KFIFO_ID pData);

#endif