#include "CRC.h"
#include <math.h>
#include "WebSeriver.h"
#include "Relay.h"
#include "log.h"
#include "Encoder.h"
#include "AMPSTechMotor.h"

#ifdef AMPS_MOTOR


int AMPS_WriteSignle_Reg(uint8_t u8DeviceAddr,uint8_t FuncCode,uint16_t RegAddr,uint16_t RegData)
{
    int Writeuint8_t = 0;
    uint8_t buffer[32] = {0};
    Modbus_SignleRegSend stSend;
    stSend.u8DeviceAddr = u8DeviceAddr;
    stSend.u8FunCode = FuncCode;
    stSend.u16RegAddr = RegAddr;
    stSend.u16RegData = RegData;
    stSend.u16RegAddr = swap_u16(stSend.u16RegAddr);
    stSend.u16RegData = swap_u16(stSend.u16RegData);

    stSend.u16CRC = CRC16_Modbus((uint8_t *)&stSend,sizeof(Modbus_SignleRegSend) -2);
    stSend.u16CRC = swap_u16(stSend.u16CRC);
    memcpy(buffer,(unsigned char *)&stSend,sizeof(Modbus_SignleRegSend));
    LOG(LOG_INFO,"send data to AMPS MOTOR is :");
    LOG_ARRAY(LOG_INFO, buffer, sizeof(Modbus_SignleRegSend), "%02x");       // 记录整型数组
    Writeuint8_t = UartWrite(g_stDevicelist.UartList[g_stDevicelist.DC_Motor].i32fd,buffer,sizeof(Modbus_SignleRegSend));
    if(sizeof(Modbus_SignleRegSend)!= Writeuint8_t)
    {
        LOG(LOG_ERROR,"Error :write %d uint8_ts\n",Writeuint8_t);
        return ERROR;
    }
    return SUCCESS;

}
int AMPS_WriteMulti_reg(uint8_t u8DeviceAddr,uint8_t FuncCode,uint16_t RegAddr, uint16_t RegCount,int32_t RegData)
{
    int Writeuint8_t = 0;
    uint8_t buffer[32] = {0};
    Modbus_MultiRegSend stSend;
    stSend.u8DeviceAddr = u8DeviceAddr;
    stSend.u8FunCode = FuncCode;
    stSend.u16RegAddr = RegAddr;
    stSend.u16RegNum = RegCount;
    stSend.i16RegDataLow = RegData & 0xffff;
    stSend.i16RegDataHigh = RegData >> 16;
    stSend.u8Datauint8_t = 4;
    stSend.u16RegAddr = swap_u16(stSend.u16RegAddr);
    stSend.u16RegNum = swap_u16(stSend.u16RegNum);
    stSend.i16RegDataLow = swap_i16(stSend.i16RegDataLow);
    stSend.i16RegDataHigh = swap_i16(stSend.i16RegDataHigh);

    stSend.u16CRC = CRC16_Modbus((uint8_t *)&stSend,sizeof(Modbus_MultiRegSend) -2);
    stSend.u16CRC = swap_u16(stSend.u16CRC);

    memcpy(buffer,(unsigned char *)&stSend,sizeof(Modbus_MultiRegSend));
    LOG(LOG_INFO,"send data to AMPS MOTOR is :");
    LOG_ARRAY(LOG_INFO, buffer, sizeof(Modbus_MultiRegSend), "%02x");       // 记录整型数组
    Writeuint8_t = UartWrite(g_stDevicelist.UartList[g_stDevicelist.DC_Motor].i32fd,buffer,sizeof(Modbus_MultiRegSend));
    if(sizeof(Modbus_MultiRegSend)!= Writeuint8_t)
    {
        LOG(LOG_ERROR,"Error :write %d uint8_ts\n",Writeuint8_t);
        return ERROR;
    }
    return SUCCESS;


}

int SetSpeed(uint8_t MotorAddr,int32_t i32Speed)
{
    LOG(LOG_INFO,"set AMPS motor speed is %04x",i32Speed);
    return AMPS_WriteMulti_reg(MotorAddr,MODBUS_READ_MULTI_CODE,SET_SPEED_REG,2,i32Speed);
}
int SetCtrlState(uint8_t MotorAddr,uint8_t State)
{
    LOG(LOG_INFO,"set AMPS motor SetCtrlState,state is %02x",State);
    return AMPS_WriteSignle_Reg(MotorAddr,MODBUS_WRITE_CODE,SET_CTRL_STATUS,State);
}

int Read_DI_Status(uint8_t MotorAddr)
{
    LOG(LOG_INFO,"Send Read_DI_Status ");

    return AMPS_WriteSignle_Reg(MotorAddr,MODBUS_READ_CODE,READ_DIO_STATUS,0x0001);
}

int ReadActualSpeed(uint8_t MotorAddr)
{
    LOG(LOG_INFO,"Send ReadActualSpeed ");

    
    return AMPS_WriteSignle_Reg(MotorAddr,MODBUS_READ_CODE,READ_ACTUAL_SPEED,0x0002);

}



int AMPS_MotorMove(uint8_t MotorAddr,int32_t Speed)
{
    int ret = SUCCESS;
    /* short regaddr = (MotorAddr == g_stDeviceAddr.u8Motor_Drive_car) ? RELAY_COM0_ADDR : RELAY_COM1_ADDR;
    Relay_MotorDrivePowerON(MotorAddr,regaddr); */
    mSleep(50);
    ret = SetSpeed(MotorAddr,Speed);
    mSleep(50);
    ret &= SetCtrlState(MotorAddr,ENABLE);
    Relay_LightCtrl(BLUE_LIGHT,TURN_ON);
    mSleep(50);
    
    
    if(MotorAddr == g_stDeviceAddr.u8Motor_Drive_car)
    {
        g_u8CatState = IS_RUNNING_STATE;
    }
    
    else if(MotorAddr == g_stDeviceAddr.u8Motor_Drive_fish)
    {
        g_u8FishState = IS_RUNNING_STATE;
    }
    
    return ret;
}
int AMPS_MotorStop(uint8_t MotorAddr)
{
    SendStatusFrame((void *)DTU_TYPE);
    if(MotorAddr == g_stDeviceAddr.u8Motor_Drive_car)
    {
        g_u8CatState = IS_STOP_STATE;
    }
    
    else if(MotorAddr == g_stDeviceAddr.u8Motor_Drive_fish)
    {
        g_u8FishState = IS_STOP_STATE;
    }
    return SetCtrlState(MotorAddr,DISABLE);
}

DI_STATUS_FLAG ReadStatusRecProc(uint16_t recData)
{
    DI_STATUS_FLAG stDIStatusFlag;
    memset(&stDIStatusFlag,0,sizeof(DI_STATUS_FLAG));
    LOG(LOG_INFO,"ReadStatusRecProc recData = %d",recData);
    if(recData & 0x0001)
    {   
        stDIStatusFlag.u8FWD_LIMIT_FLAG = 1;
    }
    if(recData & 0x0002)
    {
        stDIStatusFlag.u8REV_LIMIT_FLAG = 1;
    }
    return stDIStatusFlag;

}

#endif