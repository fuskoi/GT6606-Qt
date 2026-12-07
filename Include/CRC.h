#ifndef _CRC_H
#define _CRC_H
#include "Common.h"

uint16_t CRC16_Modbus(uint8_t *_pBuf, uint16_t _usLen);
uint16_t swap_u16(uint16_t shortValue);
int16_t swap_i16(int16_t shortValue);
uint32_t swap_u32(uint32_t ResData);
void mSleep(uint32_t ms);
bool send_modbus_frame(uint8_t u8SlaveAddr, uint8_t u8FuncCode ,uint16_t u16regAddr, uint16_t u16data,int device);
int ceil_func(float x);
char *int_to_ascii(int value, int min_digits, char *buffer, size_t buffer_size);
char *float_to_ascii(double value, int precision, char *buffer, size_t buffer_size);

uint64_t getCurrentTimeMs(void);
#endif