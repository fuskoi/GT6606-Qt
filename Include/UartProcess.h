#ifndef _UART_PROCESS_H_
#define _UART_PROCESS_H_


#include "Common.h"
#include "log.h"

typedef struct _Uart_write_Param {
    int ifd;
    unsigned char* pData;
    int length;
} Uart_write_Param;

int UartWrite(int port_fd, const unsigned char* data, int length) ;
int UartRead(int port_fd, unsigned char* buffer, int length);
int32_t StartDealTaskThread(struct Uart_Info* pUartInfo);
int32_t startUartReceiveThread( DEVICE_LIST * devicelist);
void uartRecvFun(void * pParam);
void DealTaskWork(void* pParam);
int UartReceiveDataProc(enum UartType StaticType,KFIFO_ID pData,WORD* pUserd);

#endif