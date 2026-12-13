#ifndef __UART_H
#define __UART_H

#include "ti_msp_dl_config.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "stdint.h"
#include <stdarg.h>

#define USART_RECEIVE_LENGTH 200    //接收缓冲区长度

extern uint8_t UART_Buff[USART_RECEIVE_LENGTH];    // 接收缓冲区
extern int UART_Buff_Length;                       // 接收数据长度

extern uint8_t gEchoData;
extern uint16_t data1;
extern volatile float actual_x;

void UART_Printf(UART_Regs *uart, char *format, ...);
void UART_IDLE_Init(void);
void HAL_UARTEx_RxEventCallback(uint16_t Size);

#endif
