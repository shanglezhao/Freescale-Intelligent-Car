#ifndef __SERIAL_H
#define __SERIAL_H

#include "zf_common_headfile.h"

uint32_t Serial_Pow(uint32_t X, uint32_t Y);
void Serial_SendNumber(uart_index_enum uart_n,uint32_t Number, uint8_t Length);

//void openart_retrieval_check(void);

//extern  int     UART1_ASCII_Serial_RxPacket[6];			//定义接收数据包数组
//extern  uint8_t UART1_ASCII_Serial_RxFlag;
//extern  uint8_t UART4_ASCII_Serial_RxFlag;
//extern   char   UART4_ASCII_Serial_RxPacket1[15];			//接收串口四数据
//extern  int X_ERR;
//extern  int Y_ERR;
//extern uint8_t Find_obj;
//extern int stop_search;
//extern  uint8_t judgment;
//extern  uint8 RxDataty;
//extern uint8 detect_finish;
////extern  uint8_t founding;
#endif
