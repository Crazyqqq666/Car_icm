#ifndef __IT_H
#define __IT_H

#include "Hearfile.h"

#define USART_REC_LEN 64

extern int c;
extern float yaw_rate_cmd;
extern volatile uint32_t yaw_rx_tick;
extern uint8_t USART_RX_BUF[USART_REC_LEN];
extern uint16_t USART_RX_NUM;
extern uint8_t USART_RX_STA;
extern volatile uint16_t rx_head;
extern volatile uint16_t rx_tail;
extern volatile uint8_t uart_data_ready;

#endif
