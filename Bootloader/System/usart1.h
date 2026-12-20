#ifndef __USART1_H
#define __USART1_H

#include "stm32f10x.h"
#include <stdint.h>

#define USART1_RX_BUFFER_SIZE 512u

void USART1_Init(uint32_t baudrate);
uint16_t USART1_Available(void);
uint8_t USART1_ReadByte(uint8_t *data);
void USART1_Send(const uint8_t *data, uint16_t length);
uint8_t USART1_TxBusy(void);

#endif
