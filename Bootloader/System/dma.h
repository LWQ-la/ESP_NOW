#ifndef __DMA_H
#define __DMA_H

#include "stm32f10x.h"
#include <stdint.h>

#define DMA_USART1_RX_SIZE 512u

void DMA1_USART1_Init(uint8_t *rx_buffer, uint16_t rx_size);
uint16_t DMA1_USART1_RxPosition(void);
void DMA1_USART1_TxStart(const uint8_t *data, uint16_t length);
uint8_t DMA1_USART1_TxBusy(void);
void DMA1_USART1_TxComplete(void);

#endif
