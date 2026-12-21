#include "dma.h"

static volatile uint8_t s_tx_busy = 0u;
static uint16_t s_rx_size = 0u;

void DMA1_USART1_Init(uint8_t *rx_buffer, uint16_t rx_size)
{
    DMA_InitTypeDef d;

    if (rx_buffer == 0 || rx_size == 0u) return;
    s_rx_size = rx_size;
    s_tx_busy = 0u;

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* USART1_RX: DMA1 Channel 5, circular */
    DMA_DeInit(DMA1_Channel5);
    DMA_StructInit(&d);
    d.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    d.DMA_MemoryBaseAddr = (uint32_t)rx_buffer;
    d.DMA_DIR = DMA_DIR_PeripheralSRC;
    d.DMA_BufferSize = rx_size;
    d.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    d.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    d.DMA_Mode = DMA_Mode_Circular;
    d.DMA_Priority = DMA_Priority_VeryHigh;
    d.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel5, &d);
    DMA_Cmd(DMA1_Channel5, ENABLE);

    /* USART1_TX: DMA1 Channel 4, normal; memory address/length set per send */
    DMA_DeInit(DMA1_Channel4);
    DMA_StructInit(&d);
    d.DMA_PeripheralBaseAddr = (uint32_t)&USART1->DR;
    d.DMA_MemoryBaseAddr = 0u;
    d.DMA_DIR = DMA_DIR_PeripheralDST;
    d.DMA_BufferSize = 1u;
    d.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    d.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    d.DMA_Mode = DMA_Mode_Normal;
    d.DMA_Priority = DMA_Priority_High;
    d.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel4, &d);

    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC, ENABLE);
    NVIC_EnableIRQ(DMA1_Channel4_IRQn);
}

uint16_t DMA1_USART1_RxPosition(void)
{
    if (s_rx_size == 0u) return 0u;
    return (uint16_t)(s_rx_size - DMA_GetCurrDataCounter(DMA1_Channel5));
}

void DMA1_USART1_TxStart(const uint8_t *data, uint16_t length)
{
    if ((data == 0) || (length == 0u) || (s_tx_busy != 0u))
        return;

    s_tx_busy = 1u;
    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL4);
    DMA1_Channel4->CMAR = (uint32_t)data;
    DMA_SetCurrDataCounter(DMA1_Channel4, length);
    DMA_Cmd(DMA1_Channel4, ENABLE);
}

uint8_t DMA1_USART1_TxBusy(void)
{
    return s_tx_busy;
}

void DMA1_USART1_TxComplete(void)
{
    s_tx_busy = 0u;
}

void DMA1_Channel4_IRQHandler(void)
{
    if (DMA_GetITStatus(DMA1_IT_TC4) != RESET)
    {
        DMA_ClearITPendingBit(DMA1_IT_GL4);
        DMA_Cmd(DMA1_Channel4, DISABLE);
        DMA1_USART1_TxComplete();
    }
}
