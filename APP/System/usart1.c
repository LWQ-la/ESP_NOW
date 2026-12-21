#include "usart1.h"
#include "dma.h"

static uint8_t s_usart1_rx_buffer[USART1_RX_BUFFER_SIZE];
static volatile uint16_t s_rx_read_pos = 0u;

void USART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef gpio;
    USART_InitTypeDef usart;

    s_rx_read_pos = 0u;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    /* PA9 = USART1_TX, alternate-function push-pull */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    /* PA10 = USART1_RX, floating input */
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_StructInit(&usart);
    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART1, &usart);

    DMA1_USART1_Init(s_usart1_rx_buffer, USART1_RX_BUFFER_SIZE);
    USART_DMACmd(USART1, USART_DMAReq_Rx | USART_DMAReq_Tx, ENABLE);
    USART_Cmd(USART1, ENABLE);
}

/* Number of unread bytes currently visible in the circular DMA buffer. */
uint16_t USART1_Available(void)
{
    uint16_t write_pos = DMA1_USART1_RxPosition();
    if (write_pos >= s_rx_read_pos)
        return (uint16_t)(write_pos - s_rx_read_pos);
    return (uint16_t)(USART1_RX_BUFFER_SIZE - s_rx_read_pos + write_pos);
}

uint8_t USART1_ReadByte(uint8_t *data)
{
    uint16_t write_pos;
    if (data == 0) return 0u;

    write_pos = DMA1_USART1_RxPosition();
    if (write_pos == s_rx_read_pos) return 0u;

    *data = s_usart1_rx_buffer[s_rx_read_pos++];
    if (s_rx_read_pos >= USART1_RX_BUFFER_SIZE)
        s_rx_read_pos = 0u;
    return 1u;
}

void USART1_Send(const uint8_t *data, uint16_t length)
{
    DMA1_USART1_TxStart(data, length);
}

uint8_t USART1_TxBusy(void)
{
    return DMA1_USART1_TxBusy();
}
