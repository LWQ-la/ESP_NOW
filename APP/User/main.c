#include "stm32f10x.h"
#include "w25q64.h"
#include "ota_service.h"
#include "usart1.h"

#define APP_VECT_BASE       0x08004000UL
#define W25Q64_EXPECTED_ID  0xEF4017UL


static void delay_ms(volatile uint32_t ms)
{
    while (ms--) {
        volatile uint32_t count = 7200u;
        while (count--) { }
    }
}

static void LED_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIOC->CRH &= ~(0xFUL << 20);
    GPIOC->CRH |= (0x2UL << 20);
    GPIOC->ODR |= (1u << 13);
}

static void LED_Fault(void)
{
    while (1) {
        GPIOC->ODR ^= (1u << 13);
        delay_ms(150u);
    }
}

int main(void)
{
    SystemInit();
    SCB->VTOR = APP_VECT_BASE;
    __DSB();
    __ISB();

    LED_Init();
    USART1_Init(115200u);
    W25Q64_Init();
    if (W25Q64_ReadJEDECID() != W25Q64_EXPECTED_ID) LED_Fault();

    OTA_Service_Init();
    while (1) OTA_Service_Poll();
}
