#include "stm32f10x.h"
#include "jump.h"
#include "ota_installer.h"

static void LED_Init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &gpio);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

static void delay_ms(uint32_t ms)
{
    volatile uint32_t count;
    while (ms--) {
        for (count = 0u; count < 720u; ++count) { }
    }
}

static void LED_Fault(void)
{
    while (1) {
        GPIOC->ODR ^= GPIO_Pin_13;
        delay_ms(500u);
    }
}

int main(void)
{
    uint8_t install_status;

    SystemInit();
    LED_Init();

    install_status = OTA_InstallIfPending();
    if (install_status == 2u) LED_Fault();

    if (App_IsValid()) JumpToApp(APP_ADDR);
    LED_Fault();
}
