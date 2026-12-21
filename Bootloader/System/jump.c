#include "jump.h"

typedef void (*AppEntry)(void);

static uint8_t app_vector_valid(uint32_t app_addr)
{
    uint32_t msp;
    uint32_t reset;
    uint32_t reset_addr;

    if (app_addr != APP_ADDR) return 0u;
    msp = *(volatile uint32_t *)app_addr;
    reset = *(volatile uint32_t *)(app_addr + 4u);
    reset_addr = reset & ~1u;

    if (msp < SRAM_START || msp > SRAM_END || (msp & 7u) != 0u) return 0u;
    if ((reset & 1u) == 0u || reset_addr < APP_ADDR || reset_addr >= APP_LIMIT) return 0u;
    return 1u;
}

void JumpToApp(uint32_t app_addr)
{
    uint32_t app_msp;
    uint32_t app_reset;
    AppEntry entry;

    if (!app_vector_valid(app_addr)) {
        while (1) { }
    }

    app_msp = *(volatile uint32_t *)app_addr;
    app_reset = *(volatile uint32_t *)(app_addr + 4u);
    entry = (AppEntry)app_reset;

    __disable_irq();
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL = 0u;

    NVIC->ICER[0] = 0xFFFFFFFFu;
    NVIC->ICER[1] = 0xFFFFFFFFu;
    NVIC->ICER[2] = 0xFFFFFFFFu;
    NVIC->ICPR[0] = 0xFFFFFFFFu;
    NVIC->ICPR[1] = 0xFFFFFFFFu;
    NVIC->ICPR[2] = 0xFFFFFFFFu;

    SCB->VTOR = app_addr;
    __DSB();
    __set_MSP(app_msp);
    __ISB();
    entry();

    while (1) { }
}

uint8_t App_IsValid(void)
{
    return app_vector_valid(APP_ADDR);
}
