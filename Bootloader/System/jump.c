#include "jump.h"

/* 函数指针类型：指向无参无返回值的函数 */
typedef void (*pFunction)(void);

/* ------------------------------------------------------------------
 * 修正点（相对你原 jump.c）：
 *  1. SCB->VTOR 写完后必须加 __DSB()，跳转函数地址前加 __ISB()，
 *     否则 Cortex-M3 流水线/写缓冲可能让跳转瞬间仍用旧向量表，
 *     导致 APP 里 DMA1_Channel4_IRQHandler 找不到、USART1_TxBusy() 永不清 0。
 *  2. 跳转前先做"外设去初始化"：停 SysTick、关 Bootloader 已使能的
 *     USART1/DMA 通道、清 NVIC 的 enable+pending。否则 Bootloader 残留的
 *     中断/DMA 状态会带进 APP，造成 APP 串口或定时器一上电就乱。
 *  3. 顺序固定：关全局中断 -> 停SysTick -> 关外设 -> 清NVIC(ICER+ICPR)
 *     -> 设VTOR(+DSB) -> 设MSP -> ISB -> 跳 Reset_Handler。
 * ------------------------------------------------------------------ */

static pFunction App_ResetHandler;

void JumpToApp(uint32_t app_addr)
{
    uint32_t app_msp   = *(volatile uint32_t *)app_addr;         /* APP 栈顶 */
    uint32_t app_reset = *(volatile uint32_t *)(app_addr + 4);   /* APP Reset_Handler */

    /* 0) 栈顶必须落在本芯片 SRAM 区，否则说明该地址没有有效 APP，拒跳 */
    if (app_msp < SRAM_START || app_msp > SRAM_END) {
        for (;;) { }   /* 宁可停在 Bootloader 也不乱跳 */
    }

    /* 1) 关全局中断，避免跳转途中被打断 */
    __disable_irq();

    /* 2) 停 SysTick（Bootloader 若用过）*/
    SysTick->CTRL = 0u;
    SysTick->LOAD = 0u;
    SysTick->VAL  = 0u;

    /* 3) 关掉 Bootloader 打开的 USART1 / DMA1 通道，交还干净总线给 APP */
    DMA_ITConfig(DMA1_Channel4, DMA_IT_TC | DMA_IT_TE | DMA_IT_HT, DISABLE);
    DMA_ITConfig(DMA1_Channel5, DMA_IT_TC | DMA_IT_TE | DMA_IT_HT, DISABLE);
    DMA_Cmd(DMA1_Channel4, DISABLE);
    DMA_Cmd(DMA1_Channel5, DISABLE);
    USART_DMACmd(USART1, USART_DMAReq_Tx | USART_DMAReq_Rx, DISABLE);
    USART_Cmd(USART1, DISABLE);

    /* 4) 清掉所有中断的"使能位"和"挂起位"，防止残留向量被 APP 触发 */
    NVIC->ICER[0] = 0xFFFFFFFFu;
    NVIC->ICER[1] = 0xFFFFFFFFu;
    NVIC->ICER[2] = 0xFFFFFFFFu;
    NVIC->ICPR[0] = 0xFFFFFFFFu;
    NVIC->ICPR[1] = 0xFFFFFFFFu;
    NVIC->ICPR[2] = 0xFFFFFFFFu;

    /* 5) 重定位向量表到 APP 基址，并加写屏障确保立即生效 */
    SCB->VTOR = app_addr;
    __DSB();

    /* 6) 切到 APP 自己的初始栈顶 */
    __set_MSP(app_msp);

    /* 7) 取指屏障后再跳，保证后续指令从新向量表环境开始 */
    __ISB();
    App_ResetHandler = (pFunction)app_reset;
    App_ResetHandler();

    /* 正常不会返回 */
    for (;;) { }
}

uint8_t App_IsValid(void)
{
    uint32_t msp   = *(volatile uint32_t *)APP_ADDR;
    uint32_t reset = *(volatile uint32_t *)(APP_ADDR + 4);

    if (msp == 0xFFFFFFFFUL) return 0;                 /* 空 Flash */
    if (msp < SRAM_START || msp > SRAM_END) return 0;  /* 栈顶不在 RAM */
    if ((msp & 0x7UL) != 0) return 0;                  /* 栈顶未 8 字节对齐 */
    if ((reset & 1UL) == 0) return 0;                  /* 复位向量 Thumb 位须为 1 */
    if (reset < APP_ADDR || reset > APP_END_ADDR) return 0; /* 复位向量落在 APP 区 */

    return 1;
}
