#include "stm32f10x.h"                  // Device header
#include "usart1.h"
#include "dma.h"
#include "jump.h"
#include "ota_installer.h"

/* ---------- 板载 LED：F103C8 为 PC13，低电平点亮 ---------- */
static void LED_GPIO_Init(void)
{
    GPIO_InitTypeDef g;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_StructInit(&g);
    g.GPIO_Pin   = GPIO_Pin_13;
    g.GPIO_Speed = GPIO_Speed_2MHz;
    g.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &g);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}
static void LED_On   (void) { GPIO_ResetBits(GPIOC, GPIO_Pin_13); }
static void LED_Off  (void) { GPIO_SetBits(GPIOC, GPIO_Pin_13); }
static void LED_Toggle(void){ GPIOC->ODR ^= GPIO_Pin_13; }
static void delay_ms(uint32_t ms)
{
    volatile uint32_t n;
    while (ms--) { for (n = 0; n < 720u; n++) { } }
}

/* ---------- Bootloader 自发自收测试帧（沿用你已通过的那版） ---------- */
static const uint8_t tx_frame[] = "BOOTOK\r\n";
#define TX_LEN  (sizeof(tx_frame) - 1u)

/* ---------- Watch 判据变量 ---------- */
volatile uint8_t  tx_done   = 0;   /* 项7：Bootloader DMA TX TC 中断 */
volatile uint16_t rx_count  = 0;   /* 项6：收回字节数 */
volatile uint8_t  loop_pass = 0;   /* 项5/6/7：Bootloader 侧回环通过 */
volatile uint8_t  app_valid = 0;   /* App_IsValid() 结果 */
volatile uint8_t  jumped    = 0;   /* 1 = 已执行 JumpToApp（正常不再返回） */
volatile uint8_t  ota_install_result = 0; /* 阶段7：0无待安装，1安装成功，2安装失败 */

/* ================= Bootloader 主流程 =================
 * 顺序：先自证 Bootloader 串口驱动 OK -> 校验 APP -> 跳转。
 * LED 语义：
 *   上电短亮一次            = Bootloader 跑起来了
 *   回环通过后快闪几        = 正在主动跳 APP（短暂窗口，可看到）
 *   进入 while(1) 后常亮    = APP 无效，停在 Bootloader（应报故障）
 * 跳转成功后 LED 由 APP 接管（APP 里是超快闪），不再是本节奏。
 * ====================================================== */
int main(void)
{
    uint8_t  b;
    uint16_t i;

    SystemInit();
    LED_GPIO_Init();
    USART1_Init(115200u);

    LED_On(); delay_ms(120); LED_Off();       /* 上电指示 */

    /* 阶段7：若 W25Q64 中存在已提交镜像，先安装并回读 CRC 校验。
       安装失败时绝不跳转到可能已被擦写的 APP，停留在 Bootloader。 */
    {
        ota_install_result = OTA_InstallIfPending();
        if (ota_install_result == 2u) {
            while (1) { LED_Toggle(); delay_ms(2000); }
        }
    }

    /* --- A. 自证 Bootloader 侧 USART1+DMA 通路正常（复用你已通过逻辑） --- */
    USART1_Send(tx_frame, TX_LEN);
    while (USART1_TxBusy()) { }
    tx_done = 1;
    delay_ms(20);
    loop_pass = 1;
    for (i = 0; i < TX_LEN; i++) {
        if (!USART1_ReadByte(&b)) { loop_pass = 0; break; }
        if (b != tx_frame[i])     { loop_pass = 0; break; }
    }
    rx_count = i;

    /* --- B. 校验 APP 镜像 --- */
    app_valid = App_IsValid();

    /* --- C. 跳转决策 --- */
    if (app_valid)
    {
        /* 跳转前给一个"快闪窗口"，让你在板上看到 Bootloader 主动跳了。
         * 之后 JumpToApp 里会停 SysTick、关 USART/DMA、清 NVIC、设 VTOR 再跳。*/
        for (i = 0; i < 6; i++) { LED_Toggle(); delay_ms(150); }

        jumped = 1;                 /* 正常执行不到下一行，仅 Watch 可见 */
        JumpToApp(APP_ADDR);        /* 不返回 */
    }

    /* --- D. APP 无效 / 校验失败：留在 Bootloader，常亮报错 --- */
    while (1) {
        LED_On();                   /* APP 无效 -> 常亮（区别于 APP 的快闪）*/
    }
}

/* ================================================================
 *  Watch 判读（Run 后 Halt）：
 *    loop_pass==1  -> Bootloader 自身 USART1+DMA 通路 OK（前置条件成立）
 *    app_valid ==1 -> APP 向量表/栈顶/复位向量合法
 *    jumped     ==1 -> 已发起跳转
 *  现象判读：
 *    "快闪几下一停" 之后板子开始"超快闪" -> 已跳进 APP，跳转成功
 *    一直常亮(本文件 D 段)               -> APP 没烧/地址不对/App_IsValid 失败
 *  若 Bootloader 都进不来：查 IROM1=0x08000000、SystemInit 后主频。
 * ================================================================ */

