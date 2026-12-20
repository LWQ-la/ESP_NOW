#include "stm32f10x.h"
#include "w25q64.h"
#include "ota_proto.h"
#include "ota_storage.h"

#define APP_VECT_BASE 0x08004000UL
#define W25Q64_EXPECTED_JEDEC 0xEF4017UL

extern void USART1_Init(uint32_t baudrate);

volatile uint32_t g_frame_cnt = 0;
volatile uint8_t g_last_cmd_seen = 0;
volatile uint16_t g_last_seq_seen = 0;
volatile uint8_t g_last_ack_status = 0;
static uint16_t s_last_seq = 0xFFFFu;
static uint8_t s_last_cmd = 0xFFu;

static void delay_ms(volatile uint32_t n)
{
    while (n--) { volatile uint32_t i=7200u; while (i--) { } }
}
static void LED_Init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    GPIOC->CRH &= ~(0xFUL << 20);
    GPIOC->CRH |= (0x2UL << 20);
    GPIOC->ODR |= (1u << 13);
}
static void LED_On(void) { GPIOC->ODR &= ~(1u << 13); }
static void LED_Off(void) { GPIOC->ODR |= (1u << 13); }
static void LED_Toggle(void) { GPIOC->ODR ^= (1u << 13); }

static uint8_t OTA_MapStoreStatus(OTA_StoreStatus st)
{
    if (st == OTA_STORE_OK) return OTA_STATUS_OK;
    if (st == OTA_STORE_STATE) return OTA_STATUS_BAD_STATE;
    if (st == OTA_STORE_RANGE) return OTA_STATUS_BAD_LENGTH;
    if (st == OTA_STORE_CRC) return OTA_STATUS_BAD_CRC;
    return OTA_STATUS_FLASH_ERROR;
}

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void OTA_Service(void)
{
    OTA_Frame f;
    OTA_Poll();
    while (OTA_GetFrame(&f)) {
        uint8_t status = OTA_STATUS_OK;
        g_frame_cnt++;
        g_last_cmd_seen = f.command;
        g_last_seq_seen = f.sequence;
        if ((f.sequence == s_last_seq) && (f.command == s_last_cmd)) {
            g_last_ack_status = OTA_STATUS_OK;
            OTA_SendAck(f.sequence, f.command, OTA_STATUS_OK);
            continue;
        }
        switch (f.command) {
        case OTA_CMD_HELLO:
        case OTA_CMD_QUERY:
            if (f.length != 0u) status = OTA_STATUS_BAD_LENGTH;
            break;
        case OTA_CMD_BEGIN:
            if (f.length != 8u) status = OTA_STATUS_BAD_LENGTH;
            else status = OTA_MapStoreStatus(OTA_Storage_Begin(get_le32(&f.payload[0]), get_le32(&f.payload[4])));
            break;
        case OTA_CMD_DATA:
            if (f.length < 5u) status = OTA_STATUS_BAD_LENGTH;
            else status = OTA_MapStoreStatus(OTA_Storage_Write(get_le32(&f.payload[0]), &f.payload[4], (uint16_t)(f.length-4u)));
            break;
        case OTA_CMD_END:
            if (f.length != 8u) status = OTA_STATUS_BAD_LENGTH;
            else status = OTA_MapStoreStatus(OTA_Storage_End(get_le32(&f.payload[0]), get_le32(&f.payload[4])));
            break;
        case OTA_CMD_ABORT:
            if (f.length != 0u) status = OTA_STATUS_BAD_LENGTH;
            else status = OTA_MapStoreStatus(OTA_Storage_Abort());
            break;
        default:
            status = OTA_STATUS_BAD_CMD;
            break;
        }
        g_last_ack_status = status;
        if (status == OTA_STATUS_OK) { s_last_seq = f.sequence; s_last_cmd = f.command; }
        OTA_SendAck(f.sequence, f.command, status);
    }
}

int main(void)
{
    uint32_t heartbeat = 0;
    SystemInit();
    SCB->VTOR = APP_VECT_BASE;
    __DSB(); __ISB();
    LED_Init();
    USART1_Init(115200u);
    OTA_Init();
    __enable_irq();

    /* 正式运行不再执行会擦写测试扇区的阶段5自检。仅探测器件，不修改外部Flash内容。 */
    W25Q64_Init();
    if (W25Q64_ReadJEDECID() != W25Q64_EXPECTED_JEDEC) {
        while (1) { LED_Toggle(); delay_ms(150u); }
    }
    OTA_Storage_Init();
    LED_On(); delay_ms(120u); LED_Off();

    while (1) {
        OTA_Service();
        if (++heartbeat >= 60000u) { heartbeat = 0u; LED_Toggle(); }
    }
}
