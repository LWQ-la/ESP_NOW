#include "w25q64.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_spi.h"

#define W25_CS_PORT GPIOA
#define W25_CS_PIN  GPIO_Pin_4
#define W25_CS_LOW()  GPIO_ResetBits(W25_CS_PORT, W25_CS_PIN)
#define W25_CS_HIGH() GPIO_SetBits(W25_CS_PORT, W25_CS_PIN)

#define CMD_WRITE_ENABLE   0x06u
#define CMD_READ_STATUS1   0x05u
#define CMD_READ_DATA      0x03u
#define CMD_PAGE_PROGRAM   0x02u
#define CMD_SECTOR_ERASE   0x20u
#define CMD_BLOCK_ERASE64  0xD8u
#define CMD_CHIP_ERASE     0xC7u
#define CMD_JEDEC_ID       0x9Fu
#define SPI_TIMEOUT_COUNT  1000000UL

/* 每次 SPI 字节传输均返回状态，避免把超时误当成有效的 0xFF 数据。 */
static W25Q64_Status SPI1_Transfer(uint8_t tx, uint8_t *rx)
{
    uint32_t timeout;
    timeout = SPI_TIMEOUT_COUNT;
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET) {
        if (timeout-- == 0u) return W25Q64_TIMEOUT;
    }
    SPI_I2S_SendData(SPI1, tx);
    timeout = SPI_TIMEOUT_COUNT;
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET) {
        if (timeout-- == 0u) return W25Q64_TIMEOUT;
    }
    if (rx != 0) *rx = (uint8_t)SPI_I2S_ReceiveData(SPI1);
    else (void)SPI_I2S_ReceiveData(SPI1);
    return W25Q64_OK;
}

static W25Q64_Status SPI1_WaitIdle(void)
{
    uint32_t timeout = SPI_TIMEOUT_COUNT;
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) == SET) {
        if (timeout-- == 0u) return W25Q64_TIMEOUT;
    }
    return W25Q64_OK;
}

static W25Q64_Status W25Q64_ReadStatus1Internal(uint8_t *value)
{
    W25Q64_Status st;
    if (value == 0) return W25Q64_INVALID;
    W25_CS_LOW();
    st = SPI1_Transfer(CMD_READ_STATUS1, 0);
    if (st == W25Q64_OK) st = SPI1_Transfer(0xFFu, value);
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    return st;
}

static W25Q64_Status W25Q64_WriteEnable(void)
{
    W25Q64_Status st;
    uint8_t status;
    W25_CS_LOW();
    st = SPI1_Transfer(CMD_WRITE_ENABLE, 0);
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    if (st != W25Q64_OK) return st;
    st = W25Q64_ReadStatus1Internal(&status);
    if (st != W25Q64_OK) return st;
    return ((status & 0x02u) != 0u) ? W25Q64_OK : W25Q64_ERROR;
}

static W25Q64_Status W25Q64_SendAddress(uint32_t addr)
{
    W25Q64_Status st;
    st = SPI1_Transfer((uint8_t)(addr >> 16), 0);
    if (st == W25Q64_OK) st = SPI1_Transfer((uint8_t)(addr >> 8), 0);
    if (st == W25Q64_OK) st = SPI1_Transfer((uint8_t)addr, 0);
    return st;
}

void W25Q64_Init(void)
{
    GPIO_InitTypeDef gpio;
    SPI_InitTypeDef spi;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_SPI1, ENABLE);
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);
    gpio.GPIO_Pin = W25_CS_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(W25_CS_PORT, &gpio);
    W25_CS_HIGH();
    SPI_I2S_DeInit(SPI1);
    SPI_StructInit(&spi);
    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_Low;
    spi.SPI_CPHA = SPI_CPHA_1Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_4;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial = 7;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

uint8_t W25Q64_ReadStatus1(void)
{
    uint8_t value = 0xFFu;
    (void)W25Q64_ReadStatus1Internal(&value);
    return value; /* 仅兼容旧接口；内部读写流程使用带状态的私有函数。 */
}

W25Q64_Status W25Q64_WaitBusy(uint32_t timeout_ms)
{
    uint32_t budget;
    uint8_t status;
    /* 饱和乘法避免溢出；每毫秒约1000次状态轮询，不是精确毫秒计时器。 */
    if (timeout_ms > (0xFFFFFFFFUL / 1000UL)) budget = 0xFFFFFFFFUL;
    else budget = timeout_ms * 1000UL;
    do {
        W25Q64_Status st = W25Q64_ReadStatus1Internal(&status);
        if (st != W25Q64_OK) return st;
        if ((status & 0x01u) == 0u) return W25Q64_OK;
        if (budget == 0UL) return W25Q64_TIMEOUT;
        --budget;
    } while (1);
}

uint32_t W25Q64_ReadJEDECID(void)
{
    uint8_t m=0xFFu, t=0xFFu, c=0xFFu;
    W25Q64_Status st;
    W25_CS_LOW();
    st = SPI1_Transfer(CMD_JEDEC_ID, 0);
    if (st == W25Q64_OK) st = SPI1_Transfer(0xFFu, &m);
    if (st == W25Q64_OK) st = SPI1_Transfer(0xFFu, &t);
    if (st == W25Q64_OK) st = SPI1_Transfer(0xFFu, &c);
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    if (st != W25Q64_OK) return 0xFFFFFFFFUL;
    return ((uint32_t)m << 16) | ((uint32_t)t << 8) | c;
}

W25Q64_Status W25Q64_Read(uint32_t addr, uint8_t *buf, uint32_t len)
{
    uint32_t i;
    uint8_t value;
    W25Q64_Status st;
    if ((buf == 0) || (len == 0u) || (addr >= W25Q64_TOTAL_SIZE) ||
        (len > (W25Q64_TOTAL_SIZE - addr))) return W25Q64_INVALID;
    st = W25Q64_WaitBusy(3000u);
    if (st != W25Q64_OK) return st;
    W25_CS_LOW();
    st = SPI1_Transfer(CMD_READ_DATA, 0);
    if (st == W25Q64_OK) st = W25Q64_SendAddress(addr);
    for (i=0; (i<len) && (st==W25Q64_OK); ++i) {
        st = SPI1_Transfer(0xFFu, &value);
        if (st == W25Q64_OK) buf[i] = value;
    }
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    return st;
}

W25Q64_Status W25Q64_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len)
{
    uint16_t i;
    W25Q64_Status st;
    if ((buf == 0) || (len == 0u) || (len > W25Q64_PAGE_SIZE) ||
        ((addr & 0xFFu) + len > W25Q64_PAGE_SIZE) ||
        (addr >= W25Q64_TOTAL_SIZE) || ((uint32_t)len > W25Q64_TOTAL_SIZE-addr))
        return W25Q64_INVALID;
    st = W25Q64_WaitBusy(3000u);
    if (st != W25Q64_OK) return st;
    st = W25Q64_WriteEnable();
    if (st != W25Q64_OK) return st;
    W25_CS_LOW();
    st = SPI1_Transfer(CMD_PAGE_PROGRAM, 0);
    if (st == W25Q64_OK) st = W25Q64_SendAddress(addr);
    for (i=0; (i<len) && (st==W25Q64_OK); ++i) st = SPI1_Transfer(buf[i], 0);
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    if (st != W25Q64_OK) return st;
    return W25Q64_WaitBusy(500u);
}

W25Q64_Status W25Q64_Write(uint32_t addr, const uint8_t *buf, uint32_t len)
{
    uint32_t chunk;
    W25Q64_Status st;
    if ((buf == 0) || (len == 0u) || (addr >= W25Q64_TOTAL_SIZE) ||
        (len > W25Q64_TOTAL_SIZE-addr)) return W25Q64_INVALID;
    while (len != 0u) {
        chunk = W25Q64_PAGE_SIZE - (addr & 0xFFu);
        if (chunk > len) chunk = len;
        st = W25Q64_PageProgram(addr, buf, (uint16_t)chunk);
        if (st != W25Q64_OK) return st;
        addr += chunk; buf += chunk; len -= chunk;
    }
    return W25Q64_OK;
}

static W25Q64_Status W25Q64_EraseCommand(uint8_t command, uint32_t addr, uint32_t timeout_ms)
{
    W25Q64_Status st;
    st = W25Q64_WaitBusy(3000u);
    if (st != W25Q64_OK) return st;
    st = W25Q64_WriteEnable();
    if (st != W25Q64_OK) return st;
    W25_CS_LOW();
    st = SPI1_Transfer(command, 0);
    if (st == W25Q64_OK && command != CMD_CHIP_ERASE) st = W25Q64_SendAddress(addr);
    if (st == W25Q64_OK) st = SPI1_WaitIdle();
    W25_CS_HIGH();
    if (st != W25Q64_OK) return st;
    return W25Q64_WaitBusy(timeout_ms);
}

W25Q64_Status W25Q64_EraseSector(uint32_t addr)
{
    if (addr >= W25Q64_TOTAL_SIZE) return W25Q64_INVALID;
    addr &= ~(W25Q64_SECTOR_SIZE-1u);
    return W25Q64_EraseCommand(CMD_SECTOR_ERASE, addr, 3000u);
}
W25Q64_Status W25Q64_EraseBlock64K(uint32_t addr)
{
    if (addr >= W25Q64_TOTAL_SIZE) return W25Q64_INVALID;
    addr &= ~(W25Q64_BLOCK_SIZE-1u);
    return W25Q64_EraseCommand(CMD_BLOCK_ERASE64, addr, 10000u);
}
W25Q64_Status W25Q64_EraseChip(void)
{
    return W25Q64_EraseCommand(CMD_CHIP_ERASE, 0u, 120000u);
}
