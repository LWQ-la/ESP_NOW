#ifndef __W25Q64_H
#define __W25Q64_H

#include "stm32f10x.h"
#include <stdint.h>

#define W25Q64_TOTAL_SIZE       (8UL * 1024UL * 1024UL)
#define W25Q64_PAGE_SIZE        256U
#define W25Q64_SECTOR_SIZE      4096UL
#define W25Q64_BLOCK_SIZE       65536UL

typedef enum
{
    W25Q64_OK = 0,
    W25Q64_ERROR = 1,
    W25Q64_TIMEOUT = 2,
    W25Q64_BUSY = 3,
    W25Q64_INVALID = 4
} W25Q64_Status;

void W25Q64_Init(void);
uint32_t W25Q64_ReadJEDECID(void); /* 24-bit: EF4017 */
W25Q64_Status W25Q64_Read(uint32_t addr, uint8_t *buf, uint32_t len);
W25Q64_Status W25Q64_PageProgram(uint32_t addr, const uint8_t *buf, uint16_t len);
W25Q64_Status W25Q64_Write(uint32_t addr, const uint8_t *buf, uint32_t len);
W25Q64_Status W25Q64_EraseSector(uint32_t addr);
W25Q64_Status W25Q64_EraseBlock64K(uint32_t addr);
W25Q64_Status W25Q64_EraseChip(void);
W25Q64_Status W25Q64_WaitBusy(uint32_t timeout_ms);
uint8_t W25Q64_ReadStatus1(void);

#endif
