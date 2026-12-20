#ifndef __JUMP_H
#define __JUMP_H

#include "stm32f10x.h"

#define APP_ADDR      0x08004000UL
#define APP_END_ADDR  0x0800FFFFUL
#define SRAM_START    0x20000000UL
#define SRAM_END      0x20005000UL   /* 20KB */

void    JumpToApp(uint32_t app_addr);
uint8_t App_IsValid(void);

#endif
