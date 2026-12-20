#include "ota_installer.h"
#include "w25q64.h"
#include "stm32f10x_flash.h"
#include <stdint.h>

#define OTA_STAGE_ADDR       0x000000UL
#define OTA_META_ADDR        0x7F1000UL
#define OTA_META_MAGIC       0x4F544131UL
#define APP_BASE             0x08004000UL
#define APP_LIMIT            0x08010000UL
#define APP_CAPACITY         (APP_LIMIT-APP_BASE)
#define FLASH_PAGE_BYTES     1024UL

static uint8_t s_buf[256];

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n)
{
    uint32_t i; uint8_t b;
    while (n--) {
        crc ^= *p++;
        for (i=0;i<8u;i++) { b=(uint8_t)(crc&1u); crc>>=1; if (b) crc^=0xEDB88320UL; }
    }
    return crc;
}
static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24);
}
static uint8_t read_crc_stage(uint32_t size, uint32_t *out)
{
    uint32_t off=0, c=0xFFFFFFFFUL, n;
    while (off<size) {
        n=size-off; if (n>sizeof(s_buf)) n=sizeof(s_buf);
        if (W25Q64_Read(OTA_STAGE_ADDR+off,s_buf,n)!=W25Q64_OK) return 0;
        c=crc32_update(c,s_buf,n); off+=n;
    }
    *out=c^0xFFFFFFFFUL; return 1;
}
static uint8_t read_crc_internal(uint32_t size, uint32_t *out)
{
    uint32_t off=0, c=0xFFFFFFFFUL, n, i;
    const uint8_t *p=(const uint8_t *)APP_BASE;
    while (off<size) {
        n=size-off; if (n>sizeof(s_buf)) n=sizeof(s_buf);
        for (i=0;i<n;i++) s_buf[i]=p[off+i];
        c=crc32_update(c,s_buf,n); off+=n;
    }
    *out=c^0xFFFFFFFFUL; return 1;
}

uint8_t OTA_InstallIfPending(void)
{
    uint8_t meta[16];
    uint32_t magic,size,crc,inv,calc,addr,off,n,i;
    uint8_t result=2;
    W25Q64_Init();
    if (W25Q64_ReadJEDECID()!=0xEF4017UL) return 2;
    if (W25Q64_Read(OTA_META_ADDR,meta,sizeof(meta))!=W25Q64_OK) return 2;
    magic=get_le32(&meta[0]);
    if (magic!=OTA_META_MAGIC) return 0; /* no committed update */
    size=get_le32(&meta[4]); crc=get_le32(&meta[8]); inv=get_le32(&meta[12]);
    if (size==0u || size>APP_CAPACITY || inv!=~crc) return 2;
    if (!read_crc_stage(size,&calc) || calc!=crc) return 2;

    FLASH_Unlock();
    FLASH_ClearFlag(FLASH_FLAG_EOP | FLASH_FLAG_PGERR | FLASH_FLAG_WRPRTERR);
    for (addr=APP_BASE; addr<APP_LIMIT; addr+=FLASH_PAGE_BYTES) {
        if (FLASH_ErasePage(addr)!=FLASH_COMPLETE) goto done;
    }

    off=0;
    while (off<size) {
        n=size-off; if (n>sizeof(s_buf)) n=sizeof(s_buf);
        if (W25Q64_Read(OTA_STAGE_ADDR+off,s_buf,n)!=W25Q64_OK) goto done;
        for (i=0;i<n;i+=2u) {
            uint16_t half=(uint16_t)s_buf[i];
            if ((i+1u)<n) half|=(uint16_t)s_buf[i+1u]<<8;
            else if ((off+n)==size) half|=0xFF00u;
            else goto done;
            if (FLASH_ProgramHalfWord(APP_BASE+off+i,half)!=FLASH_COMPLETE) goto done;
        }
        off+=n;
    }
    if (!read_crc_internal(size,&calc) || calc!=crc) goto done;
    /* Verify vector table before clearing the only recovery copy. */
    {
        uint32_t msp=*(volatile uint32_t *)APP_BASE;
        uint32_t reset=*(volatile uint32_t *)(APP_BASE+4u);
        if (msp<0x20000000UL || msp>0x20005000UL || (msp&7u) ||
            !(reset&1u) || reset<APP_BASE || reset>=APP_LIMIT) goto done;
    }
    FLASH_Lock();
    if (W25Q64_EraseSector(OTA_META_ADDR)!=W25Q64_OK) return 2;
    return 1;

done:
    FLASH_Lock();
    return result;
}
