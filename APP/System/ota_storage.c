#include "ota_storage.h"
#include "w25q64.h"
#include <string.h>

#define OTA_CHUNK_MAX 188u
#define OTA_READBACK_MAX 188u
static uint32_t s_size, s_expected_crc, s_received;
static uint8_t s_active;
static uint8_t s_verify[OTA_READBACK_MAX];

uint32_t OTA_CRC32_Update(uint32_t crc, const uint8_t *data, uint32_t len)
{
    uint32_t i; uint8_t b;
    while (len--) {
        crc ^= *data++;
        for (i=0; i<8u; ++i) {
            b=(uint8_t)(crc & 1u);
            crc >>= 1;
            if (b) crc ^= 0xEDB88320UL;
        }
    }
    return crc;
}
void OTA_Storage_Init(void) { s_size=0; s_expected_crc=0; s_received=0; s_active=0; }

OTA_StoreStatus OTA_Storage_Begin(uint32_t size, uint32_t crc)
{
    uint32_t a;
    if (size==0u || size>OTA_APP_MAX_SIZE) return OTA_STORE_RANGE;
    s_active=0;
    /* Invalidate any previous manifest before touching the staging slot. */
    if (W25Q64_EraseSector(OTA_META_ADDR)!=W25Q64_OK) return OTA_STORE_FLASH;
    for (a=OTA_STAGE_ADDR; a<size; a+=W25Q64_SECTOR_SIZE)
        if (W25Q64_EraseSector(a)!=W25Q64_OK) return OTA_STORE_FLASH;
    s_size=size; s_expected_crc=crc; s_received=0; s_active=1;
    return OTA_STORE_OK;
}
OTA_StoreStatus OTA_Storage_Write(uint32_t offset, const uint8_t *data, uint16_t len)
{
    uint16_t n;
    if (!s_active) return OTA_STORE_STATE;
    if (!data || len==0u || len>OTA_CHUNK_MAX) return OTA_STORE_RANGE;
    if (offset!=s_received || offset>s_size || (uint32_t)len>s_size-offset) return OTA_STORE_RANGE;
    if (W25Q64_Write(OTA_STAGE_ADDR+offset,data,len)!=W25Q64_OK) return OTA_STORE_FLASH;
    if (W25Q64_Read(OTA_STAGE_ADDR+offset,s_verify,len)!=W25Q64_OK) return OTA_STORE_FLASH;
    for (n=0;n<len;n++) if (s_verify[n]!=data[n]) return OTA_STORE_VERIFY;
    s_received += len;
    return OTA_STORE_OK;
}
OTA_StoreStatus OTA_Storage_End(uint32_t size, uint32_t crc)
{
    uint8_t buf[256]; uint32_t off=0, c=0xFFFFFFFFUL, n;
    uint8_t meta[16];
    if (!s_active || size!=s_size || crc!=s_expected_crc || s_received!=s_size) return OTA_STORE_STATE;
    while (off<size) {
        n=size-off; if (n>sizeof(buf)) n=sizeof(buf);
        if (W25Q64_Read(OTA_STAGE_ADDR+off,buf,n)!=W25Q64_OK) return OTA_STORE_FLASH;
        c=OTA_CRC32_Update(c,buf,n); off+=n;
    }
    c ^= 0xFFFFFFFFUL;
    if (c!=s_expected_crc) return OTA_STORE_CRC;
    /* Two-phase manifest commit: body first, magic last. A torn magic write is ignored by Bootloader. */
    meta[0]=(uint8_t)OTA_META_MAGIC; meta[1]=(uint8_t)(OTA_META_MAGIC>>8);
    meta[2]=(uint8_t)(OTA_META_MAGIC>>16); meta[3]=(uint8_t)(OTA_META_MAGIC>>24);
    meta[4]=(uint8_t)size; meta[5]=(uint8_t)(size>>8); meta[6]=(uint8_t)(size>>16); meta[7]=(uint8_t)(size>>24);
    meta[8]=(uint8_t)crc; meta[9]=(uint8_t)(crc>>8); meta[10]=(uint8_t)(crc>>16); meta[11]=(uint8_t)(crc>>24);
    meta[12]=(uint8_t)~crc; meta[13]=(uint8_t)(~crc>>8); meta[14]=(uint8_t)(~crc>>16); meta[15]=(uint8_t)(~crc>>24);
    if (W25Q64_Write(OTA_META_ADDR+4u,&meta[4],12u)!=W25Q64_OK) return OTA_STORE_FLASH;
    if (W25Q64_Read(OTA_META_ADDR+4u,s_verify,12u)!=W25Q64_OK || memcmp(&meta[4],s_verify,12u)!=0)
        return OTA_STORE_VERIFY;
    if (W25Q64_Write(OTA_META_ADDR,&meta[0],4u)!=W25Q64_OK) return OTA_STORE_FLASH;
    if (W25Q64_Read(OTA_META_ADDR,s_verify,16u)!=W25Q64_OK || memcmp(meta,s_verify,16u)!=0)
        return OTA_STORE_VERIFY;
    s_active=0;
    return OTA_STORE_OK;
}
OTA_StoreStatus OTA_Storage_Abort(void)
{
    s_active=0; s_received=0; s_size=0; s_expected_crc=0;
    if (W25Q64_EraseSector(OTA_META_ADDR)!=W25Q64_OK) return OTA_STORE_FLASH;
    return OTA_STORE_OK;
}
uint32_t OTA_Storage_Received(void) { return s_received; }
