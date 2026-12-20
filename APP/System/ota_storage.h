#ifndef __OTA_STORAGE_H
#define __OTA_STORAGE_H
#include <stdint.h>
typedef enum {
    OTA_STORE_OK=0, OTA_STORE_STATE=1, OTA_STORE_RANGE=2,
    OTA_STORE_FLASH=3, OTA_STORE_VERIFY=4, OTA_STORE_CRC=5
} OTA_StoreStatus;
#define OTA_STAGE_ADDR       0x000000UL
#define OTA_META_ADDR        0x7F1000UL
#define OTA_APP_MAX_SIZE     0x0000C000UL
#define OTA_META_MAGIC       0x4F544131UL /* "OTA1" */
void OTA_Storage_Init(void);
OTA_StoreStatus OTA_Storage_Begin(uint32_t image_size, uint32_t image_crc32);
OTA_StoreStatus OTA_Storage_Write(uint32_t offset, const uint8_t *data, uint16_t len);
OTA_StoreStatus OTA_Storage_End(uint32_t image_size, uint32_t image_crc32);
OTA_StoreStatus OTA_Storage_Abort(void);
uint32_t OTA_Storage_Received(void);
uint32_t OTA_CRC32_Update(uint32_t crc, const uint8_t *data, uint32_t len);
#endif
