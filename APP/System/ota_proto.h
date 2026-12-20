#ifndef __OTA_PROTO_H
#define __OTA_PROTO_H
#include <stdint.h>

#define OTA_SOF0              0xA5u
#define OTA_SOF1              0x5Au
#define OTA_PROTO_VERSION     0x01u
#define OTA_MAX_PAYLOAD       192u
#define OTA_MAX_FRAME         (10u + OTA_MAX_PAYLOAD)
#define OTA_ACK_TIMEOUT_MS    1000u
#define OTA_RETRY_MAX         5u

typedef enum {
    OTA_CMD_HELLO      = 0x01,
    OTA_CMD_BEGIN      = 0x10,
    OTA_CMD_DATA       = 0x11,
    OTA_CMD_END        = 0x12,
    OTA_CMD_QUERY      = 0x13,
    OTA_CMD_ABORT      = 0x14,
    OTA_CMD_ACK        = 0x7F
} OTA_Command;

typedef enum {
    OTA_STATUS_OK          = 0x00,
    OTA_STATUS_BAD_CMD     = 0x01,
    OTA_STATUS_BAD_LENGTH  = 0x02,
    OTA_STATUS_BAD_CRC     = 0x03,
    OTA_STATUS_BAD_STATE   = 0x04,
    OTA_STATUS_BUSY        = 0x05,
    OTA_STATUS_FLASH_ERROR = 0x06
} OTA_Status;

typedef struct {
    uint8_t  version;
    uint8_t  command;
    uint16_t sequence;
    uint16_t length;
    uint8_t  payload[OTA_MAX_PAYLOAD];
} OTA_Frame;

void OTA_Init(void);
void OTA_Poll(void); /* call frequently from main loop; never from ISR */
uint16_t OTA_CRC16(const uint8_t *data, uint16_t length);
uint8_t OTA_SendRequest(uint8_t command, uint16_t sequence,
                        const uint8_t *payload, uint16_t length);
uint8_t OTA_WaitAck(uint16_t timeout_ms, uint8_t retry_count,
                    uint8_t *status);
uint8_t OTA_GetFrame(OTA_Frame *frame);
void OTA_SendAck(uint16_t sequence, uint8_t original_command, uint8_t status);

#endif
