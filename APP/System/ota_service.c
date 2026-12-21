#include "ota_service.h"
#include "ota_proto.h"
#include "ota_storage.h"

#define OTA_REPLAY_CACHE_SIZE 8u

typedef struct {
    uint8_t valid;
    uint8_t version;
    uint8_t command;
    uint16_t sequence;
    uint16_t length;
    uint8_t payload[OTA_MAX_PAYLOAD];
    uint8_t status;
} OTA_ReplayEntry;

static OTA_ReplayEntry s_replay[OTA_REPLAY_CACHE_SIZE];
static uint8_t s_replay_next;

static uint32_t get_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t find_replay(const OTA_Frame *frame)
{
    uint8_t i;
    uint16_t j;
    for (i = 0u; i < OTA_REPLAY_CACHE_SIZE; ++i) {
        if (!s_replay[i].valid || s_replay[i].sequence != frame->sequence ||
            s_replay[i].command != frame->command) continue;
        if (s_replay[i].version != frame->version || s_replay[i].length != frame->length)
            return -(int16_t)(i + 1u);
        for (j = 0u; j < frame->length; ++j) {
            if (s_replay[i].payload[j] != frame->payload[j])
                return -(int16_t)(i + 1u);
        }
        return (int16_t)(i + 1u);
    }
    return 0;
}

static void cache_request(const OTA_Frame *frame, uint8_t status)
{
    OTA_ReplayEntry *entry = &s_replay[s_replay_next];
    uint16_t i;
    entry->valid = 1u;
    entry->version = frame->version;
    entry->command = frame->command;
    entry->sequence = frame->sequence;
    entry->length = frame->length;
    for (i = 0u; i < frame->length; ++i) entry->payload[i] = frame->payload[i];
    entry->status = status;
    s_replay_next++;
    if (s_replay_next >= OTA_REPLAY_CACHE_SIZE) s_replay_next = 0u;
}

static uint8_t map_store_status(OTA_StoreStatus status)
{
    switch (status) {
    case OTA_STORE_OK:    return OTA_STATUS_OK;
    case OTA_STORE_STATE: return OTA_STATUS_BAD_STATE;
    case OTA_STORE_RANGE: return OTA_STATUS_BAD_LENGTH;
    case OTA_STORE_CRC:   return OTA_STATUS_BAD_CRC;
    default:              return OTA_STATUS_FLASH_ERROR;
    }
}

static uint8_t process_frame(const OTA_Frame *frame)
{
    switch (frame->command) {
    case OTA_CMD_HELLO:
    case OTA_CMD_QUERY:
        return (frame->length == 0u) ? OTA_STATUS_OK : OTA_STATUS_BAD_LENGTH;

    case OTA_CMD_BEGIN:
        if (frame->length != 8u) return OTA_STATUS_BAD_LENGTH;
        return map_store_status(OTA_Storage_Begin(get_le32(&frame->payload[0]),
                                                  get_le32(&frame->payload[4])));

    case OTA_CMD_DATA:
        if (frame->length < 5u) return OTA_STATUS_BAD_LENGTH;
        return map_store_status(OTA_Storage_Write(get_le32(&frame->payload[0]),
                                                  &frame->payload[4],
                                                  (uint16_t)(frame->length - 4u)));

    case OTA_CMD_END:
        if (frame->length != 8u) return OTA_STATUS_BAD_LENGTH;
        return map_store_status(OTA_Storage_End(get_le32(&frame->payload[0]),
                                                get_le32(&frame->payload[4])));

    case OTA_CMD_ABORT:
        if (frame->length != 0u) return OTA_STATUS_BAD_LENGTH;
        return map_store_status(OTA_Storage_Abort());

    default:
        return OTA_STATUS_BAD_CMD;
    }
}

void OTA_Service_Init(void)
{
    uint8_t i;
    OTA_Init();
    OTA_Storage_Init();
    s_replay_next = 0u;
    for (i = 0u; i < OTA_REPLAY_CACHE_SIZE; ++i) s_replay[i].valid = 0u;
}

void OTA_Service_Poll(void)
{
    OTA_Frame frame;
    OTA_Poll();
    while (OTA_GetFrame(&frame)) {
        int16_t replay_index;
        uint8_t status;

        replay_index = find_replay(&frame);
        if (replay_index > 0) {
            status = s_replay[(uint8_t)(replay_index - 1)].status;
        } else if (replay_index < 0) {
            status = OTA_STATUS_BAD_STATE;
        } else {
            status = process_frame(&frame);
            cache_request(&frame, status);
        }
        OTA_SendAck(frame.sequence, frame.command, status);
    }
}
