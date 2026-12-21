#include "ota_proto.h"
#include "usart1.h"
#include <string.h>

/* Frame wire format:
 * A5 5A | VER | CMD | SEQ_LE16 | LEN_LE16 | PAYLOAD | CRC16_LE
 * CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, xorout=0.
 * CRC covers VER through PAYLOAD (6 + LEN bytes). Total = 10 + LEN.
 */
static uint8_t s_rx[OTA_MAX_FRAME];
static uint16_t s_used, s_expected;
static OTA_Frame s_ready;
static uint8_t s_frame_ready;
static uint8_t s_waiting_ack;
static uint16_t s_wait_seq;
static uint8_t s_wait_cmd;
static uint8_t s_ack_received, s_ack_status;
static uint8_t s_tx_frame[OTA_MAX_FRAME];
static uint16_t s_tx_len;

uint16_t OTA_CRC16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    while (length--) {
        uint8_t i;
        crc ^= (uint16_t)(*data++) << 8;
        for (i = 0; i < 8u; i++)
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint8_t build_frame(uint8_t cmd, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    uint16_t crc;
    if (len > OTA_MAX_PAYLOAD || (len && payload == 0)) return 0;
    s_tx_frame[0] = OTA_SOF0; s_tx_frame[1] = OTA_SOF1;
    s_tx_frame[2] = OTA_PROTO_VERSION; s_tx_frame[3] = cmd;
    s_tx_frame[4] = (uint8_t)seq; s_tx_frame[5] = (uint8_t)(seq >> 8);
    s_tx_frame[6] = (uint8_t)len; s_tx_frame[7] = (uint8_t)(len >> 8);
    if (len) memcpy(&s_tx_frame[8], payload, len);
    crc = OTA_CRC16(&s_tx_frame[2], (uint16_t)(6u + len));
    s_tx_frame[8u + len] = (uint8_t)crc;
    s_tx_frame[9u + len] = (uint8_t)(crc >> 8);
    s_tx_len = (uint16_t)(10u + len);
    return 1;
}

void OTA_Init(void)
{
    s_used = s_expected = 0; s_frame_ready = 0;
    s_waiting_ack = s_ack_received = 0;
    s_tx_len = 0;
}

static void parser_byte(uint8_t b)
{
    uint16_t len, got, calc;
    if (s_used == 0u) { if (b == OTA_SOF0) s_rx[s_used++] = b; return; }
    if (s_used == 1u) { if (b == OTA_SOF1) s_rx[s_used++] = b; else s_used = 0; return; }
    if (s_used >= OTA_MAX_FRAME) { s_used = s_expected = 0; return; }
    s_rx[s_used++] = b;
    if (s_used == 8u) {
        len = (uint16_t)s_rx[6] | ((uint16_t)s_rx[7] << 8);
        if (len > OTA_MAX_PAYLOAD) { s_used = s_expected = 0; return; }
        s_expected = (uint16_t)(10u + len);
    }
    if (s_expected && s_used == s_expected) {
        len = (uint16_t)s_rx[6] | ((uint16_t)s_rx[7] << 8);
        got = (uint16_t)s_rx[8u + len] | ((uint16_t)s_rx[9u + len] << 8);
        calc = OTA_CRC16(&s_rx[2], (uint16_t)(6u + len));
        if (s_rx[2] == OTA_PROTO_VERSION && got == calc) {
            uint8_t cmd = s_rx[3];
            uint16_t seq = (uint16_t)s_rx[4] | ((uint16_t)s_rx[5] << 8);
            if (cmd == OTA_CMD_ACK && len == 2u) {
                if (s_waiting_ack && seq == s_wait_seq && s_rx[8] == s_wait_cmd) {
                    s_ack_status = s_rx[9]; s_ack_received = 1;
                }
            } else if (!s_frame_ready) {
                s_ready.version = s_rx[2]; s_ready.command = cmd;
                s_ready.sequence = seq; s_ready.length = len;
                if (len) memcpy(s_ready.payload, &s_rx[8], len);
                s_frame_ready = 1;
            }
        }
        s_used = s_expected = 0;
    }
}

void OTA_Poll(void)
{
    uint8_t b;
    while (USART1_Available()) {
        if (USART1_ReadByte(&b)) parser_byte(b); else break;
    }
}

uint8_t OTA_GetFrame(OTA_Frame *frame)
{
    if (!frame || !s_frame_ready) return 0;
    *frame = s_ready; s_frame_ready = 0; return 1;
}

uint8_t OTA_SendRequest(uint8_t command, uint16_t sequence, const uint8_t *payload, uint16_t length)
{
    if (s_waiting_ack || USART1_TxBusy()) return 0;
    if (!build_frame(command, sequence, payload, length)) return 0;
    s_wait_seq = sequence; s_wait_cmd = command;
    s_ack_received = 0; s_waiting_ack = 1;
    USART1_Send(s_tx_frame, s_tx_len);
    return 1;
}

uint8_t OTA_WaitAck(uint16_t timeout_ms, uint8_t retry_count, uint8_t *status)
{
    uint16_t attempt;
    uint16_t attempts = (uint16_t)retry_count + 1u;
    for (attempt = 0u; attempt < attempts; ++attempt) {
        uint16_t t;
        if (attempt) {
            while (USART1_TxBusy()) { }
            USART1_Send(s_tx_frame, s_tx_len);
        }
        for (t = 0; t < timeout_ms; t++) {
            OTA_Poll();
            if (s_ack_received) {
                if (status) *status = s_ack_status;
                s_waiting_ack = 0; s_ack_received = 0;
                return 1;
            }
            /* 1 ms approximate delay; replace with project SysTick delay if available. */
            { volatile uint32_t d = 7200u; while (d--) { } }
        }
    }
    s_waiting_ack = 0;
    return 0;
}

void OTA_SendAck(uint16_t sequence, uint8_t original_command, uint8_t status)
{
    uint8_t p[2];
    if (USART1_TxBusy()) return;
    p[0] = original_command; p[1] = status;
    if (build_frame(OTA_CMD_ACK, sequence, p, 2u)) USART1_Send(s_tx_frame, s_tx_len);
}
