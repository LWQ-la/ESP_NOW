/*
 * ESP-A: PC/CH340 <-> ESP-NOW bridge.
 * Target: ESP8266 Arduino Core 3.1.2 API, Arduino IDE 2.3.10.
 * UART0 is the USB-serial data channel; do not print debug text on Serial.
 */
#include <ESP8266WiFi.h>
#include <espnow.h>
#include <user_interface.h>

#define ESPNOW_CHANNEL 1
#define SOF0 0xA5
#define SOF1 0x5A
#define PROTO_VER 0x01
#define MAX_PAYLOAD 192
#define MAX_FRAME (10 + MAX_PAYLOAD)

/* Replace with ESP-B station MAC printed by ESP_MAC_Read.ino */
uint8_t peerMac[6] = {0xAA,0xBB,0xCC,0x11,0x22,0x33};

uint8_t parser[MAX_FRAME];
uint16_t used = 0;
uint16_t expectedLen = 0;

uint16_t crc16(const uint8_t *p, uint16_t n) {
  uint16_t crc = 0xFFFF;
  while (n--) {
    crc ^= (uint16_t)(*p++) << 8;
    for (uint8_t i=0;i<8;i++)
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

bool validFrame(const uint8_t *p, uint16_t n) {
  if (n < 10 || n > MAX_FRAME || p[0] != SOF0 || p[1] != SOF1 || p[2] != PROTO_VER) return false;
  uint16_t len = (uint16_t)p[6] | ((uint16_t)p[7] << 8);
  if (len > MAX_PAYLOAD || n != 10 + len) return false;
  uint16_t got = (uint16_t)p[8+len] | ((uint16_t)p[9+len] << 8);
  return got == crc16(&p[2], 6 + len);
}

void resetParser() { used = 0; expectedLen = 0; }

void onSerialByte(uint8_t b) {
  if (used == 0) { if (b == SOF0) parser[used++] = b; return; }
  if (used == 1) { if (b == SOF1) parser[used++] = b; else resetParser(); return; }
  if (used >= MAX_FRAME) { resetParser(); return; }
  parser[used++] = b;
  if (used == 8) {
    uint16_t len = (uint16_t)parser[6] | ((uint16_t)parser[7] << 8);
    if (len > MAX_PAYLOAD) { resetParser(); return; }
    expectedLen = 10 + len;
  }
  if (expectedLen && used == expectedLen) {
    if (validFrame(parser, used)) {
      /* The host uses stop-and-wait; STM32's application ACK returns via ESP-B. */
      esp_now_send(peerMac, parser, used);
    }
    resetParser();
  }
}

void onRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
  (void)mac;
  if (validFrame(data, len)) Serial.write(data, len);  // response frame back to PC
}

void onSent(uint8_t *mac, uint8_t status) {
  (void)mac; (void)status;
  /* MAC-layer send status is not the STM32 application ACK. */
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(ESPNOW_CHANNEL);
  if (esp_now_init() != 0) {
    /* No Serial diagnostics: Serial is the binary host link. */
    while (true) delay(1000);
  }
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  if (esp_now_add_peer(peerMac, ESP_NOW_ROLE_COMBO, ESPNOW_CHANNEL, NULL, 0) != 0) {
    while (true) delay(1000);
  }
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
}

void loop() {
  while (Serial.available()) onSerialByte((uint8_t)Serial.read());
}
