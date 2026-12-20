/*
 * ESP-B: ESP-NOW <-> STM32 USART1 bridge.
 * UART0 GPIO1(TX) -> STM32 PA10(RX); GPIO3(RX) <- STM32 PA9(TX).
 * Do not use Serial Monitor while connected to STM32.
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

/* Replace with ESP-A station MAC printed by ESP_MAC_Read.ino */
uint8_t peerMac[6] = {0xec, 0xfa, 0xbc, 0x65, 0x1c, 0xdd};

volatile bool rxPending = false;
volatile uint8_t rxLength = 0;
uint8_t radioRx[MAX_FRAME];
uint8_t uartParser[MAX_FRAME];
uint16_t uartUsed = 0;
uint16_t uartExpected = 0;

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

void resetUartParser() { uartUsed = 0; uartExpected = 0; }

void onRecv(uint8_t *mac, uint8_t *data, uint8_t len) {
  (void)mac;
  if (len > MAX_FRAME || len < 10 || rxPending) return;
  memcpy(radioRx, data, len);
  rxLength = len;
  rxPending = true;
}

void onSent(uint8_t *mac, uint8_t status) {
  (void)mac; (void)status;
}

void onUartByte(uint8_t b) {
  if (uartUsed == 0) { if (b == SOF0) uartParser[uartUsed++] = b; return; }
  if (uartUsed == 1) { if (b == SOF1) uartParser[uartUsed++] = b; else resetUartParser(); return; }
  if (uartUsed >= MAX_FRAME) { resetUartParser(); return; }
  uartParser[uartUsed++] = b;
  if (uartUsed == 8) {
    uint16_t len = (uint16_t)uartParser[6] | ((uint16_t)uartParser[7] << 8);
    if (len > MAX_PAYLOAD) { resetUartParser(); return; }
    uartExpected = 10 + len;
  }
  if (uartExpected && uartUsed == uartExpected) {
    if (validFrame(uartParser, uartUsed))
      esp_now_send(peerMac, uartParser, uartUsed);  // forward STM32 response to ESP-A
    resetUartParser();
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setDebugOutput(false);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  wifi_set_channel(ESPNOW_CHANNEL);
  if (esp_now_init() != 0) while (true) delay(1000);
  esp_now_set_self_role(ESP_NOW_ROLE_COMBO);
  if (esp_now_add_peer(peerMac, ESP_NOW_ROLE_COMBO, ESPNOW_CHANNEL, NULL, 0) != 0)
    while (true) delay(1000);
  esp_now_register_send_cb(onSent);
  esp_now_register_recv_cb(onRecv);
}

void loop() {
  if (rxPending) {
    noInterrupts();
    uint8_t n = rxLength;
    rxPending = false;
    interrupts();

    if (validFrame(radioRx, n)) Serial.write(radioRx, n); // forward to STM32 UART
  }

  while (Serial.available()) onUartByte((uint8_t)Serial.read());
}
