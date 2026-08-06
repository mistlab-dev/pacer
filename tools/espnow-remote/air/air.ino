/**
 * PACER ESP-NOW 机载端（飞机上的 ESP32 Mini / DevKit）— 双向
 *
 * 方向 1 (遥控下行): ESP-NOW 收 19B 遥控帧 → UART → STM32 USART3
 * 方向 2 (遥测上行): UART 收 STM32 USART3 遥测帧 (20B 0xAA 0xA5) → ESP-NOW 发回地面
 *
 * 接线 (ESP32 ↔ STM32 H743):
 *   ESP TX (GPIO17) → PD9 (USART3_RX)    遥控下行
 *   ESP RX (GPIO16) → PD8 (USART3_TX)    遥测上行
 *   GND             → GND
 *   3.3V            → 3.3V（勿用 5V 进 STM32 RX）
 *
 * ESP32 Mini 若无 16/17 引出，请改 UART_TX_PIN / UART_RX_PIN。
 */

#include <WiFi.h>
#include <esp_now.h>
#include "protocol.h"

#if __has_include("mac_config.h")
#include "mac_config.h"
#endif

/* 遥测帧头 (与 STM32 telemetry.h 一致) */
#define TELEM_FRAME_HDR1   0xAA
#define TELEM_FRAME_HDR2   0xA5
#define TELEM_FRAME_SIZE   20

/* 命令帧头: 0xAA 0x5A | len | text | XOR */
#define CMD_FRAME_HDR2      0x5A
#define CMD_FRAME_MAX       67

#ifndef UART_TX_PIN
#define UART_TX_PIN  17
#endif
#ifndef UART_RX_PIN
#define UART_RX_PIN  16
#endif

#ifdef PACER_GROUND_MAC
uint8_t groundMac[] = PACER_GROUND_MAC;
#else
uint8_t groundMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
#endif

static uint32_t rxCount = 0;      /* 收到的遥控帧 */
static uint32_t badCount = 0;
static uint32_t uartTx = 0;       /* 转发 STM32 的帧 (遥控+命令) */
static uint32_t cmdRx = 0;        /* 收到的命令帧 */
static uint32_t telemRx = 0;      /* 收到的遥测帧 */
static uint32_t telemTx = 0;      /* 回传地面的遥测帧 */
static uint32_t telemBad = 0;

/* 遥测上行缓冲 + 解析状态 */
static uint8_t  tbuf[TELEM_FRAME_SIZE];
static int      tidx = 0;

/* ================ 遥控下行: ESP-NOW → UART ================ */

static void handleRemoteFrame(const uint8_t *data, int len)
{
    /* 遥控帧 (0x55, 19B) 校验后转发 */
    if (len >= 2 && data[0] == PACER_FRAME_HDR1 && data[1] == PACER_FRAME_HDR2) {
        if (pacer_frame_valid(data, (size_t)len)) {
            size_t n = Serial2.write(data, PACER_FRAME_SIZE);
            if (n == PACER_FRAME_SIZE) uartTx++;
            rxCount++;
            return;
        }
        badCount++;
        return;
    }

    /* 命令帧 (0x5A): 直接转发, 由 STM32 校验执行 */
    if (len >= 3 && data[0] == PACER_FRAME_HDR1 && data[1] == CMD_FRAME_HDR2) {
        size_t n = Serial2.write(data, (size_t)len);
        if (n == (size_t)len) {
            uartTx++;
            cmdRx++;
        }
        return;
    }

    badCount++;
}

/* ================ 遥测上行: UART → ESP-NOW ================ */

static void feedTelemetryByte(uint8_t b)
{
    if (tidx == 0) {
        if (b != TELEM_FRAME_HDR1) return;
        tbuf[tidx++] = b;
        return;
    }
    if (tidx == 1) {
        if (b != TELEM_FRAME_HDR2) { tidx = 0; return; }
    }
    tbuf[tidx++] = b;
    if (tidx < TELEM_FRAME_SIZE) return;

    tidx = 0;
    telemRx++;

    /* 回传地面 */
    esp_err_t r = esp_now_send(groundMac, tbuf, TELEM_FRAME_SIZE);
    if (r == ESP_OK)
        telemTx++;
    else
        telemBad++;
}

/* ================ ESP-NOW 回调 ================ */

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
    handleRemoteFrame(data, len);
}
#else
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    (void)mac;
    handleRemoteFrame(data, len);
}
#endif

void setup()
{
    Serial.begin(115200);
    delay(500);
    Serial2.begin(115200, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    Serial.println();
    Serial.println("=== PACER ESP-NOW Air (bidirectional) ===");
    Serial.print("Air MAC: ");
    Serial.println(WiFi.macAddress());
    Serial.printf("UART2 RX=%d TX=%d @115200 <-> STM32 USART3\r\n",
                  UART_RX_PIN, UART_TX_PIN);

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        while (1) delay(1000);
    }

    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, groundMac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("Warning: add peer failed (check groundMac)");
    }

    Serial.println("Radio: rx=remote->STM32, tx=telemetry->ground");
}

void loop()
{
    /* 遥测上行: 读 STM32 USART3 TX (20B 遥测帧) */
    while (Serial2.available() > 0)
        feedTelemetryByte((uint8_t)Serial2.read());

    static uint32_t last = 0;
    if (millis() - last > 2000) {
        last = millis();
        Serial.printf("rc: rx=%lu cmd=%lu uart_tx=%lu bad=%lu | telem: rx=%lu esp_tx=%lu bad=%lu\r\n",
                      (unsigned long)rxCount, (unsigned long)cmdRx,
                      (unsigned long)uartTx,
                      (unsigned long)badCount,
                      (unsigned long)telemRx, (unsigned long)telemTx,
                      (unsigned long)telemBad);
    }
}