/**
 * PACER ESP-NOW 地面端（手柄 / USB 串口桥 + 遥测回传）
 *
 * 功能:
 *   1. USB 接收电脑遥控帧 (19B) → ESP-NOW 发往飞机
 *   2. ESP-NOW 接收飞机遥测帧 (20B, 0xAA 0xA5) → 转发 USB 给电脑
 *
 * 模式 B — 演示摇杆:
 *   -D DEMO_JOYSTICK=1 — 周期发测试波形
 * 模式 C — ADC 摇杆:
 *   -D ADC_JOYSTICK=1 — 读 GPIO34/35/32/33 电位器
 *
 * 遥测帧协议: 0xAA 0xA5 + 姿态+电压+状态 (20B, telemetry.h)
 * 遥控帧协议: 0xAA 0x55 + 4×float + XOR (19B, protocol.h)
 *
 * Arduino: ESP32 Dev Module / ESP32 Mini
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

#ifndef DEMO_JOYSTICK
#define DEMO_JOYSTICK 0
#endif

#ifndef ADC_JOYSTICK
#define ADC_JOYSTICK 0
#endif

#ifndef JOY_THR_PIN
#define JOY_THR_PIN   34
#endif
#ifndef JOY_ROLL_PIN
#define JOY_ROLL_PIN  35
#endif
#ifndef JOY_PITCH_PIN
#define JOY_PITCH_PIN 32
#endif
#ifndef JOY_YAW_PIN
#define JOY_YAW_PIN   33
#endif

/* 机载 ESP32 的 MAC */
#ifdef PACER_AIR_MAC
uint8_t airMac[] = PACER_AIR_MAC;
#else
uint8_t airMac[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
#endif

static uint8_t  rxBuf[PACER_FRAME_SIZE];
static int      rxIdx = 0;
static uint32_t txCount = 0;
static uint32_t txFail = 0;
static uint32_t rxTelemCount = 0;
static uint32_t rxBadCount = 0;

/* ================ 发送 ================ */

static void sendFrame(const uint8_t *frame)
{
    esp_err_t r = esp_now_send(airMac, frame, PACER_FRAME_SIZE);
    if (r == ESP_OK)
        txCount++;
    else
        txFail++;
}

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowSent(const esp_now_send_info_t *info, esp_now_send_status_t status)
#else
void onEspNowSent(const uint8_t *mac, esp_now_send_status_t status)
#endif
{
    (void)info;
    if (status != ESP_NOW_SEND_SUCCESS)
        txFail++;
}

/* ================ 接收 (ESP-NOW ← 机载 ESP32) ================ */

#if ESP_ARDUINO_VERSION_MAJOR >= 3
void onEspNowRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
#else
void onEspNowRecv(const uint8_t *mac, const uint8_t *data, int len)
#endif
{
    if (len < 2) return;

    /* 遥测帧 (0xAA 0xA5, 20B): 转发 USB 给电脑 */
    if (data[0] == TELEM_FRAME_HDR1 && data[1] == TELEM_FRAME_HDR2) {
        if (len == TELEM_FRAME_SIZE) {
            Serial.write(data, TELEM_FRAME_SIZE);
            rxTelemCount++;
        } else {
            rxBadCount++;
        }
        return;
    }

    /* 遥控帧 (0xAA 0x55) — 地面侧不应收到; 忽略 */
    rxBadCount++;
}

/* ================ 串口输入 → 遥控帧 ================ */

static void feedByte(uint8_t b)
{
    if (rxIdx == 0) {
        if (b != PACER_FRAME_HDR1) return;
        rxBuf[rxIdx++] = b;
        return;
    }
    if (rxIdx == 1) {
        if (b != PACER_FRAME_HDR2) {
            rxIdx = 0;
            return;
        }
    }
    rxBuf[rxIdx++] = b;
    if (rxIdx < PACER_FRAME_SIZE)
        return;

    rxIdx = 0;
    if (pacer_frame_valid(rxBuf, PACER_FRAME_SIZE))
        sendFrame(rxBuf);
}

/* ================ 摇杆模式 ================ */

static float mapAdc(int pin, float outMin, float outMax)
{
    int raw = analogRead(pin);
    float norm = (float)raw / 4095.0f;
    return outMin + norm * (outMax - outMin);
}

static void buildFrame(uint8_t *f, float thr, float roll, float pitch, float yaw)
{
    f[0] = PACER_FRAME_HDR1;
    f[1] = PACER_FRAME_HDR2;
    memcpy(f + 2, &thr, 4);
    memcpy(f + 6, &roll, 4);
    memcpy(f + 10, &pitch, 4);
    memcpy(f + 14, &yaw, 4);
    f[18] = pacer_frame_xor(f);
}

#if DEMO_JOYSTICK
static void demoSend()
{
    static uint32_t t0 = 0;
    float t = (millis() - t0) / 1000.0f;
    uint8_t f[PACER_FRAME_SIZE];
    float thr = 0.0f;
    float roll = 0.3f * sinf(t);
    float pitch = 0.2f * cosf(t * 0.7f);
    float yaw = 0.1f * sinf(t * 0.5f);
    buildFrame(f, thr, roll, pitch, yaw);
    sendFrame(f);
}
#endif

#if ADC_JOYSTICK
static void adcSend()
{
    uint8_t f[PACER_FRAME_SIZE];
    float thr = mapAdc(JOY_THR_PIN, 0.0f, 1.0f);
    float roll = mapAdc(JOY_ROLL_PIN, -1.0f, 1.0f);
    float pitch = mapAdc(JOY_PITCH_PIN, -1.0f, 1.0f);
    float yaw = mapAdc(JOY_YAW_PIN, -1.0f, 1.0f);
    buildFrame(f, thr, roll, pitch, yaw);
    sendFrame(f);
}
#endif

/* ================ setup / loop ================ */

void setup()
{
    Serial.begin(115200);
    delay(500);

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    Serial.println();
    Serial.println("=== PACER ESP-NOW Ground (bidirectional) ===");
    Serial.print("Ground MAC: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        while (1) delay(1000);
    }

    esp_now_register_send_cb(onEspNowSent);
    esp_now_register_recv_cb(onEspNowRecv);

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, airMac, 6);
    peer.channel = 0;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("Warning: add peer failed (set airMac first)");
    }

#if ADC_JOYSTICK
    analogReadResolution(12);
    Serial.println("ADC_JOYSTICK mode, 50Hz");
#elif DEMO_JOYSTICK
    Serial.println("DEMO_JOYSTICK mode, 50Hz");
#else
    Serial.println("USB bridge: tx=remote frames → ESP-NOW, rx=telemetry → USB");
#endif
    Serial.println("(Expect telemetry frames 0xAA 0xA5 @ ~1Hz from air)");
}

void loop()
{
#if ADC_JOYSTICK || DEMO_JOYSTICK
    static uint32_t last;
    if (millis() - last >= 20) {
        last = millis();
#if ADC_JOYSTICK
        adcSend();
#else
        demoSend();
#endif
    }
#else
    while (Serial.available() > 0)
        feedByte((uint8_t)Serial.read());
#endif

    static uint32_t statLast;
    if (millis() - statLast > 3000) {
        statLast = millis();
        Serial.printf("espnow tx=%lu fail=%lu | telem rx=%lu bad=%lu\r\n",
                      (unsigned long)txCount, (unsigned long)txFail,
                      (unsigned long)rxTelemCount, (unsigned long)rxBadCount);
    }
}