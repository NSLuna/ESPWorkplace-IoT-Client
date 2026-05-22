// ╔══════════════════════════════════════════════════════════════╗
// ║              ESP32 Smart Display - TCP Client                ║
// ║                    [최종 - Serial2 HEX 패킷 수정]            ║
// ╚══════════════════════════════════════════════════════════════╝
//
// ── 추가 수정 내역 ────────────────────────────────────────────
// [수정 19] Serial2 패킷 구조 HEX 방식으로 변경
//   기존: 문자열 타임아웃 방식 → 글자 단위 끊김, 검증 불가
//   수정: 6바이트 고정 패킷 구조
//
//   수신 패킷 (외부장치 → ESP32, 6바이트):
//   [0] 0x65  헤더
//   [1] SHAPE  0x01=Circle  0x02=Triangle  0x03=Square
//   [2] STATE  0x01=ON  0x00=OFF
//   [3] CHKSUM  0x65 ^ SHAPE ^ STATE
//   [4] 예비  0x00
//   [5] 0xFF  테일
//
//   송신 패킷 (ESP32 → 외부장치, 6바이트):
//   [0] 0x71  헤더
//   [1] SHAPE
//   [2] STATE
//   [3] CHKSUM  0x71 ^ SHAPE ^ STATE
//   [4] 0x00  예비
//   [5] 0xFF  테일
// ──────────────────────────────────────────────────────────────

#include <Arduino.h>
#include "lv_conf.h"
#include <esp32_smartdisplay.h>
#include <WiFi.h>
#include "esp_wifi.h"

// ── WiFi / TCP 설정 ────────────────────────────────────────
#define AP_SSID      "ESP32-Server"
#define AP_PASSWORD  "12345678"
#define SERVER_IP    "192.168.4.1"
#define TCP_PORT     8080

// ── TCP 패킷 구조 ─────────────────────────────────────────
#define PKT_HEADER          0xAA
#define PKT_TAIL            0xFF
#define PKT_SIZE            12

#define PKT_IDX_HEADER      0
#define PKT_IDX_SHAPE       1
#define PKT_IDX_STATE       2
#define PKT_IDX_SOURCE      3
#define PKT_IDX_CHKSUM      4
#define PKT_IDX_TAIL        11

#define PKT_SRC_SERVER      0x01
#define PKT_SRC_CLIENT      0x02

#define PKT_SHAPE_CIRCLE    0x01
#define PKT_SHAPE_TRIANGLE  0x02
#define PKT_SHAPE_SQUARE    0x03

#define PKT_STATE_ON        0x01
#define PKT_STATE_OFF       0x00

// ── [수정 19] Serial2 패킷 구조 ───────────────────────────
#define S2_CMD_HEADER       0x65  // 수신 헤더
#define S2_RSP_HEADER       0x71  // 송신 헤더
#define S2_TAIL             0xFF
#define S2_PKT_SIZE         6

#define S2_IDX_HEADER       0
#define S2_IDX_SHAPE        1
#define S2_IDX_STATE        2
#define S2_IDX_CHKSUM       3
#define S2_IDX_RESERVED     4
#define S2_IDX_TAIL         5

#define MUTEX_TIMEOUT_MS    pdMS_TO_TICKS(100)

// ── 버튼→패킷 전송 큐 ────────────────────────────────────
struct PktCmd { uint8_t shape; uint8_t state; };
static QueueHandle_t pktQueue = NULL;

// ── TCP 클라이언트 ─────────────────────────────────────────
WiFiClient tcpClient;
static bool     wasConnected         = false;
static uint32_t lastReconnectAttempt = 0;
static uint32_t lastWifiCheck        = 0;
static uint32_t firstFailTime        = 0;
static char     lastDisplayedIP[24]  = "";

// ── 도형 상태 ─────────────────────────────────────────────
static bool circleOn   = false;
static bool triangleOn = false;
static bool squareOn   = false;

// ── 색상 정의 ─────────────────────────────────────────────
#define COLOR_BG          lv_color_hex(0x1A1A2E)
#define COLOR_GRAY        lv_color_hex(0x4A4A5A)
#define COLOR_GRAY_DARK   lv_color_hex(0x2A2A3A)
#define COLOR_CIRCLE_ON   lv_color_hex(0x00D4FF)
#define COLOR_TRIANGLE_ON lv_color_hex(0xFF6B35)
#define COLOR_SQUARE_ON   lv_color_hex(0x7C3AED)
#define COLOR_TEXT        lv_color_hex(0xE0E8F0)
#define COLOR_TEXT_DARK   lv_color_hex(0x888899)
#define COLOR_LOG_BG      lv_color_hex(0x0D0D1A)
#define COLOR_LOG_BORDER  lv_color_hex(0x333355)
#define COLOR_WIFI_ON     lv_color_hex(0x00FF88)
#define COLOR_WIFI_OFF    lv_color_hex(0xFF4444)

// ── LVGL 객체 ─────────────────────────────────────────────
static lv_obj_t* circleBtn   = nullptr;
static lv_obj_t* triangleBtn = nullptr;
static lv_obj_t* squareBtn   = nullptr;
static lv_obj_t* logLabel    = nullptr;
static lv_obj_t* wifiDot     = nullptr;
static lv_obj_t* wifiLabel   = nullptr;

// ── 로그 버퍼 ─────────────────────────────────────────────
static char     logBuffer[512]        = "";
static char     lastLogDisplayed[512] = "";
static uint32_t lastLogUpdate         = 0;

// ── 뮤텍스 ────────────────────────────────────────────────
static SemaphoreHandle_t lvglMutex = NULL;
static SemaphoreHandle_t logMutex  = NULL;

// ── LVGL 틱 콜백 ──────────────────────────────────────────
static uint32_t lvgl_tick_cb() {
    return (uint32_t)millis();
}

// ── 로그 버퍼 업데이트 ────────────────────────────────────
void addLog(const char* msg) {
    if (logMutex && xSemaphoreTake(logMutex, pdMS_TO_TICKS(20))) {
        char newLog[512];
        snprintf(newLog, sizeof(newLog), "> %s\n%s", msg, logBuffer);
        strncpy(logBuffer, newLog, sizeof(logBuffer) - 1);
        logBuffer[sizeof(logBuffer) - 1] = '\0';

        if (strlen(logBuffer) > 400) {
            char* firstNewline = strchr(logBuffer + 400, '\n');
            if (firstNewline) *firstNewline = '\0';
            else              logBuffer[400] = '\0';
        }
        xSemaphoreGive(logMutex);
    }
    Serial.println(msg);
}

// ── UI 로그 업데이트 ──────────────────────────────────────
void updateLogUI() {
    if (!logLabel) return;
    if (millis() - lastLogUpdate < 50) return;

    char localBuf[512] = "";
    if (!logMutex || !xSemaphoreTake(logMutex, pdMS_TO_TICKS(20))) return;
    strncpy(localBuf, logBuffer, sizeof(localBuf) - 1);
    xSemaphoreGive(logMutex);

    lastLogUpdate = millis();

    if (strcmp(localBuf, lastLogDisplayed) == 0) return;

    if (xSemaphoreTake(lvglMutex, MUTEX_TIMEOUT_MS)) {
        lv_label_set_text(logLabel, localBuf);
        strncpy(lastLogDisplayed, localBuf, sizeof(lastLogDisplayed) - 1);
        xSemaphoreGive(lvglMutex);
    }
}

// ── WiFi UI 업데이트 ──────────────────────────────────────
void updateWifiUI() {
    if (!wifiLabel || !wifiDot) return;

    bool connected = (WiFi.status() == WL_CONNECTED);
    char newIP[24] = "";
    if (connected) {
        snprintf(newIP, sizeof(newIP), "%s", WiFi.localIP().toString().c_str());
    }

    if (strcmp(newIP, lastDisplayedIP) == 0) return;

    if (xSemaphoreTake(lvglMutex, MUTEX_TIMEOUT_MS)) {
        if (connected) {
            lv_label_set_text(wifiLabel, newIP);
            lv_obj_set_style_text_color(wifiLabel, COLOR_WIFI_ON, LV_PART_MAIN);
            lv_obj_set_style_bg_color(wifiDot,     COLOR_WIFI_ON, LV_PART_MAIN);
        } else {
            lv_label_set_text(wifiLabel, "연결 중...");
            lv_obj_set_style_text_color(wifiLabel, COLOR_WIFI_OFF, LV_PART_MAIN);
            lv_obj_set_style_bg_color(wifiDot,     COLOR_WIFI_OFF, LV_PART_MAIN);
        }
        strncpy(lastDisplayedIP, newIP, sizeof(lastDisplayedIP) - 1);
        xSemaphoreGive(lvglMutex);
    }
}

// ── 도형 스타일 업데이트 ──────────────────────────────────
void updateCircleStyle() {
    if (circleOn) {
        lv_obj_set_style_bg_color(circleBtn,     COLOR_CIRCLE_ON, LV_PART_MAIN);
        lv_obj_set_style_border_color(circleBtn, COLOR_CIRCLE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_color(circleBtn, COLOR_CIRCLE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_width(circleBtn, 8,               LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(circleBtn,     COLOR_GRAY_DARK, LV_PART_MAIN);
        lv_obj_set_style_border_color(circleBtn, COLOR_GRAY,      LV_PART_MAIN);
        lv_obj_set_style_shadow_width(circleBtn, 0,               LV_PART_MAIN);
    }
}

void updateTriangleStyle() {
    if (triangleOn) {
        lv_obj_set_style_bg_color(triangleBtn,     COLOR_TRIANGLE_ON, LV_PART_MAIN);
        lv_obj_set_style_border_color(triangleBtn, COLOR_TRIANGLE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_color(triangleBtn, COLOR_TRIANGLE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_width(triangleBtn, 8,                 LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(triangleBtn,     COLOR_GRAY_DARK, LV_PART_MAIN);
        lv_obj_set_style_border_color(triangleBtn, COLOR_GRAY,      LV_PART_MAIN);
        lv_obj_set_style_shadow_width(triangleBtn, 0,               LV_PART_MAIN);
    }
}

void updateSquareStyle() {
    if (squareOn) {
        lv_obj_set_style_bg_color(squareBtn,     COLOR_SQUARE_ON, LV_PART_MAIN);
        lv_obj_set_style_border_color(squareBtn, COLOR_SQUARE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_color(squareBtn, COLOR_SQUARE_ON, LV_PART_MAIN);
        lv_obj_set_style_shadow_width(squareBtn, 8,               LV_PART_MAIN);
    } else {
        lv_obj_set_style_bg_color(squareBtn,     COLOR_GRAY_DARK, LV_PART_MAIN);
        lv_obj_set_style_border_color(squareBtn, COLOR_GRAY,      LV_PART_MAIN);
        lv_obj_set_style_shadow_width(squareBtn, 0,               LV_PART_MAIN);
    }
}

// ── [수정 19] Serial2 송신: 0x71 헤더 HEX 패킷 ───────────
// 기존: 5바이트 (AA shape state chksum FF)
// 수정: 6바이트 (71 shape state chksum 00 FF)
void sendToExternal(uint8_t shape, uint8_t state) {
    uint8_t data[S2_PKT_SIZE] = {0};
    data[S2_IDX_HEADER]   = S2_RSP_HEADER;             // 0x71
    data[S2_IDX_SHAPE]    = shape;
    data[S2_IDX_STATE]    = state;
    data[S2_IDX_CHKSUM]   = S2_RSP_HEADER ^ shape ^ state;
    data[S2_IDX_RESERVED] = 0x00;
    data[S2_IDX_TAIL]     = S2_TAIL;                   // 0xFF
    Serial2.write(data, S2_PKT_SIZE);

    char log[48];
    snprintf(log, sizeof(log), "S2 TX: %02X %02X %02X %02X %02X %02X",
        data[0], data[1], data[2], data[3], data[4], data[5]);
    addLog(log);
}

// ── TCP 패킷 송신 ─────────────────────────────────────────
void sendPacket(uint8_t shape, uint8_t state) {
    if (!tcpClient.connected()) return;

    uint8_t pkt[PKT_SIZE] = {0};
    pkt[PKT_IDX_HEADER] = PKT_HEADER;
    pkt[PKT_IDX_SHAPE]  = shape;
    pkt[PKT_IDX_STATE]  = state;
    pkt[PKT_IDX_SOURCE] = PKT_SRC_CLIENT;
    pkt[PKT_IDX_CHKSUM] = shape ^ state ^ PKT_SRC_CLIENT;
    pkt[PKT_IDX_TAIL]   = PKT_TAIL;
    tcpClient.write(pkt, PKT_SIZE);

    char log[32];
    snprintf(log, sizeof(log), "TX: %s %s",
        shape == PKT_SHAPE_CIRCLE   ? "Circle"   :
        shape == PKT_SHAPE_TRIANGLE ? "Triangle" : "Square",
        state == PKT_STATE_ON ? "ON" : "OFF");
    addLog(log);
}

// ── TCP 패킷 파싱 ─────────────────────────────────────────
void parsePacket(uint8_t* pkt) {
    if (pkt[PKT_IDX_HEADER] != PKT_HEADER) return;
    if (pkt[PKT_IDX_TAIL]   != PKT_TAIL)   return;

    uint8_t expected = pkt[PKT_IDX_SHAPE] ^ pkt[PKT_IDX_STATE] ^ pkt[PKT_IDX_SOURCE];
    if (expected != pkt[PKT_IDX_CHKSUM]) return;
    if (pkt[PKT_IDX_SOURCE] != PKT_SRC_SERVER) return;

    uint8_t shape = pkt[PKT_IDX_SHAPE];
    uint8_t state = pkt[PKT_IDX_STATE];

    char log[32];
    snprintf(log, sizeof(log), "RX: %s %s",
        shape == PKT_SHAPE_CIRCLE   ? "Circle"   :
        shape == PKT_SHAPE_TRIANGLE ? "Triangle" : "Square",
        state == PKT_STATE_ON ? "ON" : "OFF");
    addLog(log);

    if (xSemaphoreTake(lvglMutex, MUTEX_TIMEOUT_MS)) {
        switch (shape) {
            case PKT_SHAPE_CIRCLE:
                circleOn = (state == PKT_STATE_ON);
                updateCircleStyle();
                break;
            case PKT_SHAPE_TRIANGLE:
                triangleOn = (state == PKT_STATE_ON);
                updateTriangleStyle();
                break;
            case PKT_SHAPE_SQUARE:
                squareOn = (state == PKT_STATE_ON);
                updateSquareStyle();
                break;
        }
        xSemaphoreGive(lvglMutex);
    }
    sendToExternal(shape, state);
}

// ── 버튼 콜백 ─────────────────────────────────────────────
static void onCircleBtn(lv_event_t* e) {
    circleOn = !circleOn;
    updateCircleStyle();
    PktCmd cmd = { PKT_SHAPE_CIRCLE, circleOn ? PKT_STATE_ON : PKT_STATE_OFF };
    xQueueSend(pktQueue, &cmd, 0);
}

static void onTriangleBtn(lv_event_t* e) {
    triangleOn = !triangleOn;
    updateTriangleStyle();
    PktCmd cmd = { PKT_SHAPE_TRIANGLE, triangleOn ? PKT_STATE_ON : PKT_STATE_OFF };
    xQueueSend(pktQueue, &cmd, 0);
}

static void onSquareBtn(lv_event_t* e) {
    squareOn = !squareOn;
    updateSquareStyle();
    PktCmd cmd = { PKT_SHAPE_SQUARE, squareOn ? PKT_STATE_ON : PKT_STATE_OFF };
    xQueueSend(pktQueue, &cmd, 0);
}

// ── UI 빌드 ───────────────────────────────────────────────
void buildUI() {
    lv_obj_t* scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, COLOR_BG, LV_PART_MAIN);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t* title = lv_label_create(scr);
    lv_label_set_text(title, "ESP32 Client");
    lv_obj_set_style_text_color(title, COLOR_TEXT,             LV_PART_MAIN);
    lv_obj_set_style_text_font(title,  &lv_font_montserrat_24, LV_PART_MAIN);
    lv_obj_align(title, LV_ALIGN_TOP_MID, -80, 16);

    lv_obj_t* wifiContainer = lv_obj_create(scr);
    lv_obj_set_size(wifiContainer, 260, 30);
    lv_obj_align(wifiContainer, LV_ALIGN_TOP_RIGHT, -10, 8);
    lv_obj_set_style_bg_color(wifiContainer,     lv_color_hex(0x0E2038), LV_PART_MAIN);
    lv_obj_set_style_border_color(wifiContainer, lv_color_hex(0x1E3A5F), LV_PART_MAIN);
    lv_obj_set_style_border_width(wifiContainer, 1,                       LV_PART_MAIN);
    lv_obj_set_style_radius(wifiContainer,       15,                      LV_PART_MAIN);
    lv_obj_set_style_pad_all(wifiContainer,      0,                       LV_PART_MAIN);
    lv_obj_clear_flag(wifiContainer, LV_OBJ_FLAG_SCROLLABLE);

    wifiDot = lv_obj_create(wifiContainer);
    lv_obj_set_size(wifiDot, 10, 10);
    lv_obj_set_style_radius(wifiDot,       LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_bg_color(wifiDot,     COLOR_WIFI_OFF,   LV_PART_MAIN);
    lv_obj_set_style_border_width(wifiDot, 0,                LV_PART_MAIN);
    lv_obj_align(wifiDot, LV_ALIGN_LEFT_MID, 10, 0);

    wifiLabel = lv_label_create(wifiContainer);
    lv_label_set_text(wifiLabel, "연결 중...");
    lv_obj_set_style_text_color(wifiLabel, COLOR_WIFI_OFF,         LV_PART_MAIN);
    lv_obj_set_style_text_font(wifiLabel,  &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(wifiLabel, LV_ALIGN_LEFT_MID, 28, 0);

    lv_obj_t* line = lv_obj_create(scr);
    lv_obj_set_size(line, 760, 2);
    lv_obj_set_style_bg_color(line,     COLOR_GRAY, LV_PART_MAIN);
    lv_obj_set_style_border_width(line, 0,          LV_PART_MAIN);
    lv_obj_set_style_radius(line,       0,          LV_PART_MAIN);
    lv_obj_align(line, LV_ALIGN_TOP_MID, 0, 54);

    circleBtn = lv_obj_create(scr);
    lv_obj_set_size(circleBtn, 140, 140);
    lv_obj_set_style_radius(circleBtn,       LV_RADIUS_CIRCLE, LV_PART_MAIN);
    lv_obj_set_style_border_width(circleBtn, 3,                LV_PART_MAIN);
    lv_obj_set_style_shadow_width(circleBtn, 0,                LV_PART_MAIN);
    lv_obj_align(circleBtn, LV_ALIGN_CENTER, -240, -30);
    lv_obj_add_flag(circleBtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(circleBtn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(circleBtn, onCircleBtn, LV_EVENT_CLICKED, NULL);

    lv_obj_t* circleSymbol = lv_label_create(circleBtn);
    lv_label_set_text(circleSymbol, "O");
    lv_obj_set_style_text_font(circleSymbol, &lv_font_montserrat_48, LV_PART_MAIN);
    lv_obj_center(circleSymbol);

    lv_obj_t* circleName = lv_label_create(scr);
    lv_label_set_text(circleName, "Circle");
    lv_obj_set_style_text_color(circleName, COLOR_TEXT_DARK,        LV_PART_MAIN);
    lv_obj_set_style_text_font(circleName,  &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(circleName, LV_ALIGN_CENTER, -240, 60);

    triangleBtn = lv_obj_create(scr);
    lv_obj_set_size(triangleBtn, 140, 140);
    lv_obj_set_style_radius(triangleBtn,       20, LV_PART_MAIN);
    lv_obj_set_style_border_width(triangleBtn, 3,  LV_PART_MAIN);
    lv_obj_set_style_shadow_width(triangleBtn, 0,  LV_PART_MAIN);
    lv_obj_align(triangleBtn, LV_ALIGN_CENTER, -60, -30);
    lv_obj_add_flag(triangleBtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(triangleBtn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(triangleBtn, onTriangleBtn, LV_EVENT_CLICKED, NULL);

    lv_obj_t* triangleSymbol = lv_label_create(triangleBtn);
    lv_label_set_text(triangleSymbol, "^");
    lv_obj_set_style_text_font(triangleSymbol, &lv_font_montserrat_48, LV_PART_MAIN);
    lv_obj_center(triangleSymbol);

    lv_obj_t* triangleName = lv_label_create(scr);
    lv_label_set_text(triangleName, "Triangle");
    lv_obj_set_style_text_color(triangleName, COLOR_TEXT_DARK,        LV_PART_MAIN);
    lv_obj_set_style_text_font(triangleName,  &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(triangleName, LV_ALIGN_CENTER, -60, 60);

    squareBtn = lv_obj_create(scr);
    lv_obj_set_size(squareBtn, 140, 140);
    lv_obj_set_style_radius(squareBtn,       20, LV_PART_MAIN);
    lv_obj_set_style_border_width(squareBtn, 3,  LV_PART_MAIN);
    lv_obj_set_style_shadow_width(squareBtn, 0,  LV_PART_MAIN);
    lv_obj_align(squareBtn, LV_ALIGN_CENTER, 120, -30);
    lv_obj_add_flag(squareBtn, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(squareBtn, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(squareBtn, onSquareBtn, LV_EVENT_CLICKED, NULL);

    lv_obj_t* squareSymbol = lv_label_create(squareBtn);
    lv_label_set_text(squareSymbol, "#");
    lv_obj_set_style_text_font(squareSymbol, &lv_font_montserrat_48, LV_PART_MAIN);
    lv_obj_center(squareSymbol);

    lv_obj_t* squareName = lv_label_create(scr);
    lv_label_set_text(squareName, "Square");
    lv_obj_set_style_text_color(squareName, COLOR_TEXT_DARK,        LV_PART_MAIN);
    lv_obj_set_style_text_font(squareName,  &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(squareName, LV_ALIGN_CENTER, 120, 60);

    lv_obj_t* logContainer = lv_obj_create(scr);
    lv_obj_set_size(logContainer, 350, 100);
    lv_obj_set_style_bg_color(logContainer,     COLOR_LOG_BG,     LV_PART_MAIN);
    lv_obj_set_style_border_color(logContainer, COLOR_LOG_BORDER, LV_PART_MAIN);
    lv_obj_set_style_border_width(logContainer, 1,                LV_PART_MAIN);
    lv_obj_set_style_radius(logContainer,       8,                LV_PART_MAIN);
    lv_obj_set_style_pad_all(logContainer,      8,                LV_PART_MAIN);
    lv_obj_clear_flag(logContainer, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(logContainer, 440, 365);

    lv_obj_t* logTitle = lv_label_create(logContainer);
    lv_label_set_text(logTitle, "[ TX/RX LOG ]");
    lv_obj_set_style_text_color(logTitle, COLOR_LOG_BORDER,       LV_PART_MAIN);
    lv_obj_set_style_text_font(logTitle,  &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(logTitle, LV_ALIGN_TOP_LEFT, 0, 0);

    logLabel = lv_label_create(logContainer);
    lv_label_set_text(logLabel, "");
    lv_obj_set_style_text_color(logLabel, lv_color_hex(0x00FF88), LV_PART_MAIN);
    lv_obj_set_style_text_font(logLabel,  &lv_font_montserrat_14, LV_PART_MAIN);
    lv_label_set_long_mode(logLabel, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(logLabel, 330);
    lv_obj_align(logLabel, LV_ALIGN_TOP_LEFT, 0, 20);

    updateCircleStyle();
    updateTriangleStyle();
    updateSquareStyle();
}

// ── WiFi 초기화 ───────────────────────────────────────────
void initWiFi() {
    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.setSleep(false);
    WiFi.begin(AP_SSID, AP_PASSWORD);
    addLog("WiFi connecting...");
}

// ── TCP 연결 + 수신 ───────────────────────────────────────
void handleTCP() {
    if (millis() - lastWifiCheck > 50) {
        lastWifiCheck = millis();
        if (WiFi.status() != WL_CONNECTED) updateWifiUI();
    }

    if (!tcpClient.connected()) {
        if (wasConnected) {
            addLog("Disconnected!");
            wasConnected  = false;
            firstFailTime = 0;
        }

        if (WiFi.status() == WL_CONNECTED) {
            if (firstFailTime == 0) firstFailTime = millis();
            uint32_t timeSinceFail = millis() - firstFailTime;

            bool shouldTry = (timeSinceFail < 3000)
                ? (millis() - lastReconnectAttempt > 1000)
                : (millis() - lastReconnectAttempt > 10000);

            if (shouldTry) {
                lastReconnectAttempt = millis();
                if (tcpClient.connect(SERVER_IP, TCP_PORT)) {
                    addLog("Connected!");
                    wasConnected  = true;
                    firstFailTime = 0;
                    updateWifiUI();
                }
            }
        }
        return;
    }

    while (tcpClient.available() > 0) {
        if (tcpClient.peek() != PKT_HEADER) { tcpClient.read(); continue; }
        if (tcpClient.available() < PKT_SIZE) break;

        uint8_t pkt[PKT_SIZE];
        tcpClient.read(pkt, PKT_SIZE);
        parsePacket(pkt);
    }
}

// ── [수정 19] Serial2 수신: 0x65 헤더 HEX 패킷 파싱 ──────
// 기존: 문자열 타임아웃 방식 → 글자 단위 끊김
// 수정: 6바이트 고정 패킷, 헤더(0x65) 동기화 후 읽기
//       체크섬 검증 후 도형 상태 변경 + TCP 서버로 포워딩
void handleSerial2() {
    while (Serial2.available() > 0) {
        // 헤더(0x65) 동기화
        if (Serial2.peek() != S2_CMD_HEADER) {
            Serial2.read();
            continue;
        }
        if (Serial2.available() < S2_PKT_SIZE) break;

        uint8_t pkt[S2_PKT_SIZE];
        Serial2.read(pkt, S2_PKT_SIZE);

        // tail 검증
        if (pkt[S2_IDX_TAIL] != S2_TAIL) continue;

        // 체크섬 검증
        uint8_t expected = S2_CMD_HEADER ^ pkt[S2_IDX_SHAPE] ^ pkt[S2_IDX_STATE];
        if (pkt[S2_IDX_CHKSUM] != expected) continue;

        uint8_t shape = pkt[S2_IDX_SHAPE];
        uint8_t state = pkt[S2_IDX_STATE];

        // 로그
        char log[48];
        snprintf(log, sizeof(log), "S2 RX: %s %s",
            shape == PKT_SHAPE_CIRCLE   ? "Circle"   :
            shape == PKT_SHAPE_TRIANGLE ? "Triangle" : "Square",
            state == PKT_STATE_ON ? "ON" : "OFF");
        addLog(log);

        // 도형 상태 변경 + UI 업데이트
        if (xSemaphoreTake(lvglMutex, MUTEX_TIMEOUT_MS)) {
            switch (shape) {
                case PKT_SHAPE_CIRCLE:
                    circleOn = (state == PKT_STATE_ON);
                    updateCircleStyle();
                    break;
                case PKT_SHAPE_TRIANGLE:
                    triangleOn = (state == PKT_STATE_ON);
                    updateTriangleStyle();
                    break;
                case PKT_SHAPE_SQUARE:
                    squareOn = (state == PKT_STATE_ON);
                    updateSquareStyle();
                    break;
            }
            xSemaphoreGive(lvglMutex);
        }

        // TCP 서버로 포워딩
        sendPacket(shape, state);

        // 응답 패킷 송신 (0x71)
        sendToExternal(shape, state);
    }
}

// ── LVGL 태스크 (Core 1) ──────────────────────────────────
void lvglTask(void* param) {
    while (true) {
        if (xSemaphoreTake(lvglMutex, portMAX_DELAY)) {
            lv_timer_handler();
            xSemaphoreGive(lvglMutex);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// ── 메인 태스크 (Core 0) ──────────────────────────────────
void mainTask(void* param) {
    initWiFi();
    while (true) {
        PktCmd cmd;
        while (xQueueReceive(pktQueue, &cmd, 0) == pdTRUE) {
            sendPacket(cmd.shape, cmd.state);
        }
        handleTCP();
        handleSerial2();
        updateLogUI();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// ═══════════════════════════════════════════════════════════
void setup() {
    Serial.begin(115200);
    Serial.println("\r\n=== BOOT START ===\r\n");
    Serial2.begin(9600, SERIAL_8N1, 12, 11);  // RX=12, TX=11
    delay(1000);

    if (psramFound()) {
        Serial.printf("[PSRAM] OK: %d bytes\n", ESP.getPsramSize());
    } else {
        Serial.println("[PSRAM] NOT FOUND!");
    }

    smartdisplay_init();

    lv_tick_set_cb(lvgl_tick_cb);
    auto disp = lv_disp_get_default();
    lv_disp_set_rotation(disp, LV_DISPLAY_ROTATION_180);

    lv_indev_t* touch = lv_indev_get_next(NULL);
    Serial.println(touch ? "[TOUCH] OK" : "[TOUCH] 없음");

    lvglMutex = xSemaphoreCreateMutex();
    logMutex  = xSemaphoreCreateMutex();
    pktQueue  = xQueueCreate(8, sizeof(PktCmd));

    buildUI();

    Serial.println("[APP] 준비 완료!");

    xTaskCreatePinnedToCore(lvglTask, "LVGL", 8192, NULL, 2, NULL, 1);
    xTaskCreatePinnedToCore(mainTask, "Main", 8192, NULL, 1, NULL, 0);
}

void loop() {
    vTaskDelay(portMAX_DELAY);
}