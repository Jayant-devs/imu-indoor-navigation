/**
 * ============================================================================
 * @file    esp32_st7789_test.ino
 * @brief   Standalone ESP32 ST7789 240x320 Ping-Pong DMA Display Test Sketch.
 *          Uses the EXACT same VSPI pin configuration as esp32_nav_standalone.
 *
 * Interactive Serial Commands (115200 baud):
 *   'i' : Toggle color inversion live (INVON / INVOFF)
 *   'b' : Toggle backlight pin GPIO 32 ON/OFF
 *   '0'..'3' : Switch rotation (0..3)
 *
 * Pinout:
 *   - SCK  (SCL) : GPIO 18  (Native VSPI IOMUX SCK)
 *   - MOSI (SDA) : GPIO 23  (Native VSPI IOMUX MOSI)
 *   - CS         : GPIO 5   (Native VSPI IOMUX CS0)
 *   - DC         : GPIO 25
 *   - RST  (RES) : GPIO 33
 *   - BLK  (LED) : GPIO 32  (or tie LED directly to 3V3 if backlight looks dim)
 * ============================================================================
 */

#if !defined(ESP32) && !defined(ARDUINO_ARCH_ESP32)
  #error "Please select an ESP32 board in Arduino IDE: Tools -> Board -> esp32 -> ESP32 Dev Module"
#endif

#include <Arduino.h>
#include "st7789_dma.h"

/* Exact Pin Configuration Matching esp32_nav_standalone */
#define TFT_SCK_PIN     18
#define TFT_MOSI_PIN    23
#define TFT_CS_PIN      5
#define TFT_DC_PIN      25
#define TFT_RST_PIN     33
#define TFT_BLK_PIN     32

/* Optional Hardware Diagnostic LED */
#define STATUS_LED      14

ST7789_DMA tft;

static bool invertedState = (ST7789_INVERT_COLORS != 0);
static bool backlightOn   = true;
static uint8_t currentRot = ST7789_ROTATION;

/* 224x160 8-bit indexed buffer (35.84 KB) to benchmark ping-pong DMA blitting */
#define TEST_CANVAS_W   224
#define TEST_CANVAS_H   160
static uint8_t *testCanvas = NULL;
static uint16_t paletteSwapped[4];

void handleSerialCommands() {
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == 'i' || ch == 'I') {
            invertedState = !invertedState;
            tft.invertColors(invertedState);
            Serial.printf("[CMD] Color Inversion -> %s (Set ST7789_INVERT_COLORS=%d in st7789_dma.h)\r\n",
                          invertedState ? "ON (0x21)" : "OFF (0x20)", invertedState ? 1 : 0);
        } else if (ch == 'b' || ch == 'B') {
            backlightOn = !backlightOn;
            tft.setBacklight(backlightOn);
            Serial.printf("[CMD] Backlight GPIO 32 -> %s\r\n", backlightOn ? "HIGH (ON)" : "LOW (OFF)");
        } else if (ch >= '0' && ch <= '3') {
            currentRot = (uint8_t)(ch - '0');
            tft.setRotation(currentRot);
            Serial.printf("[CMD] Rotation set to %u (Set ST7789_ROTATION=%u in st7789_dma.h)\r\n",
                          currentRot, currentRot);
        }
    }
}

void smartDelay(uint32_t ms) {
    uint32_t start = millis();
    while (millis() - start < ms) {
        handleSerialCommands();
        delay(10);
    }
}

void setup() {
    Serial.begin(115200);
    delay(400);

    pinMode(STATUS_LED, OUTPUT);
    digitalWrite(STATUS_LED, HIGH);

    Serial.println(F("\r\n======================================================="));
    Serial.println(F("   ESP32 ST7789 (240x320) Ping-Pong SPI DMA Test       "));
    Serial.println(F("======================================================="));
    Serial.println(F(" Pins: SCK=18 | MOSI=23 | CS=5 | DC=25 | RST=33 | BLK=32"));
    Serial.println(F(" Commands: 'i'=Toggle Invert | 'b'=Backlight | '0'..'3'=Rot"));
    Serial.println(F("=======================================================\r\n"));

    Serial.print(F("[INIT] Starting ST7789_DMA @ 20 MHz VSPI... "));
    if (!tft.begin(TFT_SCK_PIN, TFT_MOSI_PIN, TFT_CS_PIN, TFT_DC_PIN, TFT_RST_PIN, TFT_BLK_PIN)) {
        Serial.println(F("FAILED!"));
        while (1) {
            digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));
            delay(150);
        }
    }
    Serial.println(F("SUCCESS!"));

    testCanvas = (uint8_t *)malloc(TEST_CANVAS_W * TEST_CANVAS_H);
    paletteSwapped[0] = ST7789_DMA::swap16(COLOR_BLACK);
    paletteSwapped[1] = ST7789_DMA::swap16(COLOR_GRID_LINE);
    paletteSwapped[2] = ST7789_DMA::swap16(COLOR_CYAN);
    paletteSwapped[3] = ST7789_DMA::swap16(COLOR_YELLOW);
}

void loop() {
    digitalWrite(STATUS_LED, !digitalRead(STATUS_LED));

    // -------------------------------------------------------------------------
    // TEST 1: Full-Screen DMA Color Fills + Polarity Verification
    // -------------------------------------------------------------------------
    const struct { uint16_t color; const char *name; uint16_t textCol; } colors[] = {
        { COLOR_RED,   "RED (0xF800)  ", COLOR_WHITE },
        { COLOR_GREEN, "GREEN (0x07E0)", COLOR_BLACK },
        { COLOR_BLUE,  "BLUE (0x001F) ", COLOR_WHITE },
        { COLOR_WHITE, "WHITE (0xFFFF)", COLOR_BLACK },
        { COLOR_BLACK, "BLACK (0x0000)", COLOR_WHITE }
    };

    for (size_t i = 0; i < 5; i++) {
        uint32_t t0 = micros();
        tft.fillScreen(colors[i].color);
        uint32_t dtUs = micros() - t0;

        tft.drawString(16, 140, colors[i].name, Font_11x18, colors[i].textCol, colors[i].color);
        char bench[32];
        snprintf(bench, sizeof(bench), "Fill: %lu us (%.1f FPS)",
                 (unsigned long)dtUs, 1000000.0f / (float)dtUs);
        tft.drawString(16, 170, bench, Font_7x10, colors[i].textCol, colors[i].color);

        Serial.printf("[TEST 1] %-14s -> Fullscreen 240x320 DMA Fill: %lu us (%.1f FPS)\r\n",
                      colors[i].name, (unsigned long)dtUs, 1000000.0f / (float)dtUs);
        smartDelay(750);
    }

    // -------------------------------------------------------------------------
    // TEST 2: Edge Border Alignment & Font Showcase
    // -------------------------------------------------------------------------
    tft.fillScreen(COLOR_DARK_BG);
    tft.drawRect(0, 0, ST7789_WIDTH, ST7789_HEIGHT, COLOR_CYAN);
    tft.drawRect(2, 2, ST7789_WIDTH - 4, ST7789_HEIGHT - 4, COLOR_YELLOW);
    tft.drawLine(0, 0, 20, 20, COLOR_RED);
    tft.drawLine(ST7789_WIDTH - 1, 0, ST7789_WIDTH - 21, 20, COLOR_RED);
    tft.drawLine(0, ST7789_HEIGHT - 1, 20, ST7789_HEIGHT - 21, COLOR_RED);
    tft.drawLine(ST7789_WIDTH - 1, ST7789_HEIGHT - 1, ST7789_WIDTH - 21, ST7789_HEIGHT - 21, COLOR_RED);

    tft.drawString(16, 20,  "ST7789 DMA TEST", Font_11x18, COLOR_WHITE, COLOR_DARK_BG);
    tft.drawString(16, 50,  "Font 7x10:  0123456789", Font_7x10, COLOR_GREEN, COLOR_DARK_BG);
    tft.drawString(16, 72,  "Font 11x18: OK!", Font_11x18, COLOR_CYAN, COLOR_DARK_BG);
    tft.drawString(16, 102, "Font 16x26", Font_16x26, COLOR_YELLOW, COLOR_DARK_BG);
    tft.drawString(16, 145, "Pins: 18,23,13,25,33,32", Font_7x10, COLOR_LIGHT_GRAY, COLOR_DARK_BG);
    tft.drawString(16, 165, "Send 'i' in Serial if", Font_7x10, COLOR_ORANGE, COLOR_DARK_BG);
    tft.drawString(16, 180, "colors look inverted!", Font_7x10, COLOR_ORANGE, COLOR_DARK_BG);

    Serial.println(F("[TEST 2] Border & Font DMA render complete."));
    smartDelay(2000);

    // -------------------------------------------------------------------------
    // TEST 3: Ping-Pong DMA 8-bit Indexed Map Animation Benchmark
    // -------------------------------------------------------------------------
    if (testCanvas != NULL) {
        tft.fillScreen(COLOR_DARK_BG);
        tft.drawString(8, 6, "PING-PONG DMA CANVAS", Font_11x18, COLOR_CYAN, COLOR_DARK_BG);

        uint32_t animStart = millis();
        const int frames = 90;

        for (int f = 0; f < frames; f++) {
            handleSerialCommands();
            memset(testCanvas, 0, TEST_CANVAS_W * TEST_CANVAS_H);

            // Grid lines
            for (int x = 28; x < TEST_CANVAS_W; x += 28) {
                for (int y = 0; y < TEST_CANVAS_H; y++) testCanvas[y * TEST_CANVAS_W + x] = 1;
            }
            for (int y = 20; y < TEST_CANVAS_H; y += 20) {
                for (int x = 0; x < TEST_CANVAS_W; x++) testCanvas[y * TEST_CANVAS_W + x] = 1;
            }

            // Orbiting trajectory point
            float angle = (float)f * 0.14f;
            int px = (TEST_CANVAS_W / 2) + (int)(cosf(angle) * 70.0f);
            int py = (TEST_CANVAS_H / 2) + (int)(sinf(angle) * 55.0f);

            // Draw crosshair trail + 7x7 cursor
            for (int x = 0; x < TEST_CANVAS_W; x++) testCanvas[py * TEST_CANVAS_W + x] = 2;
            for (int y = 0; y < TEST_CANVAS_H; y++) testCanvas[y * TEST_CANVAS_W + px] = 2;
            for (int dy = -3; dy <= 3; dy++) {
                for (int dx = -3; dx <= 3; dx++) {
                    int cx = px + dx, cy = py + dy;
                    if (cx >= 0 && cx < TEST_CANVAS_W && cy >= 0 && cy < TEST_CANVAS_H) {
                        testCanvas[cy * TEST_CANVAS_W + cx] = 3;
                    }
                }
            }

            tft.blitIndexed8(8, 36, TEST_CANVAS_W, TEST_CANVAS_H, testCanvas, paletteSwapped);
        }

        uint32_t elapsed = millis() - animStart;
        float fps = (elapsed > 0) ? ((float)frames * 1000.0f / (float)elapsed) : 0.0f;

        char res[32];
        snprintf(res, sizeof(res), "90 Frames: %lu ms (%.1f FPS)", (unsigned long)elapsed, fps);
        tft.drawString(8, 210, res, Font_7x10, COLOR_GREEN, COLOR_DARK_BG);
        Serial.printf("[TEST 3] Ping-Pong DMA 224x160 Canvas: %s\r\n", res);
        smartDelay(1500);
    }
}
