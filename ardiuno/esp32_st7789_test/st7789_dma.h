/**
 * ============================================================================
 * @file    st7789_dma.h
 * @brief   High-Performance Ping-Pong DMA ST7789V Driver for ESP32 (240x320)
 *          Uses native ESP-IDF driver/spi_master on SPI3_HOST (VSPI) @ 20 MHz
 *          with dual 15,360-byte (30.72 KB total) DMA-capable strip buffers,
 *          strict descriptor ownership, pre_cb DC sync, and batched text blits.
 * ============================================================================
 */

#ifndef ST7789_DMA_H_
#define ST7789_DMA_H_

#include <Arduino.h>
#include <stdint.h>
#include <stdbool.h>
#include "driver/spi_master.h"
#include "st7789_fonts.h"

/* Panel Geometry & Calibration (Verified from tft_test/Core/Inc/st7789.h) */
#define ST7789_ROTATION         0       /* 0 = 240x320 Portrait, 1 = 320x240 Landscape, 2 = 240x320 Flip, 3 = 320x240 Flip */
#define ST7789_INVERT_COLORS    0       /* Set to 1 if panel requires INVON (0x21) for proper polarity */
#define ST7789_SPI_FREQ_HZ      (20 * 1000 * 1000) /* 20 MHz (80 MHz / 4): reliable ST7789V & breadboard speed; max 27 MHz */

#if (ST7789_ROTATION == 0) || (ST7789_ROTATION == 2)
    #define ST7789_WIDTH        240
    #define ST7789_HEIGHT       320
#else
    #define ST7789_WIDTH        320
    #define ST7789_HEIGHT       240
#endif

#define ST7789_X_SHIFT          0
#define ST7789_Y_SHIFT          0

/* Ping-Pong DMA Strip Buffer Sizing: 2 x (240 * 32 * 2) = 30,720 bytes (30.72 KB) */
#define ST7789_STRIP_ROWS       32
#define ST7789_STRIP_MAX_PIXELS (240 * ST7789_STRIP_ROWS)
#define ST7789_STRIP_BYTES      (ST7789_STRIP_MAX_PIXELS * 2)

/* RGB565 Color Palette */
#define COLOR_BLACK       0x0000
#define COLOR_WHITE       0xFFFF
#define COLOR_RED         0xF800
#define COLOR_GREEN       0x07E0
#define COLOR_BLUE        0x001F
#define COLOR_CYAN        0x07FF
#define COLOR_YELLOW      0xFFE0
#define COLOR_ORANGE      0xFD20
#define COLOR_MAGENTA     0xF81F
#define COLOR_DARK_BG     0x0842  /* Deep slate background (#080810) */
#define COLOR_PANEL_BG    0x10A3  /* Card surface (#101418) */
#define COLOR_GRID_LINE   0x2124  /* Subtle grid line */
#define COLOR_GRAY        0x8410
#define COLOR_LIGHT_GRAY  0xC618
#define COLOR_DARK_GREEN  0x03E0
#define COLOR_DARK_RED    0x8000

class ST7789_DMA {
public:
    ST7789_DMA();
    ~ST7789_DMA();

    /**
     * @brief Initializes VSPI host with DMA on the calling core (call from Core 0 vDisplayTask).
     */
    bool begin(int sckPin, int mosiPin, int csPin, int dcPin, int rstPin, int blkPin = -1);

    void setRotation(uint8_t rot);
    void invertColors(bool invert);
    void setBacklight(bool on);

    /* Core DMA Primitives */
    void fillScreen(uint16_t color);
    void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
    void drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
    void drawHLine(int16_t x, int16_t y, int16_t w, uint16_t color);
    void drawVLine(int16_t x, int16_t y, int16_t h, uint16_t color);
    void drawPixel(int16_t x, int16_t y, uint16_t color);
    void drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color);

    /* Single-Transaction DMA String Renderer */
    void drawString(int16_t x, int16_t y, const char *str, const FontDef &font, uint16_t fg, uint16_t bg);

    /* Asynchronous Ping-Pong DMA 8-bit Indexed Canvas Blitter */
    void blitIndexed8(int16_t x, int16_t y, int16_t w, int16_t h,
                      const uint8_t *indexedPixels, const uint16_t *swappedPalette);

    static inline uint16_t swap16(uint16_t c) {
        return (uint16_t)((c << 8) | (c >> 8));
    }

    uint32_t getDmaTransfers() const { return dmaTransfers_; }

private:
    spi_device_handle_t spi_;
    uint16_t *dmaBuf_[2];
    spi_transaction_t trans_[2];
    uint8_t nextBufIdx_;
    uint8_t inFlightCount_;
    int rstPin_;
    int blkPin_;
    bool initialized_;
    uint32_t dmaTransfers_;

    void drainDMA();
    uint16_t *acquireStripBuffer(uint8_t &outIdx);
    void queueStripBuffer(uint8_t idx, size_t byteLen);

    void writeCommand(uint8_t cmd);
    void writeCmdData(uint8_t cmd, const uint8_t *data, size_t len);
    void setAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
};

#endif /* ST7789_DMA_H_ */
