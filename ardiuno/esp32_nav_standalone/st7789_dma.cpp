/**
 * ============================================================================
 * @file    st7789_dma.cpp
 * @brief   ESP-IDF SPI2_HOST (VSPI) Ping-Pong DMA ST7789V Driver Implementation.
 *          Synchronizes DC pin transitions via pre_cb and strictly enforces
 *          DMA buffer ownership through spi_device_get_trans_result().
 * ============================================================================
 */

#include "st7789_dma.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "esp_heap_caps.h"
#include <string.h>

#define ST7789_CMD_SLPOUT   0x11
#define ST7789_CMD_NORON    0x13
#define ST7789_CMD_INVOFF   0x20
#define ST7789_CMD_INVON    0x21
#define ST7789_CMD_DISPON   0x29
#define ST7789_CMD_CASET    0x2A
#define ST7789_CMD_RASET    0x2B
#define ST7789_CMD_RAMWR    0x2C
#define ST7789_CMD_MADCTL   0x36
#define ST7789_CMD_COLMOD   0x3A

#define MADCTL_MY   0x80
#define MADCTL_MX   0x40
#define MADCTL_MV   0x20
#define MADCTL_RGB  0x00

static int s_dc_pin = -1;

/* Executed inside SPI driver right before clocking out each transaction (IRAM-safe) */
static void IRAM_ATTR st7789_pre_cb(spi_transaction_t *t) {
    int pin = s_dc_pin;
    if (pin < 0) return;
    int dc_level = (int)(uintptr_t)t->user;
    if (pin < 32) {
        if (dc_level) GPIO.out_w1ts = (1UL << pin);
        else          GPIO.out_w1tc = (1UL << pin);
    } else {
        if (dc_level) GPIO.out1_w1ts.val = (1UL << (pin - 32));
        else          GPIO.out1_w1tc.val = (1UL << (pin - 32));
    }
}

ST7789_DMA::ST7789_DMA() :
    spi_(NULL),
    nextBufIdx_(0),
    inFlightCount_(0),
    rstPin_(-1),
    blkPin_(-1),
    initialized_(false),
    dmaTransfers_(0) {
    dmaBuf_[0] = NULL;
    dmaBuf_[1] = NULL;
    memset(trans_, 0, sizeof(trans_));
}

ST7789_DMA::~ST7789_DMA() {
    drainDMA();
    if (dmaBuf_[0]) heap_caps_free(dmaBuf_[0]);
    if (dmaBuf_[1]) heap_caps_free(dmaBuf_[1]);
}

bool ST7789_DMA::begin(int sckPin, int mosiPin, int csPin, int dcPin, int rstPin, int blkPin) {
    s_dc_pin = dcPin;
    rstPin_ = rstPin;
    blkPin_ = blkPin;

    // 1. Allocate Dual 15,360-byte (30.72 KB Total) 32-bit Aligned DMA Strip Buffers
    dmaBuf_[0] = (uint16_t *)heap_caps_malloc(ST7789_STRIP_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    dmaBuf_[1] = (uint16_t *)heap_caps_malloc(ST7789_STRIP_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!dmaBuf_[0] || !dmaBuf_[1]) {
        return false;
    }
    memset(dmaBuf_[0], 0, ST7789_STRIP_BYTES);
    memset(dmaBuf_[1], 0, ST7789_STRIP_BYTES);

    // 2. Configure Control GPIOs (DC, RST, BLK)
    gpio_config_t io_conf = {};
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;

    io_conf.pin_bit_mask = (1ULL << dcPin) | (1ULL << rstPin);
    if (blkPin >= 0) {
        io_conf.pin_bit_mask |= (1ULL << blkPin);
    }
    gpio_config(&io_conf);

    gpio_set_level((gpio_num_t)dcPin, 1);
    gpio_set_level((gpio_num_t)rstPin, 1);
    if (blkPin >= 0) {
        gpio_set_level((gpio_num_t)blkPin, 0); // Keep backlight off during init reset
    }

    // 3. Configure VSPI (SPI3_HOST on classic ESP32) Bus with DMA
    spi_bus_config_t buscfg = {};
    buscfg.mosi_io_num = mosiPin;
    buscfg.miso_io_num = -1;
    buscfg.sclk_io_num = sckPin;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;
    buscfg.max_transfer_sz = ST7789_STRIP_BYTES;

    esp_err_t ret = spi_bus_initialize(SPI3_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        return false;
    }

    // 4. Attach ST7789 Device with Pre-Transfer DC Callback
    spi_device_interface_config_t devcfg = {};
    devcfg.clock_speed_hz = ST7789_SPI_FREQ_HZ;
    devcfg.mode = 0; // SPI Mode 0 (CPOL=0, CPHA=0) - standard for CS-gated ST7789 modules
    devcfg.spics_io_num = csPin;
    devcfg.queue_size = 4;
    devcfg.pre_cb = st7789_pre_cb;

    ret = spi_bus_add_device(SPI3_HOST, &devcfg, &spi_);
    if (ret != ESP_OK) {
        return false;
    }

    // 5. Hardware Reset Pulse
    gpio_set_level((gpio_num_t)rstPin_, 0);
    vTaskDelay(pdMS_TO_TICKS(15));
    gpio_set_level((gpio_num_t)rstPin_, 1);
    vTaskDelay(pdMS_TO_TICKS(25));

    // 6. ST7789 Initialization Sequence (Synchronized Register Commands)
    const uint8_t colmod = 0x55; // 16-bit RGB565
    writeCmdData(ST7789_CMD_COLMOD, &colmod, 1);

    const uint8_t porch[] = { 0x0C, 0x0C, 0x00, 0x33, 0x33 };
    writeCmdData(0xB2, porch, sizeof(porch));

    setRotation(ST7789_ROTATION);

    const uint8_t gateCtrl = 0x35;  writeCmdData(0xB7, &gateCtrl, 1);
    const uint8_t vcom     = 0x19;  writeCmdData(0xBB, &vcom, 1);
    const uint8_t lcmCtrl  = 0x2C;  writeCmdData(0xC0, &lcmCtrl, 1);
    const uint8_t vdvEn    = 0x01;  writeCmdData(0xC2, &vdvEn, 1);
    const uint8_t vrhSet   = 0x12;  writeCmdData(0xC3, &vrhSet, 1);
    const uint8_t vdvSet   = 0x20;  writeCmdData(0xC4, &vdvSet, 1);
    const uint8_t frCtrl   = 0x0F;  writeCmdData(0xC6, &frCtrl, 1); // 60 Hz
    const uint8_t pwrCtrl[] = { 0xA4, 0xA1 };
    writeCmdData(0xD0, pwrCtrl, sizeof(pwrCtrl));

    const uint8_t pvGamma[] = { 0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F, 0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23 };
    writeCmdData(0xE0, pvGamma, sizeof(pvGamma));

    const uint8_t nvGamma[] = { 0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F, 0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23 };
    writeCmdData(0xE1, nvGamma, sizeof(nvGamma));

    invertColors(ST7789_INVERT_COLORS != 0);

    writeCommand(ST7789_CMD_SLPOUT);
    vTaskDelay(pdMS_TO_TICKS(120));
    writeCommand(ST7789_CMD_NORON);
    writeCommand(ST7789_CMD_DISPON);
    vTaskDelay(pdMS_TO_TICKS(20));

    initialized_ = true;
    fillScreen(COLOR_BLACK);
    setBacklight(true);
    return true;
}

void ST7789_DMA::setBacklight(bool on) {
    if (blkPin_ >= 0) {
        gpio_set_level((gpio_num_t)blkPin_, on ? 1 : 0);
    }
}

void ST7789_DMA::invertColors(bool invert) {
    writeCommand(invert ? ST7789_CMD_INVON : ST7789_CMD_INVOFF);
}

void ST7789_DMA::setRotation(uint8_t rot) {
    uint8_t madctl = MADCTL_RGB;
    switch (rot & 3) {
        case 0: madctl = MADCTL_MX | MADCTL_MY | MADCTL_RGB; break;
        case 1: madctl = MADCTL_MY | MADCTL_MV | MADCTL_RGB; break;
        case 2: madctl = MADCTL_RGB; break;
        case 3: madctl = MADCTL_MX | MADCTL_MV | MADCTL_RGB; break;
    }
    writeCmdData(ST7789_CMD_MADCTL, &madctl, 1);
}

/* ============================================================================
 * Strict DMA Ownership & Synchronized Command Helpers
 * ============================================================================ */

void ST7789_DMA::drainDMA() {
    spi_transaction_t *done = NULL;
    while (inFlightCount_ > 0) {
        if (spi_device_get_trans_result(spi_, &done, pdMS_TO_TICKS(250)) != ESP_OK) {
            inFlightCount_ = 0;
            break;
        }
        inFlightCount_--;
    }
}

uint16_t *ST7789_DMA::acquireStripBuffer(uint8_t &outIdx) {
    // Wait strictly for the oldest FIFO transaction if both buffers are currently in flight
    if (inFlightCount_ >= 2) {
        spi_transaction_t *done = NULL;
        if (spi_device_get_trans_result(spi_, &done, pdMS_TO_TICKS(250)) == ESP_OK) {
            inFlightCount_--;
        } else {
            inFlightCount_ = 0;
        }
    }
    outIdx = nextBufIdx_;
    nextBufIdx_ ^= 1;
    return dmaBuf_[outIdx];
}

void ST7789_DMA::queueStripBuffer(uint8_t idx, size_t byteLen) {
    if (byteLen == 0) return;
    memset(&trans_[idx], 0, sizeof(spi_transaction_t));
    trans_[idx].length = byteLen * 8;
    trans_[idx].tx_buffer = dmaBuf_[idx];
    trans_[idx].user = (void *)1; // DC = 1 (Pixel Data)
    if (spi_device_queue_trans(spi_, &trans_[idx], pdMS_TO_TICKS(250)) == ESP_OK) {
        inFlightCount_++;
        dmaTransfers_++;
    }
}

void ST7789_DMA::writeCommand(uint8_t cmd) {
    // Drain all active pixel DMA transfers before dropping DC to command mode
    drainDMA();
    spi_transaction_t t = {};
    t.flags = SPI_TRANS_USE_TXDATA;
    t.length = 8;
    t.tx_data[0] = cmd;
    t.user = (void *)0; // DC = 0 (Command)
    spi_device_polling_transmit(spi_, &t);
}

void ST7789_DMA::writeCmdData(uint8_t cmd, const uint8_t *data, size_t len) {
    writeCommand(cmd);
    if (len == 0 || data == NULL) return;

    if (len <= 4) {
        spi_transaction_t t = {};
        t.flags = SPI_TRANS_USE_TXDATA;
        t.length = len * 8;
        memcpy(t.tx_data, data, len);
        t.user = (void *)1; // DC = 1 (Data)
        spi_device_polling_transmit(spi_, &t);
    } else {
        // Larger init tables (e.g., 14-byte Gamma LUT) copied into DMA-capable buffer
        uint8_t idx;
        uint16_t *buf = acquireStripBuffer(idx);
        memcpy(buf, data, len);
        memset(&trans_[idx], 0, sizeof(spi_transaction_t));
        trans_[idx].length = len * 8;
        trans_[idx].tx_buffer = buf;
        trans_[idx].user = (void *)1;
        if (spi_device_queue_trans(spi_, &trans_[idx], pdMS_TO_TICKS(250)) == ESP_OK) {
            inFlightCount_++;
            drainDMA();
        }
    }
}

void ST7789_DMA::setAddressWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1) {
    uint16_t xs = x0 + ST7789_X_SHIFT;
    uint16_t xe = x1 + ST7789_X_SHIFT;
    uint16_t ys = y0 + ST7789_Y_SHIFT;
    uint16_t ye = y1 + ST7789_Y_SHIFT;

    uint8_t colData[4] = { (uint8_t)(xs >> 8), (uint8_t)(xs & 0xFF), (uint8_t)(xe >> 8), (uint8_t)(xe & 0xFF) };
    writeCmdData(ST7789_CMD_CASET, colData, 4);

    uint8_t rowData[4] = { (uint8_t)(ys >> 8), (uint8_t)(ys & 0xFF), (uint8_t)(ye >> 8), (uint8_t)(ye & 0xFF) };
    writeCmdData(ST7789_CMD_RASET, rowData, 4);

    writeCommand(ST7789_CMD_RAMWR);
}

/* ============================================================================
 * High-Speed DMA Graphics Primitives
 * ============================================================================ */

void ST7789_DMA::fillScreen(uint16_t color) {
    fillRect(0, 0, ST7789_WIDTH, ST7789_HEIGHT, color);
}

void ST7789_DMA::fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (!initialized_ || w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (w <= 0 || h <= 0 || x >= ST7789_WIDTH || y >= ST7789_HEIGHT) return;
    if (x + w > ST7789_WIDTH)  w = ST7789_WIDTH - x;
    if (y + h > ST7789_HEIGHT) h = ST7789_HEIGHT - y;

    setAddressWindow((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));

    uint16_t swapped = swap16(color);
    uint32_t totalPixels = (uint32_t)w * (uint32_t)h;
    uint32_t firstChunkPixels = (totalPixels > ST7789_STRIP_MAX_PIXELS) ? ST7789_STRIP_MAX_PIXELS : totalPixels;

    // Pre-fill buffer 0 once; if multiple chunks needed, reuse pre-filled buffer safely after drain,
    // or ping-pong both buffers for back-to-back zero-stall streaming!
    uint8_t idx0;
    uint16_t *buf0 = acquireStripBuffer(idx0);
    for (uint32_t i = 0; i < firstChunkPixels; i++) {
        buf0[i] = swapped;
    }

    uint32_t remaining = totalPixels;
    uint32_t send0 = (remaining > ST7789_STRIP_MAX_PIXELS) ? ST7789_STRIP_MAX_PIXELS : remaining;
    queueStripBuffer(idx0, send0 * 2);
    remaining -= send0;

    if (remaining > 0) {
        uint8_t idx1;
        uint16_t *buf1 = acquireStripBuffer(idx1);
        uint32_t secondChunkPixels = (remaining > ST7789_STRIP_MAX_PIXELS) ? ST7789_STRIP_MAX_PIXELS : remaining;
        for (uint32_t i = 0; i < secondChunkPixels; i++) {
            buf1[i] = swapped;
        }
        queueStripBuffer(idx1, secondChunkPixels * 2);
        remaining -= secondChunkPixels;

        // Both buffers now contain swapped color; alternate safely via acquireStripBuffer()
        while (remaining > 0) {
            uint8_t idx;
            acquireStripBuffer(idx); // Guarantees DMA finished reading dmaBuf_[idx], preserving contents!
            uint32_t chunk = (remaining > ST7789_STRIP_MAX_PIXELS) ? ST7789_STRIP_MAX_PIXELS : remaining;
            queueStripBuffer(idx, chunk * 2);
            remaining -= chunk;
        }
    }

    drainDMA();
}

void ST7789_DMA::drawHLine(int16_t x, int16_t y, int16_t w, uint16_t color) {
    fillRect(x, y, w, 1, color);
}

void ST7789_DMA::drawVLine(int16_t x, int16_t y, int16_t h, uint16_t color) {
    fillRect(x, y, 1, h, color);
}

void ST7789_DMA::drawRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
    if (w <= 0 || h <= 0) return;
    drawHLine(x, y, w, color);
    drawHLine(x, y + h - 1, w, color);
    drawVLine(x, y, h, color);
    drawVLine(x + w - 1, y, h, color);
}

void ST7789_DMA::drawPixel(int16_t x, int16_t y, uint16_t color) {
    if (!initialized_ || x < 0 || x >= ST7789_WIDTH || y < 0 || y >= ST7789_HEIGHT) return;
    setAddressWindow((uint16_t)x, (uint16_t)y, (uint16_t)x, (uint16_t)y);
    uint8_t px[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xFF) };
    spi_transaction_t t = {};
    t.flags = SPI_TRANS_USE_TXDATA;
    t.length = 16;
    t.tx_data[0] = px[0];
    t.tx_data[1] = px[1];
    t.user = (void *)1;
    spi_device_polling_transmit(spi_, &t);
}

void ST7789_DMA::drawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint16_t color) {
    if (y0 == y1) {
        if (x0 > x1) { int16_t t = x0; x0 = x1; x1 = t; }
        drawHLine(x0, y0, x1 - x0 + 1, color);
        return;
    }
    if (x0 == x1) {
        if (y0 > y1) { int16_t t = y0; y0 = y1; y1 = t; }
        drawVLine(x0, y0, y1 - y0 + 1, color);
        return;
    }

    bool steep = abs(y1 - y0) > abs(x1 - x0);
    if (steep) { int16_t t = x0; x0 = y0; y0 = t; t = x1; x1 = y1; y1 = t; }
    if (x0 > x1) { int16_t t = x0; x0 = x1; x1 = t; t = y0; y0 = y1; y1 = t; }

    int16_t dx = x1 - x0;
    int16_t dy = abs(y1 - y0);
    int16_t err = dx / 2;
    int16_t ystep = (y0 < y1) ? 1 : -1;

    for (; x0 <= x1; x0++) {
        if (steep) drawPixel(y0, x0, color);
        else       drawPixel(x0, y0, color);
        err -= dy;
        if (err < 0) {
            y0 += ystep;
            err += dx;
        }
    }
}

void ST7789_DMA::drawString(int16_t x, int16_t y, const char *str, const FontDef &font, uint16_t fg, uint16_t bg) {
    if (!initialized_ || !str || !*str) return;
    if (x < 0 || x >= ST7789_WIDTH || y < 0 || y + font.height > ST7789_HEIGHT) return;

    size_t maxChars = (size_t)(ST7789_WIDTH - x) / font.width;
    if (maxChars == 0) return;

    size_t len = strlen(str);
    if (len > maxChars) len = maxChars;

    // Ensure rendered string fits inside one DMA strip buffer (e.g. 240 * 26 = 6240 px < 7680 px!)
    uint16_t totalW = (uint16_t)(len * font.width);
    uint16_t totalH = font.height;
    uint32_t totalPixels = (uint32_t)totalW * (uint32_t)totalH;

    if (totalPixels > ST7789_STRIP_MAX_PIXELS) {
        // Split long strings safely
        size_t chunkChars = ST7789_STRIP_MAX_PIXELS / ((uint32_t)font.width * totalH);
        if (chunkChars == 0) return;
        char sub[32];
        if (chunkChars >= sizeof(sub)) chunkChars = sizeof(sub) - 1;
        memcpy(sub, str, chunkChars);
        sub[chunkChars] = '\0';
        drawString(x, y, sub, font, fg, bg);
        drawString(x + (int16_t)(chunkChars * font.width), y, str + chunkChars, font, fg, bg);
        return;
    }

    uint16_t fgSwapped = swap16(fg);
    uint16_t bgSwapped = swap16(bg);

    uint8_t idx;
    uint16_t *buf = acquireStripBuffer(idx);

    // Render entire string into DMA buffer in row-major order (single SPI DMA burst!)
    for (uint16_t row = 0; row < totalH; row++) {
        uint16_t *dstRow = buf + (uint32_t)row * totalW;
        for (size_t c = 0; c < len; c++) {
            char ch = str[c];
            if (ch < 32 || ch > 126) ch = ' ';
            uint16_t glyphRow = font.data[(uint32_t)(ch - 32) * font.height + row];
            uint16_t *dstChar = dstRow + c * font.width;
            for (uint8_t col = 0; col < font.width; col++) {
                dstChar[col] = ((glyphRow << col) & 0x8000U) ? fgSwapped : bgSwapped;
            }
        }
    }

    setAddressWindow((uint16_t)x, (uint16_t)y, (uint16_t)(x + totalW - 1), (uint16_t)(y + totalH - 1));
    queueStripBuffer(idx, totalPixels * 2);
    drainDMA();
}

void ST7789_DMA::blitIndexed8(int16_t x, int16_t y, int16_t w, int16_t h,
                              const uint8_t *indexedPixels, const uint16_t *swappedPalette) {
    if (!initialized_ || !indexedPixels || !swappedPalette || w <= 0 || h <= 0) return;
    if (x < 0 || y < 0 || x + w > ST7789_WIDTH || y + h > ST7789_HEIGHT) return;

    uint16_t maxRowsPerStrip = (uint16_t)(ST7789_STRIP_MAX_PIXELS / (uint16_t)w);
    if (maxRowsPerStrip == 0) return;

    setAddressWindow((uint16_t)x, (uint16_t)y, (uint16_t)(x + w - 1), (uint16_t)(y + h - 1));

    int16_t rowOffset = 0;
    while (rowOffset < h) {
        uint16_t rows = (uint16_t)(h - rowOffset);
        if (rows > maxRowsPerStrip) rows = maxRowsPerStrip;

        uint8_t idx;
        uint16_t *dst = acquireStripBuffer(idx);
        const uint8_t *src = indexedPixels + (uint32_t)rowOffset * (uint32_t)w;
        uint32_t count = (uint32_t)rows * (uint32_t)w;

        for (uint32_t i = 0; i < count; i++) {
            dst[i] = swappedPalette[src[i]];
        }

        // Queue strip immediately; CPU moves on to prepare next strip into alternate buffer!
        queueStripBuffer(idx, count * 2);
        rowOffset += (int16_t)rows;
    }

    drainDMA();
}
