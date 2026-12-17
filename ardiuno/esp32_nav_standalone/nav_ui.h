/**
 * ============================================================================
 * @file    nav_ui.h
 * @brief   Dual-Page 240x320 Dashboard & Auto-Scaling 2D Trajectory Map for
 *          ST7789_DMA. Uses static layout chrome + cached dirty-string checks +
 *          8-bit indexed map buffer blitted via ping-pong SPI DMA.
 * ============================================================================
 */

#ifndef NAV_UI_H_
#define NAV_UI_H_

#include <Arduino.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "st7789_dma.h"
#include "nav_engine.h"

#define NAV_UI_MAX_TRAIL_POINTS  512
#define NAV_MAP_X                8
#define NAV_MAP_Y                32
#define NAV_MAP_W                224
#define NAV_MAP_H                160
#define NAV_MAP_SIGN_X           (+1)  // +1: +Y_W moves Right, -1: +Y_W moves Left
#define NAV_MAP_SIGN_Y           (-1)  // -1: +X_W moves Up,    +1: +X_W moves Down

enum UiStatusBadge {
    BADGE_SETTLING = 0,
    BADGE_CALIBRATING,
    BADGE_ZUPT,
    BADGE_MOVE,
    BADGE_PAUSED,
    BADGE_STALE
};

enum UiPage {
    PAGE_NAVIGATION = 0,
    PAGE_DIAGNOSTICS = 1
};

class NavUI {
public:
    NavUI() :
        tft_(NULL),
        mapCanvas_(NULL),
        currentPage_(PAGE_NAVIGATION),
        forceFullRedraw_(true),
        lastBadge_((UiStatusBadge)-1),
        lastTareEpoch_(0xFFFFFFFFUL),
        trailCount_(0),
        halfSpanM_(0.5f),
        uiFps_(0.0f) {
        clearCaches();
    }

    ~NavUI() {
        if (mapCanvas_) free(mapCanvas_);
    }

    bool begin(ST7789_DMA *tft) {
        tft_ = tft;
        mapCanvas_ = (uint8_t *)malloc(NAV_MAP_W * NAV_MAP_H);
        if (!mapCanvas_) {
            return false;
        }

        // Pre-swap 8-bit indexed map palette for zero-overhead DMA expansion
        paletteSwapped_[0] = ST7789_DMA::swap16(COLOR_BLACK);      // 0: Map background
        paletteSwapped_[1] = ST7789_DMA::swap16(COLOR_GRID_LINE);  // 1: Minor grid lines
        paletteSwapped_[2] = ST7789_DMA::swap16(COLOR_GRAY);       // 2: Center axes & origin
        paletteSwapped_[3] = ST7789_DMA::swap16(COLOR_CYAN);       // 3: Trajectory path
        paletteSwapped_[4] = ST7789_DMA::swap16(COLOR_GREEN);      // 4: Cursor (ZUPT)
        paletteSwapped_[5] = ST7789_DMA::swap16(COLOR_YELLOW);     // 5: Cursor (MOVE)
        paletteSwapped_[6] = ST7789_DMA::swap16(0x39E7);           // 6: Border frame

        trail_[0] = { 0.0f, 0.0f, 0 };
        trailCount_ = 1;
        forceFullRedraw_ = true;
        return true;
    }

    void togglePage() {
        currentPage_ = (currentPage_ == PAGE_NAVIGATION) ? PAGE_DIAGNOSTICS : PAGE_NAVIGATION;
        forceFullRedraw_ = true;
    }

    UiPage getPage() const { return currentPage_; }

    /**
     * @brief Drains newly emitted trajectory vertices from Core 1's SPSC queue
     *        into Core 0's local 512-vertex array and detects Tare resets.
     */
    void syncTrail(NavEngine &engine, const NavSnapshot &snap) {
        if (snap.tare_epoch != lastTareEpoch_) {
            lastTareEpoch_ = snap.tare_epoch;
            trailCount_ = 1;
            trail_[0] = { 0.0f, 0.0f, lastTareEpoch_ };
            halfSpanM_ = 0.5f;
        }

        TrailVertex v;
        while (engine.popTrailVertex(v)) {
            if (v.epoch != lastTareEpoch_) {
                continue; // Discard vertices emitted before the latest tare
            }
            if (trailCount_ < NAV_UI_MAX_TRAIL_POINTS) {
                trail_[trailCount_++] = v;
            } else {
                // Decimate by 2x if trail exceeds 512 points so whole history remains visible
                uint16_t writeIdx = 0;
                for (uint16_t i = 0; i < trailCount_; i += 2) {
                    trail_[writeIdx++] = trail_[i];
                }
                trailCount_ = writeIdx;
                if (trailCount_ < NAV_UI_MAX_TRAIL_POINTS) {
                    trail_[trailCount_++] = v;
                }
            }
        }
    }

    void render(const NavSnapshot &snap, UiStatusBadge badge, float fps) {
        if (!tft_ || !mapCanvas_) return;
        uiFps_ = fps;

        if (forceFullRedraw_) {
            drawStaticChrome();
            clearCaches();
            lastBadge_ = (UiStatusBadge)-1;
            forceFullRedraw_ = false;
        }

        drawStatusBadge(badge);

        if (currentPage_ == PAGE_NAVIGATION) {
            renderNavigationPage(snap, badge);
        } else {
            renderDiagnosticsPage(snap);
        }
    }

private:
    ST7789_DMA *tft_;
    uint8_t *mapCanvas_;
    uint16_t paletteSwapped_[7];
    UiPage currentPage_;
    bool forceFullRedraw_;
    UiStatusBadge lastBadge_;
    uint32_t lastTareEpoch_;

    TrailVertex trail_[NAV_UI_MAX_TRAIL_POINTS];
    uint16_t trailCount_;
    float halfSpanM_;
    float uiFps_;

    // Cached strings to skip unnecessary SPI redraws (40 bytes prevents truncation)
    char cStr_[12][40];

    void clearCaches() {
        for (int i = 0; i < 12; i++) cStr_[i][0] = '\0';
    }

    void drawCachedString(int cacheIdx, int16_t x, int16_t y, const char *txt,
                          const FontDef &font, uint16_t fg, uint16_t bg) {
        if (strcmp(cStr_[cacheIdx], txt) != 0) {
            strncpy(cStr_[cacheIdx], txt, sizeof(cStr_[cacheIdx]) - 1);
            cStr_[cacheIdx][sizeof(cStr_[cacheIdx]) - 1] = '\0';
            tft_->drawString(x, y, txt, font, fg, bg);
        }
    }

    void drawStaticChrome() {
        tft_->fillScreen(COLOR_DARK_BG);
        tft_->fillRect(0, 0, ST7789_WIDTH, 28, COLOR_PANEL_BG);
        tft_->drawHLine(0, 28, ST7789_WIDTH, COLOR_CYAN);
        tft_->drawString(8, 5, (currentPage_ == PAGE_NAVIGATION) ? "NAV-2D   " : "IMU-DIAG",
                         Font_11x18, COLOR_WHITE, COLOR_PANEL_BG);

        if (currentPage_ == PAGE_NAVIGATION) {
            tft_->drawString(8,   212, "X:",   Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(124, 212, "Y:",   Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8,   236, "Z:",   Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(124, 236, "D:",   Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8,   260, "V:",   Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(124, 260, "YAW:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawHLine(6, 285, ST7789_WIDTH - 12, COLOR_GRID_LINE);
            tft_->drawString(8, 291, "SW1: 1x=Tare 2x=Page Hold=Pause", Font_7x10, COLOR_LIGHT_GRAY, COLOR_DARK_BG);
        } else {
            tft_->drawString(8, 36, "ATTITUDE (NWU)", Font_7x10, COLOR_CYAN, COLOR_DARK_BG);
            tft_->drawString(8, 50, "R:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8, 72, "P:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8, 94, "Y:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);

            tft_->drawHLine(6, 118, ST7789_WIDTH - 12, COLOR_GRID_LINE);
            tft_->drawString(8, 124, "WORLD LINEAR ACCEL (mm/s^2)", Font_7x10, COLOR_CYAN, COLOR_DARK_BG);
            tft_->drawString(8, 138, "aX:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8, 160, "aY:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);
            tft_->drawString(8, 182, "aZ:", Font_11x18, COLOR_GRAY, COLOR_DARK_BG);

            tft_->drawHLine(6, 206, ST7789_WIDTH - 12, COLOR_GRID_LINE);
            tft_->drawString(8, 212, "CALIBRATION & TIMING JITTER", Font_7x10, COLOR_CYAN, COLOR_DARK_BG);
            tft_->drawString(8, 304, "SW1: 1x=Tare 2x=Map Hold=Pause", Font_7x10, COLOR_LIGHT_GRAY, COLOR_DARK_BG);
        }
    }

    void drawStatusBadge(UiStatusBadge badge) {
        if (badge == lastBadge_) return;
        lastBadge_ = badge;

        const char *label = "SETTLE";
        uint16_t bg = COLOR_YELLOW;
        uint16_t fg = COLOR_BLACK;

        switch (badge) {
            case BADGE_SETTLING:    label = "SETTLE"; bg = COLOR_YELLOW;     fg = COLOR_BLACK; break;
            case BADGE_CALIBRATING: label = "CALIB "; bg = COLOR_ORANGE;     fg = COLOR_BLACK; break;
            case BADGE_ZUPT:        label = " ZUPT "; bg = COLOR_DARK_GREEN; fg = COLOR_WHITE; break;
            case BADGE_MOVE:        label = " MOVE "; bg = COLOR_BLUE;       fg = COLOR_WHITE; break;
            case BADGE_PAUSED:      label = "PAUSED"; bg = COLOR_DARK_RED;   fg = COLOR_WHITE; break;
            case BADGE_STALE:       label = "STALE "; bg = COLOR_RED;        fg = COLOR_WHITE; break;
        }

        tft_->fillRect(156, 3, 78, 22, bg);
        tft_->drawString(162, 5, label, Font_11x18, fg, bg);
    }

    /* ========================================================================
     * 8-bit Indexed Canvas Drawing Helpers (Zero SPI calls until blit!)
     * ======================================================================== */
    inline void mapSetPx(int16_t x, int16_t y, uint8_t colorIdx) {
        if (x >= 0 && x < NAV_MAP_W && y >= 0 && y < NAV_MAP_H) {
            mapCanvas_[y * NAV_MAP_W + x] = colorIdx;
        }
    }

    void mapDrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1, uint8_t colorIdx) {
        int16_t dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int16_t dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int16_t err = dx + dy;
        for (;;) {
            mapSetPx(x0, y0, colorIdx);
            if (x0 == x1 && y0 == y1) break;
            int16_t e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }

    void renderMapCanvas(const NavSnapshot &snap, UiStatusBadge badge) {
        // 1. Update auto-scaling bounds around Origin (0, 0)
        float maxCoord = 0.1f;
        for (uint16_t i = 0; i < trailCount_; i++) {
            float ax = fabsf(trail_[i].x);
            float ay = fabsf(trail_[i].y);
            if (ax > maxCoord) maxCoord = ax;
            if (ay > maxCoord) maxCoord = ay;
        }
        if (fabsf(snap.px) > maxCoord) maxCoord = fabsf(snap.px);
        if (fabsf(snap.py) > maxCoord) maxCoord = fabsf(snap.py);

        static const float kScales[] = { 0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 25.0f, 50.0f };
        halfSpanM_ = kScales[6];
        for (size_t i = 0; i < sizeof(kScales) / sizeof(kScales[0]); i++) {
            if (maxCoord <= kScales[i] * 0.85f) {
                halfSpanM_ = kScales[i];
                break;
            }
        }

        // 2. Clear 8-bit indexed map buffer
        memset(mapCanvas_, 0, NAV_MAP_W * NAV_MAP_H);

        // 3. Draw Grid & Axes
        int16_t cx = NAV_MAP_W / 2;
        int16_t cy = NAV_MAP_H / 2;

        for (int16_t gx = 28; gx < NAV_MAP_W; gx += 28) {
            for (int16_t y = 1; y < NAV_MAP_H - 1; y++) mapSetPx(gx, y, 1);
        }
        for (int16_t gy = 20; gy < NAV_MAP_H; gy += 20) {
            for (int16_t x = 1; x < NAV_MAP_W - 1; x++) mapSetPx(x, gy, 1);
        }
        for (int16_t x = 1; x < NAV_MAP_W - 1; x++) mapSetPx(x, cy, 2);
        for (int16_t y = 1; y < NAV_MAP_H - 1; y++) mapSetPx(cx, y, 2);

        // Map Border
        for (int16_t x = 0; x < NAV_MAP_W; x++) {
            mapSetPx(x, 0, 6);
            mapSetPx(x, NAV_MAP_H - 1, 6);
        }
        for (int16_t y = 0; y < NAV_MAP_H; y++) {
            mapSetPx(0, y, 6);
            mapSetPx(NAV_MAP_W - 1, y, 6);
        }

        // Coordinate Projection onto Screen (configurable via NAV_MAP_SIGN_X / NAV_MAP_SIGN_Y)
        float pxPerMeter = ((float)NAV_MAP_H * 0.45f) / halfSpanM_;
        auto toScreenX = [&](float wx, float wy) -> int16_t {
            (void)wx;
            return (int16_t)(cx + (NAV_MAP_SIGN_X) * (int16_t)roundf(wy * pxPerMeter));
        };
        auto toScreenY = [&](float wx, float wy) -> int16_t {
            (void)wy;
            return (int16_t)(cy + (NAV_MAP_SIGN_Y) * (int16_t)roundf(wx * pxPerMeter));
        };

        // 4. Draw Breadcrumb Trajectory Trail
        for (uint16_t i = 1; i < trailCount_; i++) {
            int16_t x0 = toScreenX(trail_[i - 1].x, trail_[i - 1].y);
            int16_t y0 = toScreenY(trail_[i - 1].x, trail_[i - 1].y);
            int16_t x1 = toScreenX(trail_[i].x, trail_[i].y);
            int16_t y1 = toScreenY(trail_[i].x, trail_[i].y);
            mapDrawLine(x0, y0, x1, y1, 3);
        }

        // Connect last trail vertex to live current position
        int16_t curSX = toScreenX(snap.px, snap.py);
        int16_t curSY = toScreenY(snap.px, snap.py);
        if (trailCount_ > 0) {
            int16_t lx = toScreenX(trail_[trailCount_ - 1].x, trail_[trailCount_ - 1].y);
            int16_t ly = toScreenY(trail_[trailCount_ - 1].x, trail_[trailCount_ - 1].y);
            mapDrawLine(lx, ly, curSX, curSY, 3);
        }

        // 5. Draw Current Position Marker (5x5 cross/dot)
        uint8_t cursorColor = (badge == BADGE_MOVE) ? 5 : 4;
        for (int16_t dy = -2; dy <= 2; dy++) {
            for (int16_t dx = -2; dx <= 2; dx++) {
                mapSetPx(curSX + dx, curSY + dy, cursorColor);
            }
        }

        // 6. Ping-Pong DMA Blit to ST7789!
        tft_->blitIndexed8(NAV_MAP_X, NAV_MAP_Y, NAV_MAP_W, NAV_MAP_H, mapCanvas_, paletteSwapped_);
    }

    void renderNavigationPage(const NavSnapshot &snap, UiStatusBadge badge) {
        renderMapCanvas(snap, badge);

        char buf[40];
        snprintf(buf, sizeof(buf), "Grid:+/-%4.1fm Pts:%-3u FPS:%2.0f ", halfSpanM_, trailCount_, uiFps_);
        drawCachedString(0, 8, 196, buf, Font_7x10, COLOR_GRAY, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+7.3f", snap.px);
        drawCachedString(1, 32, 212, buf, Font_11x18, COLOR_WHITE, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+7.3f", snap.py);
        drawCachedString(2, 148, 212, buf, Font_11x18, COLOR_WHITE, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+7.3f", snap.pz);
        drawCachedString(3, 32, 236, buf, Font_11x18, COLOR_WHITE, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%7.3f", snap.path_length);
        drawCachedString(4, 148, 236, buf, Font_11x18, COLOR_CYAN, COLOR_DARK_BG);

        float speed = sqrtf(snap.vx * snap.vx + snap.vy * snap.vy + snap.vz * snap.vz);
        snprintf(buf, sizeof(buf), "%5.2fm/s", speed);
        drawCachedString(5, 32, 260, buf, Font_11x18, COLOR_YELLOW, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+6.1f", snap.yaw);
        drawCachedString(6, 170, 260, buf, Font_11x18, COLOR_GREEN, COLOR_DARK_BG);

        if (snap.imu_stale) {
            snprintf(buf, sizeof(buf), "IMU:STALE! Err:%-4lu SW1:%s",
                     (unsigned long)snap.i2c_errors, snap.sw1_active ? "ON " : "OFF");
        } else {
            snprintf(buf, sizeof(buf), "IMU:%5.1fHz dt:%4luus SW1:%s",
                     snap.imu_rate_hz, (unsigned long)snap.last_dt_us, snap.sw1_active ? "ON " : "OFF");
        }
        drawCachedString(7, 8, 304, buf, Font_7x10, snap.imu_stale ? COLOR_RED : COLOR_GRAY, COLOR_DARK_BG);
    }

    void renderDiagnosticsPage(const NavSnapshot &snap) {
        char buf[40];

        snprintf(buf, sizeof(buf), "%+7.2f deg", snap.roll);
        drawCachedString(0, 34, 50, buf, Font_11x18, COLOR_WHITE, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+7.2f deg", snap.pitch);
        drawCachedString(1, 34, 72, buf, Font_11x18, COLOR_WHITE, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "%+7.2f deg", snap.yaw);
        drawCachedString(2, 34, 94, buf, Font_11x18, COLOR_CYAN, COLOR_DARK_BG);

        int ax_mm = (int)roundf(snap.raw_lin_ax * 1000.0f);
        int ay_mm = (int)roundf(snap.raw_lin_ay * 1000.0f);
        int az_mm = (int)roundf(snap.raw_lin_az * 1000.0f);

        snprintf(buf, sizeof(buf), "%+6d mm/s2", ax_mm);
        drawCachedString(3, 44, 138, buf, Font_11x18, COLOR_GREEN, COLOR_DARK_BG);
        snprintf(buf, sizeof(buf), "%+6d mm/s2", ay_mm);
        drawCachedString(4, 44, 160, buf, Font_11x18, COLOR_GREEN, COLOR_DARK_BG);
        snprintf(buf, sizeof(buf), "%+6d mm/s2", az_mm);
        drawCachedString(5, 44, 182, buf, Font_11x18, COLOR_GREEN, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "G-Bias: %.1f, %.1f, %.1f      ",
                 snap.gyro_bias_x, snap.gyro_bias_y, snap.gyro_bias_z);
        drawCachedString(6, 8, 226, buf, Font_7x10, COLOR_WHITE, COLOR_DARK_BG);

        float scalePct = ((snap.accel_scale_lsb - 16384.0f) / 16384.0f) * 100.0f;
        snprintf(buf, sizeof(buf), "1g-Norm: %.0f LSB/g (%+.1f%%)   ", snap.accel_scale_lsb, scalePct);
        drawCachedString(7, 8, 240, buf, Font_7x10, COLOR_WHITE, COLOR_DARK_BG);

        if (snap.imu_stale) {
            snprintf(buf, sizeof(buf), "IMU:STALE  OK:%-6lu Err:%-3lu",
                     (unsigned long)snap.imu_reads_ok, (unsigned long)snap.i2c_errors);
        } else {
            snprintf(buf, sizeof(buf), "IMU:%5.1fHz OK:%-6lu Err:%-3lu",
                     snap.imu_rate_hz, (unsigned long)snap.imu_reads_ok, (unsigned long)snap.i2c_errors);
        }
        drawCachedString(8, 8, 254, buf, Font_7x10, snap.imu_stale ? COLOR_RED : COLOR_LIGHT_GRAY, COLOR_DARK_BG);

        uint32_t minDt = (snap.min_dt_us == 0xFFFFFFFFUL) ? 0 : snap.min_dt_us;
        snprintf(buf, sizeof(buf), "dt:%4luus[%4lu..%4lu] Z:%-5lu",
                 (unsigned long)snap.last_dt_us, (unsigned long)minDt, (unsigned long)snap.max_dt_us,
                 (unsigned long)snap.zupt_count);
        drawCachedString(9, 8, 268, buf, Font_7x10, COLOR_YELLOW, COLOR_DARK_BG);

        snprintf(buf, sizeof(buf), "UI:%4.1f FPS | DMA:%-8lu",
                 uiFps_, (unsigned long)tft_->getDmaTransfers());
        drawCachedString(10, 8, 282, buf, Font_7x10, COLOR_CYAN, COLOR_DARK_BG);
    }
};

#endif /* NAV_UI_H_ */
