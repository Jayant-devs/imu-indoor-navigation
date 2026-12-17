/**
 * ============================================================================
 * @file    st7789_fonts.h
 * @brief   Monospace bitmap font declarations for ST7789 DMA Display Driver.
 * ============================================================================
 */

#ifndef ST7789_FONTS_H_
#define ST7789_FONTS_H_

#include <stdint.h>

typedef struct {
    const uint8_t width;
    const uint8_t height;
    const uint16_t *data;
} FontDef;

extern FontDef Font_7x10;
extern FontDef Font_11x18;
extern FontDef Font_16x26;

#endif /* ST7789_FONTS_H_ */
