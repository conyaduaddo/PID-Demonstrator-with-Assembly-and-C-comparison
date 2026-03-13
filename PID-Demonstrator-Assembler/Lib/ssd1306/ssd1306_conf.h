/* Core/Inc/ssd1306_conf.h */
#ifndef __SSD1306_CONF_H__
#define __SSD1306_CONF_H__

/* MCU family */
#define STM32F1

/* Bus: we use I2C */
#define SSD1306_USE_I2C

/* I2C instance is hi2c1 from CubeMX */
#define SSD1306_I2C_PORT        hi2c1

/* Address: 0x3D (8-bit = 0x7A) */
#define SSD1306_I2C_ADDR        (0x3C << 1)

/* Screen size (most 2.42" are 128x64) */
#define SSD1306_WIDTH           128
#define SSD1306_HEIGHT          64

/* If your image is horizontally shifted, uncomment and try small values (0..4) */
// #define SSD1306_X_OFFSET      0

/* Keep code size tiny: only include 6x8 font */
#define SSD1306_INCLUDE_FONT_6x8
/* Leave these disabled to stay <32KB */
// #define SSD1306_INCLUDE_FONT_7x10
// #define SSD1306_INCLUDE_FONT_11x18
// #define SSD1306_INCLUDE_FONT_16x26

#endif /* __SSD1306_CONF_H__ */
