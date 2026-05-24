#ifndef __OLED_H
#define __OLED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "spi.h"
#include <stdint.h>

/*
 * OLED 默认配置：
 * 屏幕：SSD1306 128x64
 * 通信：SPI2
 *
 * SPI2 常见引脚：
 * SCK  -> PB13
 * MOSI -> PB15
 *
 * 下面三个引脚需要你根据实际接线修改：
 * CS   -> 默认 PB12
 * DC   -> 默认 PB14
 * RST  -> 默认 PB10
 *
 * 如果你在 CubeMX 里面给引脚设置了 User Label：
 * OLED_CS
 * OLED_DC
 * OLED_RST
 *
 * 那么 main.h 会自动生成 OLED_CS_Pin、OLED_CS_GPIO_Port 等宏，
 * 这里会优先使用 CubeMX 的宏。
 */

#ifndef OLED_CS_Pin
#define OLED_CS_Pin GPIO_PIN_12
#define OLED_CS_GPIO_Port GPIOB
#endif

#ifndef OLED_DC_Pin
#define OLED_DC_Pin GPIO_PIN_14
#define OLED_DC_GPIO_Port GPIOB
#endif

#ifndef OLED_RST_Pin
#define OLED_RST_Pin GPIO_PIN_10
#define OLED_RST_GPIO_Port GPIOB
#endif

#define OLED_WIDTH   128
#define OLED_HEIGHT  64

void OLED_Init(void);
void OLED_Clear(void);
void OLED_UpdateScreen(void);

void OLED_SetCursor(uint8_t x, uint8_t page);
void OLED_ShowChar(uint8_t x, uint8_t page, char ch);
void OLED_ShowString(uint8_t x, uint8_t page, const char *str);
void OLED_ShowNum(uint8_t x, uint8_t page, uint32_t num, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif