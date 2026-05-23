/**
 * @file oled.h
 * @brief SSD1306 128x64 I2C 驱动（本地 1KB framebuffer，周期刷新）。
 */
#ifndef OLED_H
#define OLED_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#define OLED_WIDTH      128U
#define OLED_HEIGHT     64U
#define OLED_BUF_SIZE   (OLED_WIDTH * OLED_HEIGHT / 8U)

void Oled_Init(I2C_HandleTypeDef *hi2c);
void Oled_Service(void);
uint8_t Oled_IsReady(void);
void Oled_NotifyI2cFault(void);

void Oled_Clear(void);
void Oled_DrawString(uint8_t x, uint8_t y, const char *str);
void Oled_DrawProgressBar(uint8_t x, uint8_t y, uint8_t w, uint8_t filled_pct);
void Oled_RefreshIfDirty(void);
void Oled_MarkDirty(void);

#endif /* OLED_H */
