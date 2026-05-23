/**
 * @file oled_ui.h
 * @brief 基于状态机的 OLED 多页面仪表盘（非阻塞，约 5Hz）。
 *
 * 页面：MAIN / NAV / SENSOR / TUNE / SPEED（其中 SPEED 为原 OLED 左右轮速度显示页，保留可切换）
 * 故障覆盖页优先级最高（F01..F06）
 *
 * 按键约定（main.c::Buttons_Update 调用本模块）：
 *   Forward  → OledUI_OnPageNext
 *   Backward → OledUI_OnPagePrev
 *   Right    → OledUI_OnPageHome  (跳回 MAIN)
 *   Left     → OledUI_ClearFault
 */
#ifndef OLED_UI_H
#define OLED_UI_H

#include "robot_status.h"
#include "stm32f4xx_hal.h"
#include <stdint.h>

#define OLED_UI_PERIOD_MS        200U
#define OLED_UI_LIDAR_TIMEOUT_MS 2500U
#define OLED_UI_LOW_BATTERY_V    10.5f

void        OledUI_Init(I2C_HandleTypeDef *hi2c);
void        OledUI_Service(uint32_t now_ms);

void        OledUI_OnPageNext(void);
void        OledUI_OnPagePrev(void);
void        OledUI_OnPageHome(void);
void        OledUI_ClearFault(void);

oled_page_t OledUI_GetUserPage(void);

#endif /* OLED_UI_H */
