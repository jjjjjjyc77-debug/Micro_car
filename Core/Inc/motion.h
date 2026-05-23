/**
 * @file motion.h
 * @brief 左右轮速度闭环与电机 PWM 输出接口。
 */
#ifndef MOTION_H
#define MOTION_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  float target_left_mps;
  float target_right_mps;
  int32_t motor_left_cmd;
  int32_t motor_right_cmd;
  uint8_t active;
} MotionDebug_t;

void Motion_Init(TIM_HandleTypeDef *pwm_timer);
void Motion_Update(void);
void Motion_Stop(void);
void Motion_GetDebugSnapshot(MotionDebug_t *debug);
uint8_t Motion_IsActive(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTION_H */
