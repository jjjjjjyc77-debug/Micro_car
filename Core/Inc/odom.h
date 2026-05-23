/**
 * @file odom.h
 * @brief 里程计：编码器 + MPU6500 陀螺互补滤波
 */
#ifndef ODOM_H
#define ODOM_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ODOM_WHEEL_RADIUS_M     0.0325f     /* 轮半径 R(m)，D=2R */

/*
 * 编码器标定（TIM4/TIM8 = TIM_ENCODERMODE_TI12，4 倍频）：
 *
 * ODOM_ENCODER_CPR_MOTOR：电机轴转 1 圈的 TIM 计数值（手转电机轴数一圈看 Δcnt）
 * ODOM_MOTOR_REV_PER_WHEEL_REV：轮子转 1 圈时电机轴转几圈（减速比）
 *
 * 显示速度 ≈ 实际 × 2  →  常见原因：CPR 少算约 1 倍（编码器在电机轴、未乘减速比）
 * 有效 CPR（轮子 1 圈）= CPR_MOTOR × MOTOR_REV_PER_WHEEL_REV
 *
 * 仍偏差时用 ODOM_ENCODER_SCALE 微调（>1 可降低显示速度）
 */
#ifndef ODOM_ENCODER_CPR_MOTOR
#define ODOM_ENCODER_CPR_MOTOR          780.0f
#endif
#ifndef ODOM_MOTOR_REV_PER_WHEEL_REV
#define ODOM_MOTOR_REV_PER_WHEEL_REV    2.0f
#endif
#ifndef ODOM_ENCODER_SCALE
#define ODOM_ENCODER_SCALE              1.0f
#endif

#define ODOM_ENCODER_CPR_WHEEL  (ODOM_ENCODER_CPR_MOTOR * ODOM_MOTOR_REV_PER_WHEEL_REV * ODOM_ENCODER_SCALE)

#define ODOM_WHEEL_BASE_M       0.166f
#define ODOM_LEFT_POLARITY      (+1)
#define ODOM_RIGHT_POLARITY     (-1)
#define ODOM_GYRO_ALPHA         0.95f

#define ODOM_FLAG_VALID         0x01U
#define ODOM_FLAG_IMU_FUSED     0x02U
#define ODOM_FLAG_GYRO_CAL      0x04U

typedef struct
{
  float    x_m;
  float    y_m;
  float    theta_rad;
  float    v_mps;
  float    w_rps;
  float    wheel_speed_left_mps;
  float    wheel_speed_right_mps;
  int32_t  enc_count_left;
  int32_t  enc_count_right;
  float    distance_m;
  uint32_t ts_ms;
  uint8_t  flags;
} OdomState_t;

void Odom_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right);
void Odom_SetUseIMU(uint8_t enable);
void Odom_CalibrateGyroBias(uint32_t duration_ms);
void Odom_Reset(float x_m, float y_m, float theta_rad);
void Odom_Update(float dt_s);
const OdomState_t *Odom_Get(void);
void Odom_GetSnapshot(OdomState_t *out);
float Odom_GetLeftWheelSpeedCmS(void);
float Odom_GetRightWheelSpeedCmS(void);

/** 手转轮子 1 圈测得 Δcnt，自动写 MOTOR_REV_PER_WHEEL_REV（需先设 CPR_MOTOR） */
float Odom_CalibrateWheelCprFromDelta(int32_t counts_per_wheel_rev);

#ifdef __cplusplus
}
#endif

#endif /* ODOM_H */
