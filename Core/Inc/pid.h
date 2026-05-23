/**
 * @file pid.h
 * @brief 左右轮独立速度环 PID + 前馈
 */
#ifndef PID_H
#define PID_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 公共默认（仅当未定义左右独立项时回退） */
#ifndef SPEED_PID_KP
#define SPEED_PID_KP                 450.0f
#endif
#ifndef SPEED_PID_KI
#define SPEED_PID_KI                 15.0f
#endif
#ifndef SPEED_PID_KD
#define SPEED_PID_KD                 0.0f
#endif
#ifndef SPEED_PID_KFF
#define SPEED_PID_KFF                500.0f
#endif

/* ---- 左轮 ---- */
#ifndef SPEED_PID_KP_LEFT
#define SPEED_PID_KP_LEFT            SPEED_PID_KP
#endif
#ifndef SPEED_PID_KI_LEFT
#define SPEED_PID_KI_LEFT            SPEED_PID_KI
#endif
#ifndef SPEED_PID_KD_LEFT
#define SPEED_PID_KD_LEFT            SPEED_PID_KD
#endif
#ifndef SPEED_PID_KFF_LEFT
#define SPEED_PID_KFF_LEFT           SPEED_PID_KFF
#endif

/* ---- 右轮 ---- */
#ifndef SPEED_PID_KP_RIGHT
#define SPEED_PID_KP_RIGHT           SPEED_PID_KP
#endif
#ifndef SPEED_PID_KI_RIGHT
#define SPEED_PID_KI_RIGHT           SPEED_PID_KI
#endif
#ifndef SPEED_PID_KD_RIGHT
#define SPEED_PID_KD_RIGHT           SPEED_PID_KD
#endif
#ifndef SPEED_PID_KFF_RIGHT
#define SPEED_PID_KFF_RIGHT          SPEED_PID_KFF
#endif

/*
 * 调参：显示速度比实际快约 2 倍 → 先调编码器 ODOM_*，勿只靠加大 Kp。
 * 左轮偏快：略减 KFF_LEFT / KP_LEFT；右轮偏慢：略增 KFF_RIGHT。
 */

#ifndef SPEED_PID_TARGET_LIMIT_MPS
#define SPEED_PID_TARGET_LIMIT_MPS   2.0f
#endif
#ifndef SPEED_PID_FF_CLAMP_RATIO
#define SPEED_PID_FF_CLAMP_RATIO     0.65f
#endif

typedef struct
{
  float kp;
  float ki;
  float kd;
  float kff;
} SpeedPIDWheelConfig_t;

void SpeedPID_Init(float output_limit);
void SpeedPID_Reset(void);
void SpeedPID_ResetWheel(uint8_t is_left);

/** 运行时覆盖左/右参数（可选，传 NULL 表示保持宏默认值） */
void SpeedPID_SetLeftConfig(const SpeedPIDWheelConfig_t *cfg);
void SpeedPID_SetRightConfig(const SpeedPIDWheelConfig_t *cfg);

void SpeedPID_Update(float left_target_mps,
                     float right_target_mps,
                     float left_actual_mps,
                     float right_actual_mps,
                     int32_t *left_cmd,
                     int32_t *right_cmd);

#ifdef __cplusplus
}
#endif

#endif /* PID_H */
