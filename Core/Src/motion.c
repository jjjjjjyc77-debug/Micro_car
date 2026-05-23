/**
 * @file motion.c
 * @brief 导航控制器输出的左右轮速度到 PID/PWM 的运动控制封装。
 */
#include "motion.h"

#include "nav_controller.h"
#include "odom.h"
#include "pid.h"
#include <math.h>
#include <stddef.h>

#define MOTOR_PWM_FALLBACK_MAX        1000U
#define MOTOR_PWM_DEADZONE            120U
#define MOTOR_PWM_DEADZONE_MIN        45U
#define MOTOR_ASSIST_REF_MPS          0.12f
#define MOTOR_CMD_SCALE               0.55f
#define MOTOR_TARGET_EPS_MPS          0.002f
#define MOTION_TARGET_CHANGE_EPS_MPS  0.002f

static TIM_HandleTypeDef *s_pwm_timer;
static float s_motion_ref_left_mps;
static float s_motion_ref_right_mps;
static MotionDebug_t s_debug;

static uint32_t Motion_PwmMax(void)
{
  if (s_pwm_timer == NULL)
  {
    return MOTOR_PWM_FALLBACK_MAX;
  }

  return __HAL_TIM_GET_AUTORELOAD(s_pwm_timer);
}

static int32_t Motor_MinPwmForTarget(float target_mps, int32_t dz_max)
{
  float abs_tgt = fabsf(target_mps);
  float scaled = abs_tgt * ((float)dz_max / MOTOR_ASSIST_REF_MPS);
  int32_t min_pwm = (int32_t)(scaled + 0.5f);

  if (min_pwm < (int32_t)MOTOR_PWM_DEADZONE_MIN)
  {
    min_pwm = (int32_t)MOTOR_PWM_DEADZONE_MIN;
  }
  if (min_pwm > dz_max)
  {
    min_pwm = dz_max;
  }
  return min_pwm;
}

static int32_t Motor_ApplyDriveAssist(int32_t cmd, float target_mps)
{
  int32_t dz = (int32_t)MOTOR_PWM_DEADZONE;
  uint32_t pwm_max = Motion_PwmMax();
  int32_t min_pwm;
  int32_t sign;
  int32_t mag;

  if (dz <= 0)
  {
    return cmd;
  }
  if ((uint32_t)dz > pwm_max)
  {
    dz = (int32_t)pwm_max;
  }

  if ((target_mps > -MOTOR_TARGET_EPS_MPS) && (target_mps < MOTOR_TARGET_EPS_MPS))
  {
    if (cmd == 0)
    {
      return 0;
    }
    mag = (cmd > 0) ? cmd : -cmd;
    if (mag < (int32_t)MOTOR_PWM_DEADZONE_MIN)
    {
      return 0;
    }
    return cmd;
  }

  min_pwm = Motor_MinPwmForTarget(target_mps, dz);

  if (cmd != 0)
  {
    sign = (cmd > 0) ? 1 : -1;
  }
  else
  {
    sign = (target_mps > 0.0f) ? 1 : -1;
  }

  mag = (cmd > 0) ? cmd : ((cmd < 0) ? -cmd : 0);
  if (mag < min_pwm)
  {
    mag = min_pwm;
  }
  return sign * mag;
}

static int32_t Motor_ScaleCmd(int32_t cmd)
{
  float scaled;

  if (MOTOR_CMD_SCALE >= 0.999f)
  {
    return cmd;
  }
  if (MOTOR_CMD_SCALE <= 0.0f)
  {
    return 0;
  }

  scaled = (float)cmd * MOTOR_CMD_SCALE;
  if (scaled >= 0.0f)
  {
    return (int32_t)(scaled + 0.5f);
  }
  return (int32_t)(scaled - 0.5f);
}

static void Motor_SetSigned(int32_t left_cmd, int32_t right_cmd)
{
  uint32_t pwm_max = Motion_PwmMax();
  uint32_t left_pwm = (left_cmd >= 0) ? (uint32_t)left_cmd : (uint32_t)(-left_cmd);
  uint32_t right_pwm = (right_cmd >= 0) ? (uint32_t)right_cmd : (uint32_t)(-right_cmd);

  if (s_pwm_timer == NULL)
  {
    return;
  }

  if (left_pwm > pwm_max)
  {
    left_pwm = pwm_max;
  }
  if (right_pwm > pwm_max)
  {
    right_pwm = pwm_max;
  }

  if (left_cmd > 0)
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, left_pwm);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, 0U);
  }
  else if (left_cmd < 0)
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, left_pwm);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_1, 0U);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_2, 0U);
  }

  if (right_cmd > 0)
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_3, right_pwm);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_4, 0U);
  }
  else if (right_cmd < 0)
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_4, right_pwm);
  }
  else
  {
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_3, 0U);
    __HAL_TIM_SET_COMPARE(s_pwm_timer, TIM_CHANNEL_4, 0U);
  }
}

static void Motion_ApplyWheelTargets(float left_mps, float right_mps)
{
  const OdomState_t *odom_ptr = Odom_Get();
  int32_t left_cmd;
  int32_t right_cmd;

  if ((fabsf(left_mps - s_motion_ref_left_mps) > MOTION_TARGET_CHANGE_EPS_MPS) ||
      (fabsf(right_mps - s_motion_ref_right_mps) > MOTION_TARGET_CHANGE_EPS_MPS))
  {
    SpeedPID_Reset();
    s_motion_ref_left_mps = left_mps;
    s_motion_ref_right_mps = right_mps;
  }

  SpeedPID_Update(left_mps,
                  right_mps,
                  odom_ptr->wheel_speed_left_mps,
                  odom_ptr->wheel_speed_right_mps,
                  &left_cmd,
                  &right_cmd);

  left_cmd = Motor_ApplyDriveAssist(left_cmd, left_mps);
  right_cmd = Motor_ApplyDriveAssist(right_cmd, right_mps);
  left_cmd = Motor_ScaleCmd(left_cmd);
  right_cmd = Motor_ScaleCmd(right_cmd);
  s_debug.target_left_mps = left_mps;
  s_debug.target_right_mps = right_mps;
  s_debug.motor_left_cmd = left_cmd;
  s_debug.motor_right_cmd = right_cmd;
  s_debug.active = 1U;
  Motor_SetSigned(left_cmd, right_cmd);
}

void Motion_Init(TIM_HandleTypeDef *pwm_timer)
{
  s_pwm_timer = pwm_timer;
  s_motion_ref_left_mps = 0.0f;
  s_motion_ref_right_mps = 0.0f;
  s_debug.target_left_mps = 0.0f;
  s_debug.target_right_mps = 0.0f;
  s_debug.motor_left_cmd = 0;
  s_debug.motor_right_cmd = 0;
  s_debug.active = 0U;
  SpeedPID_Init((float)Motion_PwmMax());
}

void Motion_Update(void)
{
  float left_mps;
  float right_mps;

  if (NavController_GetWheelTargets(&left_mps, &right_mps) != 0U)
  {
    Motion_ApplyWheelTargets(left_mps, right_mps);
    return;
  }

  Motion_Stop();
}

void Motion_Stop(void)
{
  if ((s_motion_ref_left_mps != 0.0f) || (s_motion_ref_right_mps != 0.0f))
  {
    s_motion_ref_left_mps = 0.0f;
    s_motion_ref_right_mps = 0.0f;
    SpeedPID_Reset();
  }
  s_debug.target_left_mps = 0.0f;
  s_debug.target_right_mps = 0.0f;
  s_debug.motor_left_cmd = 0;
  s_debug.motor_right_cmd = 0;
  s_debug.active = 0U;
  Motor_SetSigned(0, 0);
}

void Motion_GetDebugSnapshot(MotionDebug_t *debug)
{
  if (debug == NULL)
  {
    return;
  }

  *debug = s_debug;
}

uint8_t Motion_IsActive(void)
{
  return s_debug.active;
}
