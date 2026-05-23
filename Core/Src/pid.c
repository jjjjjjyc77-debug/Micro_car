#include "pid.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef ARM_MATH_CM4
#define ARM_MATH_CM4
#endif
#include "arm_math.h"

typedef struct
{
  arm_pid_instance_f32 pid;
  float kff;
} SpeedPIDWheel_t;

static SpeedPIDWheel_t s_left;
static SpeedPIDWheel_t s_right;
static float s_output_limit;

static float SpeedPID_Clamp(float value, float limit)
{
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return value;
}

static float SpeedPID_Feedforward(float target_mps, float kff)
{
  float ff = kff * target_mps;
  float ff_lim = s_output_limit * SPEED_PID_FF_CLAMP_RATIO;

  if (ff_lim <= 0.0f) ff_lim = s_output_limit;
  return SpeedPID_Clamp(ff, ff_lim);
}

static int32_t SpeedPID_FloatToCommand(float value)
{
  if (value >= 0.0f) return (int32_t)(value + 0.5f);
  return (int32_t)(value - 0.5f);
}

static void SpeedPID_InitWheel(SpeedPIDWheel_t *w, float kp, float ki, float kd, float kff)
{
  w->kff = kff;
  w->pid.Kp = kp;
  w->pid.Ki = ki;
  w->pid.Kd = kd;
  w->pid.A0 = kp + ki + kd;
  w->pid.A1 = -kp - (2.0f * kd);
  w->pid.A2 = kd;
  (void)memset(w->pid.state, 0, sizeof(w->pid.state));
}

static void SpeedPID_ApplyConfig(SpeedPIDWheel_t *w, const SpeedPIDWheelConfig_t *cfg)
{
  if (cfg != NULL)
  {
    SpeedPID_InitWheel(w, cfg->kp, cfg->ki, cfg->kd, cfg->kff);
  }
}

static float SpeedPID_UpdateOneWheel(SpeedPIDWheel_t *w,
                                     float target_mps,
                                     float actual_mps)
{
  float err = target_mps - actual_mps;
  float out = arm_pid_f32(&w->pid, err) + SpeedPID_Feedforward(target_mps, w->kff);

  /* 正向超速：暂去掉前馈，便于压低读数 */
  if ((actual_mps > (target_mps + 0.03f)) && (target_mps >= 0.0f))
  {
    out = arm_pid_f32(&w->pid, err);
  }
  else if ((actual_mps < (target_mps - 0.03f)) && (target_mps <= 0.0f))
  {
    out = arm_pid_f32(&w->pid, err);
  }

  out = SpeedPID_Clamp(out, s_output_limit);
  w->pid.state[2] = out;
  return out;
}

void SpeedPID_Init(float output_limit)
{
  if (output_limit <= 0.0f) output_limit = 1000.0f;
  s_output_limit = output_limit;

  SpeedPID_InitWheel(&s_left,  SPEED_PID_KP_LEFT,  SPEED_PID_KI_LEFT,
                     SPEED_PID_KD_LEFT,  SPEED_PID_KFF_LEFT);
  SpeedPID_InitWheel(&s_right, SPEED_PID_KP_RIGHT, SPEED_PID_KI_RIGHT,
                     SPEED_PID_KD_RIGHT, SPEED_PID_KFF_RIGHT);
}

void SpeedPID_Reset(void)
{
  SpeedPID_ResetWheel(1U);
  SpeedPID_ResetWheel(0U);
}

void SpeedPID_ResetWheel(uint8_t is_left)
{
  if (is_left != 0U)
  {
    (void)memset(s_left.pid.state, 0, sizeof(s_left.pid.state));
  }
  else
  {
    (void)memset(s_right.pid.state, 0, sizeof(s_right.pid.state));
  }
}

void SpeedPID_SetLeftConfig(const SpeedPIDWheelConfig_t *cfg)
{
  SpeedPID_ApplyConfig(&s_left, cfg);
}

void SpeedPID_SetRightConfig(const SpeedPIDWheelConfig_t *cfg)
{
  SpeedPID_ApplyConfig(&s_right, cfg);
}

void SpeedPID_Update(float left_target_mps,
                     float right_target_mps,
                     float left_actual_mps,
                     float right_actual_mps,
                     int32_t *left_cmd,
                     int32_t *right_cmd)
{
  float left_out;
  float right_out;

  if ((left_cmd == NULL) || (right_cmd == NULL)) return;

  left_target_mps  = SpeedPID_Clamp(left_target_mps,  SPEED_PID_TARGET_LIMIT_MPS);
  right_target_mps = SpeedPID_Clamp(right_target_mps, SPEED_PID_TARGET_LIMIT_MPS);

  left_out  = SpeedPID_UpdateOneWheel(&s_left,  left_target_mps,  left_actual_mps);
  right_out = SpeedPID_UpdateOneWheel(&s_right, right_target_mps, right_actual_mps);

  *left_cmd  = SpeedPID_FloatToCommand(left_out);
  *right_cmd = SpeedPID_FloatToCommand(right_out);
}
