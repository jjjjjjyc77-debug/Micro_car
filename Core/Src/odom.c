/**
 * @file odom.c
 * @brief 里程计实现：差速运动学 + 编码器/陀螺互补滤波。
 *
 * 算法：
 *   d_L = ΔcntL × (2πR / CPR)         // 左轮线位移
 *   d_R = ΔcntR × (2πR / CPR)
 *   d_center  = (d_L + d_R) / 2
 *   d_θ_enc   = (d_R − d_L) / L
 *   d_θ_gyro  = (ω_z − bias) × dt
 *   d_θ_use   = α × d_θ_gyro + (1−α) × d_θ_enc      // 互补滤波
 *   θ_mid     = θ + d_θ_use / 2
 *   x        += d_center × cos(θ_mid)               // 中值朝向积分
 *   y        += d_center × sin(θ_mid)
 *   θ        += d_θ_use
 */
#include "odom.h"
#include "mpu6500.h"
#include <math.h>
#include <string.h>

#define ODOM_PI                 3.14159265358979323846f

/* ---- 内部状态 ---- */
static OdomState_t        s_odom;
static TIM_HandleTypeDef *s_htim_left;
static TIM_HandleTypeDef *s_htim_right;
static int16_t            s_last_raw_left;
static int16_t            s_last_raw_right;
static float              s_gyro_z_bias_dps;
static uint8_t            s_use_imu;
static volatile uint8_t   s_initialized;

/* ---- 工具：读编码器 int16 wrap-safe 差值 ---- */
static int16_t Odom_ReadEncoderDelta(TIM_HandleTypeDef *htim, int16_t *last_raw)
{
  int16_t cur = (int16_t)__HAL_TIM_GET_COUNTER(htim);
  int16_t delta = (int16_t)(cur - *last_raw);
  *last_raw = cur;
  return delta;
}

void Odom_Init(TIM_HandleTypeDef *htim_left, TIM_HandleTypeDef *htim_right)
{
  /* 先标记未初始化，避免 TIM6 中断在配置过程中读到半成品状态 */
  s_initialized = 0U;

  (void)memset(&s_odom, 0, sizeof(s_odom));
  s_htim_left  = htim_left;
  s_htim_right = htim_right;
  s_gyro_z_bias_dps = 0.0f;
  s_use_imu = 1U;

  if (s_htim_left != NULL)
  {
    (void)HAL_TIM_Encoder_Start(s_htim_left, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(s_htim_left, 0U);
    s_last_raw_left = (int16_t)__HAL_TIM_GET_COUNTER(s_htim_left);
  }
  if (s_htim_right != NULL)
  {
    (void)HAL_TIM_Encoder_Start(s_htim_right, TIM_CHANNEL_ALL);
    __HAL_TIM_SET_COUNTER(s_htim_right, 0U);
    s_last_raw_right = (int16_t)__HAL_TIM_GET_COUNTER(s_htim_right);
  }

  s_odom.flags = ODOM_FLAG_VALID;
  /* 所有字段就绪后再开门 */
  s_initialized = 1U;
}

void Odom_SetUseIMU(uint8_t enable)
{
  s_use_imu = enable ? 1U : 0U;
}

void Odom_CalibrateGyroBias(uint32_t duration_ms)
{
  if (s_initialized == 0U) return;

  float    acc = 0.0f;
  uint32_t n   = 0U;
  uint32_t t0  = HAL_GetTick();

  /* 采样窗口期间 TIM6 仍在跑 Odom_Update，由于 bias 还是 0，纯编码器分支也会作用，
   * 但小车静止 → 编码器 Δ=0 → 不会污染 x/y/θ。 */
  while ((HAL_GetTick() - t0) < duration_ms)
  {
    const MPU6500_Data_t *d = MPU6500_GetData();
    if (d != NULL)
    {
      acc += d->gyro_z_dps;
      n++;
    }
    HAL_Delay(5);  /* 每 5ms 取一次，约 100 个样本/500ms */
  }

  if (n >= 10U)
  {
    s_gyro_z_bias_dps = acc / (float)n;
    s_odom.flags |= ODOM_FLAG_GYRO_CAL;
  }
}

void Odom_Reset(float x_m, float y_m, float theta_rad)
{
  if (s_initialized == 0U) return;

  s_odom.x_m       = x_m;
  s_odom.y_m       = y_m;
  s_odom.theta_rad = theta_rad;
  s_odom.distance_m = 0.0f;

  if (s_htim_left != NULL)
  {
    s_last_raw_left  = (int16_t)__HAL_TIM_GET_COUNTER(s_htim_left);
  }
  if (s_htim_right != NULL)
  {
    s_last_raw_right = (int16_t)__HAL_TIM_GET_COUNTER(s_htim_right);
  }
}

void Odom_Update(float dt_s)
{
  if (s_initialized == 0U || dt_s <= 0.0f) return;

  /* 1. 编码器 Δcnt */
  int16_t dL_raw = Odom_ReadEncoderDelta(s_htim_left,  &s_last_raw_left);
  int16_t dR_raw = Odom_ReadEncoderDelta(s_htim_right, &s_last_raw_right);
  int32_t dL_cnt = (int32_t)ODOM_LEFT_POLARITY  * (int32_t)dL_raw;
  int32_t dR_cnt = (int32_t)ODOM_RIGHT_POLARITY * (int32_t)dR_raw;
  s_odom.enc_count_left  += dL_cnt;
  s_odom.enc_count_right += dR_cnt;

  /* 2. 计数 → 线位移（按轮子每圈有效 CPR） */
  const float cpr = ODOM_ENCODER_CPR_WHEEL;
  const float k = (cpr > 1.0f) ? ((2.0f * ODOM_PI * ODOM_WHEEL_RADIUS_M) / cpr) : 0.0f;
  float d_left  = (float)dL_cnt * k;
  float d_right = (float)dR_cnt * k;

  s_odom.wheel_speed_left_mps  = d_left  / dt_s;
  s_odom.wheel_speed_right_mps = d_right / dt_s;

  /* 3. 差速运动学 */
  float d_center    = 0.5f * (d_left + d_right);
  float d_theta_enc = (d_right - d_left) / ODOM_WHEEL_BASE_M;
  float d_theta_use = d_theta_enc;

  /* 4. IMU 互补滤波（gyro_z 已减零偏） */
  uint8_t imu_used = 0U;
  if (s_use_imu)
  {
    const MPU6500_Data_t *imu = MPU6500_GetData();
    if (imu != NULL)
    {
      float wz_dps   = imu->gyro_z_dps - s_gyro_z_bias_dps;
      float wz_radps = wz_dps * (ODOM_PI / 180.0f);
      float d_theta_gyro = wz_radps * dt_s;
      d_theta_use = (ODOM_GYRO_ALPHA * d_theta_gyro) +
                    ((1.0f - ODOM_GYRO_ALPHA) * d_theta_enc);
      imu_used = 1U;
    }
  }
  if (imu_used) s_odom.flags |=  ODOM_FLAG_IMU_FUSED;
  else          s_odom.flags &= (uint8_t)~ODOM_FLAG_IMU_FUSED;

  /* 5. 中值朝向积分 */
  float theta_mid = s_odom.theta_rad + (0.5f * d_theta_use);
  s_odom.x_m += d_center * cosf(theta_mid);
  s_odom.y_m += d_center * sinf(theta_mid);
  s_odom.theta_rad += d_theta_use;

  /* θ 归一化 (-π, π] */
  while (s_odom.theta_rad >  ODOM_PI) s_odom.theta_rad -= 2.0f * ODOM_PI;
  while (s_odom.theta_rad < -ODOM_PI) s_odom.theta_rad += 2.0f * ODOM_PI;

  /* 6. 输出速度 */
  s_odom.v_mps      = d_center  / dt_s;
  s_odom.w_rps      = d_theta_use / dt_s;
  s_odom.distance_m += fabsf(d_center);
  s_odom.ts_ms      = HAL_GetTick();
}

const OdomState_t *Odom_Get(void)
{
  return &s_odom;
}

void Odom_GetSnapshot(OdomState_t *out)
{
  if (out == NULL) return;
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  *out = s_odom;
  if (primask == 0U) __enable_irq();
}

float Odom_GetLeftWheelSpeedCmS(void)
{
  return s_odom.wheel_speed_left_mps * 100.0f;
}

float Odom_GetRightWheelSpeedCmS(void)
{
  return s_odom.wheel_speed_right_mps * 100.0f;
}

float Odom_CalibrateWheelCprFromDelta(int32_t counts_per_wheel_rev)
{
  if ((counts_per_wheel_rev <= 0) || (ODOM_ENCODER_CPR_MOTOR <= 0.0f))
  {
    return 0.0f;
  }
  return (float)counts_per_wheel_rev / ODOM_ENCODER_CPR_MOTOR;
}
