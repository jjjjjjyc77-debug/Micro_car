#include "planner_dwa.h"

#include "slam.h"
#include <math.h>

#define DWA_SCORE_INVALID        1.0e9f
#define DWA_PI                   3.14159265358979323846f

static float Dwa_Clampf(float value, float lo, float hi)
{
  if (value < lo)
  {
    return lo;
  }
  if (value > hi)
  {
    return hi;
  }
  return value;
}

static float Dwa_Hypot2f(float x, float y)
{
  return sqrtf((x * x) + (y * y));
}

static float Dwa_NormAngle(float angle_rad)
{
  while (angle_rad > DWA_PI)
  {
    angle_rad -= 2.0f * DWA_PI;
  }
  while (angle_rad < -DWA_PI)
  {
    angle_rad += 2.0f * DWA_PI;
  }
  return angle_rad;
}

void PlannerDwa_Init(void)
{
}

uint16_t PlannerDwa_ExtractObstacles(int32_t robot_x_mm,
                                     int32_t robot_y_mm,
                                     PlannerDwaPoint2f_t *obs,
                                     uint16_t max_obs)
{
  int32_t radius_mm;
  int32_t x_min_mm;
  int32_t x_max_mm;
  int32_t y_min_mm;
  int32_t y_max_mm;
  uint16_t gx_min;
  uint16_t gy_min;
  uint16_t gx_max;
  uint16_t gy_max;
  uint16_t count = 0U;
  float robot_x_m;
  float robot_y_m;
  float radius_m;

  if ((obs == NULL) || (max_obs == 0U))
  {
    return 0U;
  }

  radius_mm = (int32_t)(NAV_DWA_OBS_RADIUS_M * 1000.0f);
  x_min_mm = robot_x_mm - radius_mm;
  x_max_mm = robot_x_mm + radius_mm;
  y_min_mm = robot_y_mm - radius_mm;
  y_max_mm = robot_y_mm + radius_mm;

  if ((PlannerAstar_WorldToGrid(x_min_mm, y_min_mm, &gx_min, &gy_min) == 0U) ||
      (PlannerAstar_WorldToGrid(x_max_mm, y_max_mm, &gx_max, &gy_max) == 0U))
  {
    return 0U;
  }

  robot_x_m = (float)robot_x_mm / 1000.0f;
  robot_y_m = (float)robot_y_mm / 1000.0f;
  radius_m = NAV_DWA_OBS_RADIUS_M;

  for (uint16_t gy = gy_min; gy <= gy_max; gy++)
  {
    for (uint16_t gx = gx_min; gx <= gx_max; gx++)
    {
      int32_t wx_mm;
      int32_t wy_mm;
      float wx_m;
      float wy_m;
      uint16_t idx;

      idx = (uint16_t)((gy * (uint16_t)NAV_MAP_W) + gx);
      if (Slam_GetMapCell(idx) != (uint8_t)SLAM_CELL_OCC)
      {
        continue;
      }

      PlannerAstar_GridToWorld(gx, gy, &wx_mm, &wy_mm);
      wx_m = (float)wx_mm / 1000.0f;
      wy_m = (float)wy_mm / 1000.0f;
      if (Dwa_Hypot2f(wx_m - robot_x_m, wy_m - robot_y_m) > radius_m)
      {
        continue;
      }

      obs[count].x_m = wx_m;
      obs[count].y_m = wy_m;
      count++;
      if (count >= max_obs)
      {
        return count;
      }
    }
  }

  return count;
}

static float Dwa_GoalCost(float goal_x_m, float goal_y_m, float end_x_m, float end_y_m)
{
  return Dwa_Hypot2f(goal_x_m - end_x_m, goal_y_m - end_y_m);
}

static float Dwa_VelocityCost(float v_end_mps)
{
  return NAV_DWA_V_MAX_MPS - v_end_mps;
}

static void Dwa_MotionStep(PlannerDwaState_t *state, float v_mps, float w_rps, float dt_s)
{
  state->x_m += v_mps * dt_s * cosf(state->theta_rad);
  state->y_m += v_mps * dt_s * sinf(state->theta_rad);
  state->theta_rad = Dwa_NormAngle(state->theta_rad + (w_rps * dt_s));
  state->v_mps = v_mps;
  state->w_rps = w_rps;
}

static void Dwa_DynamicWindow(const PlannerDwaState_t *state,
                              float *v_min,
                              float *v_max,
                              float *w_min,
                              float *w_max)
{
  *v_min = Dwa_Clampf(state->v_mps - (NAV_DWA_V_ACCEL_MPS2 * NAV_DWA_DT_S),
                      NAV_DWA_V_MIN_MPS,
                      NAV_DWA_V_MAX_MPS);
  *v_max = Dwa_Clampf(state->v_mps + (NAV_DWA_V_ACCEL_MPS2 * NAV_DWA_DT_S),
                      NAV_DWA_V_MIN_MPS,
                      NAV_DWA_V_MAX_MPS);
  *w_min = Dwa_Clampf(state->w_rps - (NAV_DWA_W_ACCEL_RPS2 * NAV_DWA_DT_S),
                      NAV_DWA_W_MIN_RPS,
                      NAV_DWA_W_MAX_RPS);
  *w_max = Dwa_Clampf(state->w_rps + (NAV_DWA_W_ACCEL_RPS2 * NAV_DWA_DT_S),
                      NAV_DWA_W_MIN_RPS,
                      NAV_DWA_W_MAX_RPS);
}

static uint16_t Dwa_BuildNearbyObs(const PlannerDwaState_t *state,
                                   const PlannerDwaPoint2f_t *obstacles,
                                   uint16_t obs_count,
                                   PlannerDwaPoint2f_t *near,
                                   uint16_t near_max)
{
  uint16_t count = 0U;

  for (uint16_t i = 0U; (i < obs_count) && (count < near_max); i++)
  {
    if (Dwa_Hypot2f(obstacles[i].x_m - state->x_m, obstacles[i].y_m - state->y_m) <=
        NAV_DWA_OBS_RADIUS_M)
    {
      near[count++] = obstacles[i];
    }
  }

  return count;
}

static float Dwa_TrajectoryObstacleCost(const PlannerDwaState_t *start,
                                        float v_mps,
                                        float w_rps,
                                        const PlannerDwaPoint2f_t *obs,
                                        uint16_t obs_count)
{
  PlannerDwaState_t sample = *start;
  float min_d = DWA_SCORE_INVALID;

  for (float t = 0.0f; t <= NAV_DWA_PREDICT_TIME_S; t += NAV_DWA_DT_S)
  {
    Dwa_MotionStep(&sample, v_mps, w_rps, NAV_DWA_DT_S);

    for (uint16_t i = 0U; i < obs_count; i++)
    {
      float d = Dwa_Hypot2f(sample.x_m - obs[i].x_m, sample.y_m - obs[i].y_m);
      if (d < NAV_DWA_ROBOT_RADIUS_M)
      {
        return DWA_SCORE_INVALID;
      }
      if (d < min_d)
      {
        min_d = d;
      }
    }
  }

  if (min_d >= (DWA_SCORE_INVALID * 0.5f))
  {
    return 0.0f;
  }

  return 1.0f / min_d;
}

static PlannerDwaResult_t Dwa_Core(const PlannerDwaState_t *state,
                                     float prev_v_mps,
                                     float prev_w_rps,
                                     float goal_x_m,
                                     float goal_y_m,
                                     const PlannerDwaPoint2f_t *obstacles,
                                     uint16_t obs_count)
{
  PlannerDwaResult_t result;
  PlannerDwaPoint2f_t near[NAV_DWA_MAX_OBS];
  float v_min;
  float v_max;
  float w_min;
  float w_max;
  float min_score = DWA_SCORE_INVALID;
  uint16_t near_count;

  result.v_mps = prev_v_mps;
  result.w_rps = prev_w_rps;
  result.valid = 0U;
  result.score = min_score;

  if (state == NULL)
  {
    result.v_mps = 0.0f;
    result.w_rps = 0.0f;
    return result;
  }

  near_count = Dwa_BuildNearbyObs(state,
                                  obstacles,
                                  obs_count,
                                  near,
                                  NAV_DWA_MAX_OBS);
  Dwa_DynamicWindow(state, &v_min, &v_max, &w_min, &w_max);

  for (float v = v_min; v <= (v_max + 1.0e-6f); v += NAV_DWA_V_RESO_MPS)
  {
    if ((v > -NAV_DWA_MIN_V_ABS_MPS) && (v < NAV_DWA_MIN_V_ABS_MPS))
    {
      continue;
    }

    for (float w = w_min; w <= (w_max + 1.0e-6f); w += NAV_DWA_W_RESO_RPS)
    {
      PlannerDwaState_t sample = *state;
      float score;
      float end_x_m;
      float end_y_m;
      float end_v_mps;
      float obs_cost;

      for (float t = 0.0f; t <= NAV_DWA_PREDICT_TIME_S; t += NAV_DWA_DT_S)
      {
        Dwa_MotionStep(&sample, v, w, NAV_DWA_DT_S);
      }

      end_x_m = sample.x_m;
      end_y_m = sample.y_m;
      end_v_mps = sample.v_mps;
      obs_cost = Dwa_TrajectoryObstacleCost(state, v, w, near, near_count);
      if (obs_cost >= DWA_SCORE_INVALID)
      {
        continue;
      }

      score = (NAV_DWA_ALPHA * Dwa_GoalCost(goal_x_m, goal_y_m, end_x_m, end_y_m)) +
              (NAV_DWA_BETA * Dwa_VelocityCost(end_v_mps)) +
              (NAV_DWA_GAMMA * obs_cost);

      if (score < min_score)
      {
        min_score = score;
        result.v_mps = v;
        result.w_rps = w;
        result.score = score;
        result.valid = 1U;
      }
    }
  }

  if (result.valid == 0U)
  {
    result.v_mps = 0.0f;
    result.w_rps = 0.0f;
  }

  return result;
}

PlannerDwaResult_t PlannerDwa_Compute(const PlannerDwaState_t *state,
                                      float prev_v_mps,
                                      float prev_w_rps,
                                      float goal_x_m,
                                      float goal_y_m,
                                      const PlannerDwaPoint2f_t *obstacles,
                                      uint16_t obs_count)
{
  return Dwa_Core(state, prev_v_mps, prev_w_rps, goal_x_m, goal_y_m, obstacles, obs_count);
}

PlannerDwaResult_t PlannerDwa_ComputeWithPath(const PlannerDwaState_t *state,
                                              float prev_v_mps,
                                              float prev_w_rps,
                                              float goal_x_m,
                                              float goal_y_m,
                                              const PlannerAstarWorldPath_t *path,
                                              const PlannerDwaPoint2f_t *obstacles,
                                              uint16_t obs_count,
                                              PlannerDwaPoint2f_t *sub_goal_out)
{
  PlannerAstarWorldPoint_t local_goal_mm;
  float local_x_m;
  float local_y_m;

  if ((path != NULL) &&
      (PlannerAstar_SelectLocalGoal(path,
                                    (int32_t)(state->x_m * 1000.0f),
                                    (int32_t)(state->y_m * 1000.0f),
                                    (uint16_t)(NAV_DWA_LOOK_AHEAD_M * 1000.0f),
                                    &local_goal_mm) != 0U))
  {
    local_x_m = (float)local_goal_mm.x_mm / 1000.0f;
    local_y_m = (float)local_goal_mm.y_mm / 1000.0f;
  }
  else
  {
    local_x_m = goal_x_m;
    local_y_m = goal_y_m;
  }

  if (sub_goal_out != NULL)
  {
    sub_goal_out->x_m = local_x_m;
    sub_goal_out->y_m = local_y_m;
  }

  return Dwa_Core(state, prev_v_mps, prev_w_rps, local_x_m, local_y_m, obstacles, obs_count);
}

void PlannerDwa_TwistToWheels(float v_mps,
                              float w_rps,
                              float wheel_base_m,
                              float *left_mps,
                              float *right_mps)
{
  float half_base;

  if ((left_mps == NULL) || (right_mps == NULL))
  {
    return;
  }

  half_base = 0.5f * wheel_base_m;
  *left_mps = v_mps - (w_rps * half_base);
  *right_mps = v_mps + (w_rps * half_base);
}
