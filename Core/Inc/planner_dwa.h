#ifndef PLANNER_DWA_H
#define PLANNER_DWA_H

#include "nav_config.h"
#include "planner_astar.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  float x_m;
  float y_m;
  float theta_rad;
  float v_mps;
  float w_rps;
} PlannerDwaState_t;

typedef struct
{
  float x_m;
  float y_m;
} PlannerDwaPoint2f_t;

typedef struct
{
  float v_mps;
  float w_rps;
  uint8_t valid;
  float score;
} PlannerDwaResult_t;

void PlannerDwa_Init(void);

uint16_t PlannerDwa_ExtractObstacles(int32_t robot_x_mm,
                                     int32_t robot_y_mm,
                                     PlannerDwaPoint2f_t *obs,
                                     uint16_t max_obs);

PlannerDwaResult_t PlannerDwa_Compute(const PlannerDwaState_t *state,
                                      float prev_v_mps,
                                      float prev_w_rps,
                                      float goal_x_m,
                                      float goal_y_m,
                                      const PlannerDwaPoint2f_t *obstacles,
                                      uint16_t obs_count);

PlannerDwaResult_t PlannerDwa_ComputeWithPath(const PlannerDwaState_t *state,
                                              float prev_v_mps,
                                              float prev_w_rps,
                                              float goal_x_m,
                                              float goal_y_m,
                                              const PlannerAstarWorldPath_t *path,
                                              const PlannerDwaPoint2f_t *obstacles,
                                              uint16_t obs_count,
                                              PlannerDwaPoint2f_t *sub_goal_out);

void PlannerDwa_TwistToWheels(float v_mps,
                              float w_rps,
                              float wheel_base_m,
                              float *left_mps,
                              float *right_mps);

#ifdef __cplusplus
}
#endif

#endif /* PLANNER_DWA_H */
