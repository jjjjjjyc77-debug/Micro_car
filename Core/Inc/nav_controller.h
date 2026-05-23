/**
 * @file nav_controller.h
 * @brief 导航状态机：SLAM + A* + DWA 自动导航，蓝牙仅用于遥测。
 */
#ifndef NAV_CONTROLLER_H
#define NAV_CONTROLLER_H

#include "planner_astar.h"
#include "robot_status.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  NAV_MODE_STOP = 0,
  NAV_MODE_MANUAL_BT,
  NAV_MODE_AUTO,
  NAV_MODE_FAULT
} NavMode_t;

typedef struct
{
  NavMode_t mode;
  sys_state_t sys_state;
  fault_code_t fault_code;
  uint8_t fault_active;
  uint8_t pwm_enabled;
  uint8_t auto_active;
  uint8_t dwa_valid;
  uint8_t astar_ok;
  float cmd_v_mps;
  float cmd_w_rps;
  float dist_target_m;
  char target[12];
  char mode_name[12];
} NavStatus_t;

void NavController_Init(void);
void NavController_Update(uint32_t now_ms);
void NavController_StartAuto(int32_t goal_x_mm, int32_t goal_y_mm);
void NavController_StopAuto(void);
uint8_t NavController_IsAutoActive(void);
uint8_t NavController_GetWheelTargets(float *left_mps, float *right_mps);
void NavController_SetFault(fault_code_t fault_code);
void NavController_ClearFault(void);
void NavController_GetStatus(NavStatus_t *status);

#ifdef __cplusplus
}
#endif

#endif /* NAV_CONTROLLER_H */
