/**
 * @file robot_status.h
 * @brief 供 OLED 仪表盘读取的系统状态快照（与控制任务解耦）。
 */
#ifndef ROBOT_STATUS_H
#define ROBOT_STATUS_H

#include <stdint.h>

typedef enum
{
  SYS_STATE_IDLE = 0,
  SYS_STATE_RUN_MANUAL,
  SYS_STATE_RUN_AUTO,
  SYS_STATE_RETURN,
  SYS_STATE_FAULT,
  SYS_STATE_ESTOP
} sys_state_t;

typedef enum
{
  LIDAR_STATE_INIT = 0,
  LIDAR_STATE_OK,
  LIDAR_STATE_LOST
} lidar_state_t;

typedef enum
{
  FAULT_NONE = 0,
  FAULT_F01_LIDAR_TIMEOUT,
  FAULT_F02_ENCODER_STALL,
  FAULT_F03_PLANNER_FAIL,
  FAULT_F04_LOW_BATTERY,
  FAULT_F05_MOTOR_LIMIT,
  FAULT_F06_OLED_I2C
} fault_code_t;

/* 页面定义：在组员设计基础上新增 SPEED 页（保留原 OLED 左右轮速度显示） */
typedef enum
{
  OLED_PAGE_MAIN = 0,
  OLED_PAGE_NAV,
  OLED_PAGE_SENSOR,
  OLED_PAGE_TUNE,
  OLED_PAGE_SPEED,     /* 老 OLED 的左右轮速度页，保留为可切换页面 */
  OLED_PAGE_COUNT
} oled_page_t;

typedef struct
{
  sys_state_t sys_state;
  fault_code_t fault_code;
  uint8_t fault_active;
  uint8_t estop_active;
  uint8_t pwm_enabled;

  float battery_v;
  lidar_state_t lidar;
  float lidar_hz;

  float x_m;
  float y_m;
  float theta_deg;
  float v_mps;

  char target[12];
  char path_status[8];

  char nav_mode[12];
  uint8_t map_pct;
  uint8_t frontier_count;
  uint8_t astar_found;
  float dist_target_m;

  int32_t enc_left;
  int32_t enc_right;
  uint8_t adc_pct[3];

  float tune_kp;
  float tune_ki;
  float tune_vmax;

  /* SPEED 页用 */
  float wheel_speed_left_mps;
  float wheel_speed_right_mps;
} robot_status_t;

void RobotStatus_SetSnapshot(const robot_status_t *status);
void RobotStatus_GetSnapshot(robot_status_t *status);

const char *RobotStatus_SysStateName(sys_state_t state);
const char *RobotStatus_FaultCodeString(fault_code_t code);
const char *RobotStatus_FaultMessage(fault_code_t code);

#endif /* ROBOT_STATUS_H */
