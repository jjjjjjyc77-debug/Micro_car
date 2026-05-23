/**
 * @file nav_controller.c
 * @brief 导航状态机：SLAM 更新、A* 重规划、DWA 局部控制与运动目标输出。
 */
#include "nav_controller.h"

#include "lidar_scan.h"
#include "nav_config.h"
#include "odom.h"
#include "planner_dwa.h"
#include "slam.h"
#include <math.h>
#include <string.h>

#define NAV_PI                   3.14159265358979323846f
#define NAV_FALLBACK_V_MPS       0.06f
#define NAV_FALLBACK_W_GAIN      2.0f
#define NAV_FALLBACK_W_MAX_RPS   0.8f
#define NAV_TURN_IN_PLACE_RAD    0.45f

static NavStatus_t s_nav_status;
static LidarScanFrame_t s_nav_scan;
static uint16_t s_nav_scan_seq;

static uint8_t s_auto_requested;
static int32_t s_goal_x_mm;
static int32_t s_goal_y_mm;
static float s_cmd_v_mps;
static float s_cmd_w_rps;
static float s_wheel_left_mps;
static float s_wheel_right_mps;
static uint8_t s_wheel_targets_valid;

static PlannerAstarWorldPath_t s_astar_path;
static PlannerAstarStats_t s_astar_stats;
static PlannerAstarStatus_t s_astar_status;
static uint32_t s_last_astar_ms;
static uint32_t s_last_dwa_ms;
static uint16_t s_dwa_stall_count;

static void Nav_CopyText(char *dst, uint32_t dst_len, const char *src)
{
  if ((dst == NULL) || (dst_len == 0U))
  {
    return;
  }

  dst[0] = '\0';
  if (src == NULL)
  {
    return;
  }

  (void)strncpy(dst, src, dst_len - 1U);
  dst[dst_len - 1U] = '\0';
}

static float Nav_DistanceM(int32_t x0_mm, int32_t y0_mm, int32_t x1_mm, int32_t y1_mm)
{
  float dx = ((float)x1_mm - (float)x0_mm) / 1000.0f;
  float dy = ((float)y1_mm - (float)y0_mm) / 1000.0f;
  return sqrtf((dx * dx) + (dy * dy));
}

static float Nav_NormAngle(float angle_rad)
{
  while (angle_rad > NAV_PI)
  {
    angle_rad -= 2.0f * NAV_PI;
  }
  while (angle_rad < -NAV_PI)
  {
    angle_rad += 2.0f * NAV_PI;
  }
  return angle_rad;
}

static float Nav_Clampf(float value, float lo, float hi)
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

static void Nav_ApplyFallbackControl(const SlamPose_t *pose)
{
  float px_m;
  float py_m;
  float theta_rad;
  float gx_m;
  float gy_m;
  float target_rad;
  float err_rad;
  float v_mps;
  float w_rps;

  if (pose == NULL)
  {
    return;
  }

  px_m = (float)pose->x_mm / 1000.0f;
  py_m = (float)pose->y_mm / 1000.0f;
  theta_rad = (float)pose->theta_mrad / 1000.0f;
  gx_m = (float)s_goal_x_mm / 1000.0f;
  gy_m = (float)s_goal_y_mm / 1000.0f;
  target_rad = atan2f(gy_m - py_m, gx_m - px_m);
  err_rad = Nav_NormAngle(target_rad - theta_rad);
  w_rps = Nav_Clampf(NAV_FALLBACK_W_GAIN * err_rad,
                     -NAV_FALLBACK_W_MAX_RPS,
                     NAV_FALLBACK_W_MAX_RPS);
  v_mps = NAV_FALLBACK_V_MPS;
  if (fabsf(err_rad) > NAV_TURN_IN_PLACE_RAD)
  {
    v_mps = 0.0f;
  }

  s_cmd_v_mps = v_mps;
  s_cmd_w_rps = w_rps;
  s_nav_status.cmd_v_mps = v_mps;
  s_nav_status.cmd_w_rps = w_rps;
  s_nav_status.dwa_valid = 0U;
  PlannerDwa_TwistToWheels(v_mps,
                            w_rps,
                            ODOM_WHEEL_BASE_M,
                            &s_wheel_left_mps,
                            &s_wheel_right_mps);
  s_wheel_targets_valid = 1U;
}

static void Nav_ClearWheelTargets(void)
{
  s_wheel_left_mps = 0.0f;
  s_wheel_right_mps = 0.0f;
  s_wheel_targets_valid = 0U;
  s_cmd_v_mps = 0.0f;
  s_cmd_w_rps = 0.0f;
}

static void Nav_ResetAutoRuntime(void)
{
  (void)memset(&s_astar_path, 0, sizeof(s_astar_path));
  (void)memset(&s_astar_stats, 0, sizeof(s_astar_stats));
  s_astar_status = PLANNER_ASTAR_NO_PATH;
  s_last_astar_ms = 0U;
  s_last_dwa_ms = 0U;
  s_dwa_stall_count = 0U;
  Nav_ClearWheelTargets();
}

static uint8_t Nav_ShouldReplanAstar(uint32_t now_ms, SlamMapInfo_t *map)
{
  if ((map == NULL) || (map->update_count < NAV_DWA_MIN_MAP_UPDATES) ||
      (map->coverage_pct < NAV_DWA_MIN_MAP_COVERAGE_PCT))
  {
    return 0U;
  }

  if ((s_astar_status != PLANNER_ASTAR_OK) &&
      (s_astar_status != PLANNER_ASTAR_PATH_TOO_LONG))
  {
    return 1U;
  }

  if ((now_ms - s_last_astar_ms) >= NAV_DWA_ASTAR_REPLAN_MS)
  {
    return 1U;
  }

  return 0U;
}

static void Nav_RunAstarIfNeeded(uint32_t now_ms, const SlamPose_t *pose, SlamMapInfo_t *map)
{
  if ((pose == NULL) || (map == NULL))
  {
    return;
  }

  if (Nav_ShouldReplanAstar(now_ms, map) == 0U)
  {
    return;
  }

  s_astar_status = PlannerAstar_PlanWorld(pose->x_mm,
                                          pose->y_mm,
                                          s_goal_x_mm,
                                          s_goal_y_mm,
                                          NAV_DWA_BLOCK_UNKNOWN,
                                          &s_astar_path,
                                          &s_astar_stats);
  s_last_astar_ms = now_ms;
}

static void Nav_RunDwa(uint32_t now_ms, const SlamPose_t *pose, const OdomState_t *odom)
{
  PlannerDwaState_t state;
  PlannerDwaPoint2f_t obstacles[NAV_DWA_MAX_OBS];
  PlannerDwaPoint2f_t sub_goal;
  PlannerDwaResult_t result;
  uint16_t obs_count;
  float goal_x_m;
  float goal_y_m;

  if ((pose == NULL) || (odom == NULL))
  {
    return;
  }

  if ((now_ms - s_last_dwa_ms) < NAV_DWA_UPDATE_MS)
  {
    if (s_last_dwa_ms != 0U)
    {
      return;
    }
  }
  s_last_dwa_ms = now_ms;

  state.x_m = (float)pose->x_mm / 1000.0f;
  state.y_m = (float)pose->y_mm / 1000.0f;
  state.theta_rad = ((float)pose->theta_mrad / 1000.0f);
  state.v_mps = odom->v_mps;
  state.w_rps = odom->w_rps;

  goal_x_m = (float)s_goal_x_mm / 1000.0f;
  goal_y_m = (float)s_goal_y_mm / 1000.0f;
  obs_count = PlannerDwa_ExtractObstacles(pose->x_mm,
                                          pose->y_mm,
                                          obstacles,
                                          NAV_DWA_MAX_OBS);

  if ((s_astar_status == PLANNER_ASTAR_OK) ||
      (s_astar_status == PLANNER_ASTAR_PATH_TOO_LONG))
  {
    result = PlannerDwa_ComputeWithPath(&state,
                                        s_cmd_v_mps,
                                        s_cmd_w_rps,
                                        goal_x_m,
                                        goal_y_m,
                                        &s_astar_path,
                                        obstacles,
                                        obs_count,
                                        &sub_goal);
  }
  else
  {
    result = PlannerDwa_Compute(&state,
                                s_cmd_v_mps,
                                s_cmd_w_rps,
                                goal_x_m,
                                goal_y_m,
                                obstacles,
                                obs_count);
  }

  s_cmd_v_mps = result.v_mps;
  s_cmd_w_rps = result.w_rps;
  s_nav_status.dwa_valid = result.valid;
  s_nav_status.cmd_v_mps = result.v_mps;
  s_nav_status.cmd_w_rps = result.w_rps;

  if (result.valid == 0U)
  {
    s_dwa_stall_count++;
    Nav_ApplyFallbackControl(pose);
    if ((s_dwa_stall_count * NAV_DWA_UPDATE_MS) >= NAV_DWA_STALL_TIMEOUT_MS)
    {
      NavController_SetFault(FAULT_F03_PLANNER_FAIL);
    }
    return;
  }

  s_dwa_stall_count = 0U;
  PlannerDwa_TwistToWheels(result.v_mps,
                            result.w_rps,
                            ODOM_WHEEL_BASE_M,
                            &s_wheel_left_mps,
                            &s_wheel_right_mps);
  s_wheel_targets_valid = 1U;
}

static void Nav_UpdateAuto(uint32_t now_ms)
{
  SlamPose_t pose;
  SlamMapInfo_t map;
  OdomState_t odom;
  float dist_goal_m;

  Slam_GetPose(&pose);
  Slam_GetMapInfo(&map);
  Odom_GetSnapshot(&odom);

  dist_goal_m = Nav_DistanceM(pose.x_mm, pose.y_mm, s_goal_x_mm, s_goal_y_mm);
  s_nav_status.dist_target_m = dist_goal_m;

  if (dist_goal_m <= NAV_DWA_GOAL_REACH_M)
  {
    NavController_StopAuto();
    return;
  }

  Nav_RunAstarIfNeeded(now_ms, &pose, &map);
  s_nav_status.astar_ok = ((s_astar_status == PLANNER_ASTAR_OK) ||
                           (s_astar_status == PLANNER_ASTAR_PATH_TOO_LONG)) ? 1U : 0U;
  Nav_RunDwa(now_ms, &pose, &odom);

  if (s_wheel_targets_valid == 0U)
  {
    Nav_ApplyFallbackControl(&pose);
  }
}

void NavController_Init(void)
{
  (void)memset(&s_nav_status, 0, sizeof(s_nav_status));
  (void)memset(&s_nav_scan, 0, sizeof(s_nav_scan));
  s_nav_scan_seq = 0U;
  s_auto_requested = 0U;
  s_goal_x_mm = NAV_DEFAULT_GOAL_X_MM;
  s_goal_y_mm = NAV_DEFAULT_GOAL_Y_MM;
  Nav_ResetAutoRuntime();
  Slam_Init();
  PlannerAstar_Init();
  PlannerDwa_Init();
  s_nav_status.mode = NAV_MODE_STOP;
  s_nav_status.sys_state = SYS_STATE_IDLE;
  s_nav_status.fault_code = FAULT_NONE;
  Nav_CopyText(s_nav_status.target, sizeof(s_nav_status.target), "IDLE");
  Nav_CopyText(s_nav_status.mode_name, sizeof(s_nav_status.mode_name), "STOP");
  NavController_StartAuto(NAV_DEFAULT_GOAL_X_MM, NAV_DEFAULT_GOAL_Y_MM);
}

void NavController_Update(uint32_t now_ms)
{
  if (LidarScan_TryGetLatest(&s_nav_scan, (uint16_t)(s_nav_scan_seq + 1U)) != 0U)
  {
    OdomState_t odom;
    s_nav_scan_seq++;
    Odom_GetSnapshot(&odom);
    (void)Slam_UpdateFromScan(&s_nav_scan, &odom);
  }

  if (s_nav_status.fault_active != 0U)
  {
    s_nav_status.mode = NAV_MODE_FAULT;
    s_nav_status.sys_state = SYS_STATE_FAULT;
    s_nav_status.pwm_enabled = 0U;
    s_nav_status.auto_active = 0U;
    Nav_ClearWheelTargets();
    Nav_CopyText(s_nav_status.target, sizeof(s_nav_status.target), "FAULT");
    Nav_CopyText(s_nav_status.mode_name, sizeof(s_nav_status.mode_name), "FAULT");
    return;
  }

  if (s_auto_requested != 0U)
  {
    s_nav_status.mode = NAV_MODE_AUTO;
    s_nav_status.sys_state = SYS_STATE_RUN_AUTO;
    s_nav_status.fault_code = FAULT_NONE;
    s_nav_status.pwm_enabled = 1U;
    s_nav_status.auto_active = 1U;
    Nav_CopyText(s_nav_status.target, sizeof(s_nav_status.target), "AUTO");
    Nav_CopyText(s_nav_status.mode_name, sizeof(s_nav_status.mode_name), "AUTO_DWA");
    Nav_UpdateAuto(now_ms);
    return;
  }

  s_nav_status.mode = NAV_MODE_STOP;
  s_nav_status.sys_state = SYS_STATE_IDLE;
  s_nav_status.fault_code = FAULT_NONE;
  s_nav_status.pwm_enabled = 0U;
  s_nav_status.auto_active = 0U;
  s_nav_status.dwa_valid = 0U;
  s_nav_status.astar_ok = 0U;
  s_nav_status.dist_target_m = 0.0f;
  Nav_ClearWheelTargets();
  Nav_CopyText(s_nav_status.target, sizeof(s_nav_status.target), "IDLE");
  Nav_CopyText(s_nav_status.mode_name, sizeof(s_nav_status.mode_name), "STOP");
}

void NavController_StartAuto(int32_t goal_x_mm, int32_t goal_y_mm)
{
  SlamPose_t pose;

  s_auto_requested = 1U;
  s_goal_x_mm = goal_x_mm;
  s_goal_y_mm = goal_y_mm;
  Nav_ResetAutoRuntime();
  s_nav_status.auto_active = 1U;
  s_nav_status.dwa_valid = 0U;
  s_nav_status.astar_ok = 0U;
  Slam_GetPose(&pose);
  s_nav_status.dist_target_m = Nav_DistanceM(pose.x_mm, pose.y_mm, goal_x_mm, goal_y_mm);
  Nav_ApplyFallbackControl(&pose);
}

void NavController_StopAuto(void)
{
  s_auto_requested = 0U;
  s_nav_status.auto_active = 0U;
  Nav_ResetAutoRuntime();
}

uint8_t NavController_IsAutoActive(void)
{
  return s_auto_requested;
}

uint8_t NavController_GetWheelTargets(float *left_mps, float *right_mps)
{
  if ((left_mps == NULL) || (right_mps == NULL) ||
      (s_auto_requested == 0U) || (s_wheel_targets_valid == 0U))
  {
    return 0U;
  }

  *left_mps = s_wheel_left_mps;
  *right_mps = s_wheel_right_mps;
  return 1U;
}

void NavController_SetFault(fault_code_t fault_code)
{
  s_nav_status.fault_active = 1U;
  s_nav_status.fault_code = fault_code;
  s_nav_status.mode = NAV_MODE_FAULT;
  s_nav_status.sys_state = SYS_STATE_FAULT;
  s_nav_status.pwm_enabled = 0U;
  s_nav_status.auto_active = 0U;
  s_auto_requested = 0U;
  Nav_ClearWheelTargets();
  Nav_CopyText(s_nav_status.target, sizeof(s_nav_status.target), "FAULT");
  Nav_CopyText(s_nav_status.mode_name, sizeof(s_nav_status.mode_name), "FAULT");
}

void NavController_ClearFault(void)
{
  s_nav_status.fault_active = 0U;
  s_nav_status.fault_code = FAULT_NONE;
  NavController_StartAuto(s_goal_x_mm, s_goal_y_mm);
}

void NavController_GetStatus(NavStatus_t *status)
{
  if (status == NULL)
  {
    return;
  }

  *status = s_nav_status;
}
