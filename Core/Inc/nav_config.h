#ifndef NAV_CONFIG_H
#define NAV_CONFIG_H

#include <stdint.h>

#define NAV_MAP_W                  80U
#define NAV_MAP_H                  80U
#define NAV_MAP_RES_MM             50U
#define NAV_MAP_ORIGIN_X_MM        ((int32_t)((NAV_MAP_W * NAV_MAP_RES_MM) / 2U))
#define NAV_MAP_ORIGIN_Y_MM        ((int32_t)((NAV_MAP_H * NAV_MAP_RES_MM) / 2U))

#define NAV_MAP_CHUNK_SIZE         128U
#define NAV_MAP_TX_PERIOD_MS       100U
#define NAV_STATUS_TX_PERIOD_MS    200U
#define NAV_PATH_TX_PERIOD_MS      500U

#define NAV_ASTAR_MAX_PATH         64U
#define NAV_ASTAR_INFLATE_RADIUS_CELLS 2U
#define NAV_ASTAR_TREAT_UNKNOWN_AS_BLOCKED 1U
#define NAV_ASTAR_COST_STRAIGHT    10U
#define NAV_ASTAR_COST_DIAGONAL    14U

#define NAV_SLAM_MIN_RANGE_MM      150U
#define NAV_SLAM_MAX_RANGE_MM      3500U
#define NAV_SLAM_HIT_INC           4U
#define NAV_SLAM_FREE_DEC          1U
#define NAV_SLAM_OCC_THRESHOLD     64U
#define NAV_SLAM_FREE_THRESHOLD    24U

#define NAV_MATCH_ENABLE           1U
#define NAV_MATCH_MIN_MAP_UPDATES  3U
#define NAV_MATCH_MIN_OCC_CELLS    8U
#define NAV_MATCH_MIN_USED_POINTS  12U
#define NAV_MATCH_DOWNSAMPLE       5U
#define NAV_MATCH_MIN_RANGE_MM     150U
#define NAV_MATCH_MAX_RANGE_MM     3000U
#define NAV_MATCH_XY_RANGE_MM      100
#define NAV_MATCH_XY_COARSE_STEP_MM 50
#define NAV_MATCH_XY_FINE_STEP_MM  25
#define NAV_MATCH_THETA_RANGE_MRAD 105
#define NAV_MATCH_THETA_COARSE_STEP_MRAD 35
#define NAV_MATCH_THETA_FINE_STEP_MRAD 17
#define NAV_MATCH_MIN_SCORE        30
#define NAV_MATCH_MIN_SCORE_GAIN   4
#define NAV_MATCH_OCC_SCORE        10
#define NAV_MATCH_NEAR_OCC_SCORE   3
#define NAV_MATCH_FREE_SCORE       (-1)
#define NAV_LIDAR_YAW_OFFSET_MRAD  0
#define NAV_LIDAR_X_OFFSET_MM      0
#define NAV_LIDAR_Y_OFFSET_MM      0

#define NAV_DEFAULT_GOAL_X_MM      2700
#define NAV_DEFAULT_GOAL_Y_MM      100

#define NAV_DWA_MAX_OBS            64U
#define NAV_DWA_UPDATE_MS          50U
#define NAV_DWA_ASTAR_REPLAN_MS    1500U
#define NAV_DWA_STALL_TIMEOUT_MS   500U
#define NAV_DWA_MIN_MAP_UPDATES    3U
#define NAV_DWA_MIN_MAP_COVERAGE_PCT 1U
#define NAV_DWA_BLOCK_UNKNOWN      0U

#define NAV_DWA_V_MIN_MPS          (-0.20f)
#define NAV_DWA_V_MAX_MPS          0.25f
#define NAV_DWA_W_MIN_RPS          (-1.0f)
#define NAV_DWA_W_MAX_RPS          1.0f
#define NAV_DWA_V_ACCEL_MPS2       1.0f
#define NAV_DWA_W_ACCEL_RPS2       1.22f
#define NAV_DWA_V_RESO_MPS         0.05f
#define NAV_DWA_W_RESO_RPS         0.174532925f
#define NAV_DWA_PREDICT_TIME_S     1.2f
#define NAV_DWA_DT_S               0.1f
#define NAV_DWA_ROBOT_RADIUS_M     0.11f
#define NAV_DWA_OBS_RADIUS_M       1.2f
#define NAV_DWA_LOOK_AHEAD_M       0.4f
#define NAV_DWA_ALPHA              6.0f
#define NAV_DWA_BETA               0.4f
#define NAV_DWA_GAMMA              7.0f
#define NAV_DWA_MIN_V_ABS_MPS      0.02f
#define NAV_DWA_GOAL_REACH_M       0.25f

#endif /* NAV_CONFIG_H */
