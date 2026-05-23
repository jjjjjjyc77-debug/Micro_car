#include "slam.h"

#include "nav_config.h"
#include "scan_matcher.h"
#include <math.h>
#include <string.h>

#define SLAM_PI                  3.14159265358979323846f
#define SLAM_LOG_ODDS_NEUTRAL    40U
#define SLAM_LOG_ODDS_MAX        100U

static uint8_t s_log_odds[NAV_MAP_W * NAV_MAP_H];
static SlamPose_t s_pose;
static SlamMapInfo_t s_info;
static ScanMatcherStats_t s_match_stats;

static int32_t Slam_RoundToInt(float value)
{
  return (int32_t)((value >= 0.0f) ? (value + 0.5f) : (value - 0.5f));
}

static uint8_t Slam_WorldToGrid(int32_t x_mm, int32_t y_mm, int16_t *gx, int16_t *gy)
{
  int32_t x_rel = x_mm + NAV_MAP_ORIGIN_X_MM;
  int32_t y_rel = y_mm + NAV_MAP_ORIGIN_Y_MM;
  int32_t mx;
  int32_t my;

  if ((x_rel < 0) || (y_rel < 0) ||
      (x_rel >= (int32_t)(NAV_MAP_W * NAV_MAP_RES_MM)) ||
      (y_rel >= (int32_t)(NAV_MAP_H * NAV_MAP_RES_MM)))
  {
    return 0U;
  }

  mx = x_rel / (int32_t)NAV_MAP_RES_MM;
  my = y_rel / (int32_t)NAV_MAP_RES_MM;

  *gx = (int16_t)mx;
  *gy = (int16_t)my;
  return 1U;
}

static uint8_t Slam_ClipRayEndpoint(int32_t x_mm,
                                    int32_t y_mm,
                                    float angle_rad,
                                    uint16_t range_mm,
                                    int16_t *gx,
                                    int16_t *gy)
{
  const float cos_a = cosf(angle_rad);
  const float sin_a = sinf(angle_rad);
  const float x_min = -(float)NAV_MAP_ORIGIN_X_MM;
  const float y_min = -(float)NAV_MAP_ORIGIN_Y_MM;
  const float x_max = (float)((int32_t)(NAV_MAP_W * NAV_MAP_RES_MM) - NAV_MAP_ORIGIN_X_MM - 1);
  const float y_max = (float)((int32_t)(NAV_MAP_H * NAV_MAP_RES_MM) - NAV_MAP_ORIGIN_Y_MM - 1);
  float max_t = (float)range_mm;
  int32_t end_x_mm;
  int32_t end_y_mm;

  if (cos_a > 0.0001f)
  {
    float t = (x_max - (float)x_mm) / cos_a;
    if ((t >= 0.0f) && (t < max_t)) max_t = t;
  }
  else if (cos_a < -0.0001f)
  {
    float t = (x_min - (float)x_mm) / cos_a;
    if ((t >= 0.0f) && (t < max_t)) max_t = t;
  }

  if (sin_a > 0.0001f)
  {
    float t = (y_max - (float)y_mm) / sin_a;
    if ((t >= 0.0f) && (t < max_t)) max_t = t;
  }
  else if (sin_a < -0.0001f)
  {
    float t = (y_min - (float)y_mm) / sin_a;
    if ((t >= 0.0f) && (t < max_t)) max_t = t;
  }

  if (max_t < 0.0f)
  {
    return 0U;
  }

  end_x_mm = x_mm + Slam_RoundToInt(cos_a * max_t);
  end_y_mm = y_mm + Slam_RoundToInt(sin_a * max_t);
  return Slam_WorldToGrid(end_x_mm, end_y_mm, gx, gy);
}

static uint16_t Slam_Index(int16_t gx, int16_t gy)
{
  return (uint16_t)(((uint16_t)gy * (uint16_t)NAV_MAP_W) + (uint16_t)gx);
}

static void Slam_MarkFree(int16_t gx, int16_t gy)
{
  uint16_t idx;

  if ((gx < 0) || (gy < 0) || (gx >= (int16_t)NAV_MAP_W) || (gy >= (int16_t)NAV_MAP_H))
  {
    return;
  }

  idx = Slam_Index(gx, gy);
  if (s_log_odds[idx] > NAV_SLAM_FREE_DEC)
  {
    s_log_odds[idx] = (uint8_t)(s_log_odds[idx] - NAV_SLAM_FREE_DEC);
  }
  else
  {
    s_log_odds[idx] = 0U;
  }
}

static void Slam_MarkOccupied(int16_t gx, int16_t gy)
{
  uint16_t idx;

  if ((gx < 0) || (gy < 0) || (gx >= (int16_t)NAV_MAP_W) || (gy >= (int16_t)NAV_MAP_H))
  {
    return;
  }

  idx = Slam_Index(gx, gy);
  if (s_log_odds[idx] <= (uint8_t)(SLAM_LOG_ODDS_MAX - NAV_SLAM_HIT_INC))
  {
    s_log_odds[idx] = (uint8_t)(s_log_odds[idx] + NAV_SLAM_HIT_INC);
  }
  else
  {
    s_log_odds[idx] = SLAM_LOG_ODDS_MAX;
  }
}

static void Slam_RayTraceFree(int16_t x0, int16_t y0, int16_t x1, int16_t y1)
{
  int16_t dx = (x1 > x0) ? (int16_t)(x1 - x0) : (int16_t)(x0 - x1);
  int16_t dy = (y1 > y0) ? (int16_t)(y1 - y0) : (int16_t)(y0 - y1);
  int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = (int16_t)(dx - dy);
  int16_t x = x0;
  int16_t y = y0;

  while ((x != x1) || (y != y1))
  {
    int16_t e2;

    Slam_MarkFree(x, y);
    e2 = (int16_t)(2 * err);
    if (e2 > -dy)
    {
      err = (int16_t)(err - dy);
      x = (int16_t)(x + sx);
    }
    if (e2 < dx)
    {
      err = (int16_t)(err + dx);
      y = (int16_t)(y + sy);
    }
  }
}

static uint8_t Slam_CellStateFromLogOdds(uint8_t value)
{
  if (value >= NAV_SLAM_OCC_THRESHOLD)
  {
    return (uint8_t)SLAM_CELL_OCC;
  }
  if (value <= NAV_SLAM_FREE_THRESHOLD)
  {
    return (uint8_t)SLAM_CELL_FREE;
  }
  return (uint8_t)SLAM_CELL_UNKNOWN;
}

static void Slam_UpdateCoverage(void)
{
  uint32_t known = 0U;
  uint16_t cells = Slam_GetCellCount();

  for (uint16_t i = 0U; i < cells; i++)
  {
    if (Slam_CellStateFromLogOdds(s_log_odds[i]) != (uint8_t)SLAM_CELL_UNKNOWN)
    {
      known++;
    }
  }

  s_info.coverage_pct = (uint8_t)((known * 100U) / (uint32_t)cells);
}

void Slam_Init(void)
{
  for (uint16_t i = 0U; i < Slam_GetCellCount(); i++)
  {
    s_log_odds[i] = SLAM_LOG_ODDS_NEUTRAL;
  }

  (void)memset(&s_pose, 0, sizeof(s_pose));
  (void)memset(&s_info, 0, sizeof(s_info));
  (void)memset(&s_match_stats, 0, sizeof(s_match_stats));
  s_info.width = (uint8_t)NAV_MAP_W;
  s_info.height = (uint8_t)NAV_MAP_H;
  ScanMatcher_Init();
  s_info.res_mm = (uint16_t)NAV_MAP_RES_MM;
}

uint8_t Slam_UpdateFromScan(const LidarScanFrame_t *scan, const OdomState_t *odom)
{
  int16_t robot_gx;
  int16_t robot_gy;
  int32_t lidar_x_mm;
  int32_t lidar_y_mm;
  float theta;
  float cos_theta;
  float sin_theta;
  SlamPose_t pred_pose;
  SlamPose_t final_pose;

  if ((scan == NULL) || (odom == NULL))
  {
    return 0U;
  }

  pred_pose.x_mm = Slam_RoundToInt(odom->x_m * 1000.0f);
  pred_pose.y_mm = Slam_RoundToInt(odom->y_m * 1000.0f);
  pred_pose.theta_mrad = Slam_RoundToInt(odom->theta_rad * 1000.0f);
  pred_pose.ts_ms = odom->ts_ms;
  final_pose = pred_pose;

  (void)memset(&s_match_stats, 0, sizeof(s_match_stats));
  if ((NAV_MATCH_ENABLE != 0U) && (s_info.update_count >= (uint32_t)NAV_MATCH_MIN_MAP_UPDATES))
  {
    (void)ScanMatcher_Match(scan, &pred_pose, &final_pose, &s_match_stats);
  }

  s_pose = final_pose;
  theta = ((float)final_pose.theta_mrad / 1000.0f);
  cos_theta = cosf(theta);
  sin_theta = sinf(theta);
  lidar_x_mm = final_pose.x_mm +
               Slam_RoundToInt((cos_theta * (float)NAV_LIDAR_X_OFFSET_MM) -
                               (sin_theta * (float)NAV_LIDAR_Y_OFFSET_MM));
  lidar_y_mm = final_pose.y_mm +
               Slam_RoundToInt((sin_theta * (float)NAV_LIDAR_X_OFFSET_MM) +
                               (cos_theta * (float)NAV_LIDAR_Y_OFFSET_MM));

  if (Slam_WorldToGrid(lidar_x_mm, lidar_y_mm, &robot_gx, &robot_gy) == 0U)
  {
    return 0U;
  }

  for (uint16_t i = 0U; (i < scan->n_points) && (i < LIDAR_SCAN_POINTS_PER_SCAN); i++)
  {
    uint16_t dist_mm;
    uint8_t has_hit;
    float angle_rad;
    int32_t end_x_mm;
    int32_t end_y_mm;
    int16_t end_gx;
    int16_t end_gy;

    if (scan->pts[i].present == 0U)
    {
      continue;
    }

    dist_mm = (uint16_t)(scan->pts[i].distance_q2 >> 2);
    if ((scan->pts[i].valid == 0U) || (dist_mm == 0U))
    {
      dist_mm = NAV_SLAM_MAX_RANGE_MM;
      has_hit = 0U;
    }
    else if (dist_mm < NAV_SLAM_MIN_RANGE_MM)
    {
      continue;
    }
    else if (dist_mm > NAV_SLAM_MAX_RANGE_MM)
    {
      dist_mm = NAV_SLAM_MAX_RANGE_MM;
      has_hit = 0U;
    }
    else
    {
      has_hit = 1U;
    }

    angle_rad = theta + (((float)NAV_LIDAR_YAW_OFFSET_MRAD) / 1000.0f) +
                (((float)i * (float)LIDAR_SCAN_ANGLE_STEP_MILLI_DEG) *
                 (SLAM_PI / 180000.0f));
    end_x_mm = lidar_x_mm + Slam_RoundToInt(cosf(angle_rad) * (float)dist_mm);
    end_y_mm = lidar_y_mm + Slam_RoundToInt(sinf(angle_rad) * (float)dist_mm);

    if (Slam_WorldToGrid(end_x_mm, end_y_mm, &end_gx, &end_gy) == 0U)
    {
      if (Slam_ClipRayEndpoint(lidar_x_mm, lidar_y_mm, angle_rad, dist_mm, &end_gx, &end_gy) == 0U)
      {
        continue;
      }
      has_hit = 0U;
    }

    Slam_RayTraceFree(robot_gx, robot_gy, end_gx, end_gy);
    if (has_hit != 0U)
    {
      Slam_MarkOccupied(end_gx, end_gy);
    }
  }

  s_info.map_seq++;
  s_info.update_count++;
  Slam_UpdateCoverage();
  return 1U;
}

void Slam_GetPose(SlamPose_t *pose)
{
  if (pose == NULL)
  {
    return;
  }

  *pose = s_pose;
}

void Slam_GetMapInfo(SlamMapInfo_t *info)
{
  if (info == NULL)
  {
    return;
  }

  *info = s_info;
}

uint8_t Slam_GetMapCell(uint16_t index)
{
  if (index >= Slam_GetCellCount())
  {
    return (uint8_t)SLAM_CELL_UNKNOWN;
  }

  return Slam_CellStateFromLogOdds(s_log_odds[index]);
}

uint16_t Slam_GetCellCount(void)
{
  return (uint16_t)(NAV_MAP_W * NAV_MAP_H);
}
