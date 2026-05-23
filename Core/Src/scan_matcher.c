#include "scan_matcher.h"

#include "nav_config.h"
#include <math.h>
#include <string.h>

#define MATCH_PI 3.14159265358979323846f
#define MATCH_MAX_POINTS ((LIDAR_SCAN_POINTS_PER_SCAN + NAV_MATCH_DOWNSAMPLE - 1U) / NAV_MATCH_DOWNSAMPLE)

typedef struct
{
  int16_t x_mm;
  int16_t y_mm;
} MatchPoint_t;

static uint16_t ScanMatcher_CountOccupiedCells(void)
{
  uint16_t occ = 0U;
  uint16_t cells = Slam_GetCellCount();

  for (uint16_t i = 0U; i < cells; i++)
  {
    if (Slam_GetMapCell(i) == (uint8_t)SLAM_CELL_OCC)
    {
      occ++;
    }
  }

  return occ;
}

static uint8_t Match_WorldToGrid(int32_t x_mm, int32_t y_mm, int16_t *gx, int16_t *gy)
{
  int32_t x_rel = x_mm + NAV_MAP_ORIGIN_X_MM;
  int32_t y_rel = y_mm + NAV_MAP_ORIGIN_Y_MM;

  if ((gx == NULL) || (gy == NULL))
  {
    return 0U;
  }

  if ((x_rel < 0) || (y_rel < 0) ||
      (x_rel >= (int32_t)(NAV_MAP_W * NAV_MAP_RES_MM)) ||
      (y_rel >= (int32_t)(NAV_MAP_H * NAV_MAP_RES_MM)))
  {
    return 0U;
  }

  *gx = (int16_t)(x_rel / (int32_t)NAV_MAP_RES_MM);
  *gy = (int16_t)(y_rel / (int32_t)NAV_MAP_RES_MM);
  return 1U;
}

static uint16_t Match_Index(int16_t gx, int16_t gy)
{
  return (uint16_t)(((uint16_t)gy * (uint16_t)NAV_MAP_W) + (uint16_t)gx);
}

static uint8_t Match_CellAt(int16_t gx, int16_t gy)
{
  if ((gx < 0) || (gy < 0) || (gx >= (int16_t)NAV_MAP_W) || (gy >= (int16_t)NAV_MAP_H))
  {
    return (uint8_t)SLAM_CELL_UNKNOWN;
  }

  return Slam_GetMapCell(Match_Index(gx, gy));
}

static int32_t Match_CellScore(int16_t gx, int16_t gy)
{
  if (Match_CellAt(gx, gy) == (uint8_t)SLAM_CELL_OCC)
  {
    return NAV_MATCH_OCC_SCORE;
  }

  for (int16_t dy = -1; dy <= 1; dy++)
  {
    for (int16_t dx = -1; dx <= 1; dx++)
    {
      if ((dx == 0) && (dy == 0))
      {
        continue;
      }
      if (Match_CellAt((int16_t)(gx + dx), (int16_t)(gy + dy)) == (uint8_t)SLAM_CELL_OCC)
      {
        return NAV_MATCH_NEAR_OCC_SCORE;
      }
    }
  }

  if (Match_CellAt(gx, gy) == (uint8_t)SLAM_CELL_FREE)
  {
    return NAV_MATCH_FREE_SCORE;
  }

  return 0;
}

static uint16_t Match_BuildPoints(const LidarScanFrame_t *scan, MatchPoint_t *points, uint16_t max_points)
{
  uint16_t count = 0U;
  const float yaw_offset_rad = ((float)NAV_LIDAR_YAW_OFFSET_MRAD) / 1000.0f;

  if ((scan == NULL) || (points == NULL) || (max_points == 0U))
  {
    return 0U;
  }

  for (uint16_t i = 0U; (i < scan->n_points) && (i < LIDAR_SCAN_POINTS_PER_SCAN); i = (uint16_t)(i + NAV_MATCH_DOWNSAMPLE))
  {
    uint16_t dist_mm;
    float angle_rad;
    int32_t x_mm;
    int32_t y_mm;

    if ((scan->pts[i].present == 0U) || (scan->pts[i].valid == 0U))
    {
      continue;
    }

    dist_mm = (uint16_t)(scan->pts[i].distance_q2 >> 2);
    if ((dist_mm < (uint16_t)NAV_MATCH_MIN_RANGE_MM) ||
        (dist_mm > (uint16_t)NAV_MATCH_MAX_RANGE_MM))
    {
      continue;
    }

    angle_rad = yaw_offset_rad +
                (((float)i * (float)LIDAR_SCAN_ANGLE_STEP_MILLI_DEG) *
                 (MATCH_PI / 180000.0f));
    x_mm = NAV_LIDAR_X_OFFSET_MM + (int32_t)lroundf(cosf(angle_rad) * (float)dist_mm);
    y_mm = NAV_LIDAR_Y_OFFSET_MM + (int32_t)lroundf(sinf(angle_rad) * (float)dist_mm);
    if ((x_mm < -32768) || (x_mm > 32767) || (y_mm < -32768) || (y_mm > 32767))
    {
      continue;
    }

    points[count].x_mm = (int16_t)x_mm;
    points[count].y_mm = (int16_t)y_mm;
    count++;
    if (count >= max_points)
    {
      break;
    }
  }

  return count;
}

static int32_t Match_ScoreCandidate(const MatchPoint_t *points,
                                    uint16_t count,
                                    int32_t x_mm,
                                    int32_t y_mm,
                                    int32_t theta_mrad,
                                    uint16_t *used_points)
{
  float theta_rad = ((float)theta_mrad) / 1000.0f;
  float cos_t = cosf(theta_rad);
  float sin_t = sinf(theta_rad);
  int32_t score = 0;
  uint16_t used = 0U;

  for (uint16_t i = 0U; i < count; i++)
  {
    int32_t wx_mm = x_mm + (int32_t)lroundf((cos_t * (float)points[i].x_mm) -
                                            (sin_t * (float)points[i].y_mm));
    int32_t wy_mm = y_mm + (int32_t)lroundf((sin_t * (float)points[i].x_mm) +
                                            (cos_t * (float)points[i].y_mm));
    int16_t gx;
    int16_t gy;

    if (Match_WorldToGrid(wx_mm, wy_mm, &gx, &gy) == 0U)
    {
      continue;
    }

    score += Match_CellScore(gx, gy);
    used++;
  }

  if (used_points != NULL)
  {
    *used_points = used;
  }

  return score;
}

static void Match_SearchWindow(const MatchPoint_t *points,
                               uint16_t count,
                               const SlamPose_t *pred,
                               int16_t center_dx_mm,
                               int16_t center_dy_mm,
                               int16_t center_dtheta_mrad,
                               int16_t xy_radius_mm,
                               int16_t xy_step_mm,
                               int16_t theta_radius_mrad,
                               int16_t theta_step_mrad,
                               ScanMatcherStats_t *best)
{
  for (int16_t dx = (int16_t)(center_dx_mm - xy_radius_mm);
       dx <= (int16_t)(center_dx_mm + xy_radius_mm);
       dx = (int16_t)(dx + xy_step_mm))
  {
    for (int16_t dy = (int16_t)(center_dy_mm - xy_radius_mm);
         dy <= (int16_t)(center_dy_mm + xy_radius_mm);
         dy = (int16_t)(dy + xy_step_mm))
    {
      for (int16_t dt = (int16_t)(center_dtheta_mrad - theta_radius_mrad);
           dt <= (int16_t)(center_dtheta_mrad + theta_radius_mrad);
           dt = (int16_t)(dt + theta_step_mrad))
      {
        uint16_t used = 0U;
        int32_t score;

        if ((dx < -NAV_MATCH_XY_RANGE_MM) || (dx > NAV_MATCH_XY_RANGE_MM) ||
            (dy < -NAV_MATCH_XY_RANGE_MM) || (dy > NAV_MATCH_XY_RANGE_MM) ||
            (dt < -NAV_MATCH_THETA_RANGE_MRAD) || (dt > NAV_MATCH_THETA_RANGE_MRAD))
        {
          continue;
        }

        score = Match_ScoreCandidate(points,
                                     count,
                                     pred->x_mm + dx,
                                     pred->y_mm + dy,
                                     pred->theta_mrad + dt,
                                     &used);
        if ((used >= (uint16_t)NAV_MATCH_MIN_USED_POINTS) &&
            ((best->used_points < (uint16_t)NAV_MATCH_MIN_USED_POINTS) || (score > best->best_score)))
        {
          best->best_score = score;
          best->used_points = used;
          best->dx_mm = dx;
          best->dy_mm = dy;
          best->dtheta_mrad = dt;
        }
      }
    }
  }
}

void ScanMatcher_Init(void)
{
}

uint8_t ScanMatcher_Match(const LidarScanFrame_t *scan,
                          const SlamPose_t *pred,
                          SlamPose_t *corrected,
                          ScanMatcherStats_t *stats)
{
  MatchPoint_t points[MATCH_MAX_POINTS];
  ScanMatcherStats_t local_stats;
  uint16_t point_count;
  uint16_t odom_used = 0U;

  if ((scan == NULL) || (pred == NULL) || (corrected == NULL))
  {
    return 0U;
  }

  (void)memset(&local_stats, 0, sizeof(local_stats));
  local_stats.best_score = -2147483647;
  local_stats.odom_score = -2147483647;
  *corrected = *pred;

  if (NAV_MATCH_ENABLE == 0U)
  {
    if (stats != NULL) *stats = local_stats;
    return 0U;
  }

  local_stats.occupied_cells = ScanMatcher_CountOccupiedCells();
  if (local_stats.occupied_cells < (uint16_t)NAV_MATCH_MIN_OCC_CELLS)
  {
    if (stats != NULL) *stats = local_stats;
    return 0U;
  }

  point_count = Match_BuildPoints(scan, points, MATCH_MAX_POINTS);
  if (point_count < (uint16_t)NAV_MATCH_MIN_USED_POINTS)
  {
    if (stats != NULL) *stats = local_stats;
    return 0U;
  }

  local_stats.odom_score = Match_ScoreCandidate(points,
                                                point_count,
                                                pred->x_mm,
                                                pred->y_mm,
                                                pred->theta_mrad,
                                                &odom_used);
  local_stats.best_score = local_stats.odom_score;
  local_stats.used_points = odom_used;
  local_stats.dx_mm = 0;
  local_stats.dy_mm = 0;
  local_stats.dtheta_mrad = 0;

  Match_SearchWindow(points,
                     point_count,
                     pred,
                     0,
                     0,
                     0,
                     (int16_t)NAV_MATCH_XY_RANGE_MM,
                     (int16_t)NAV_MATCH_XY_COARSE_STEP_MM,
                     (int16_t)NAV_MATCH_THETA_RANGE_MRAD,
                     (int16_t)NAV_MATCH_THETA_COARSE_STEP_MRAD,
                     &local_stats);

  Match_SearchWindow(points,
                     point_count,
                     pred,
                     local_stats.dx_mm,
                     local_stats.dy_mm,
                     local_stats.dtheta_mrad,
                     (int16_t)NAV_MATCH_XY_COARSE_STEP_MM,
                     (int16_t)NAV_MATCH_XY_FINE_STEP_MM,
                     (int16_t)NAV_MATCH_THETA_COARSE_STEP_MRAD,
                     (int16_t)NAV_MATCH_THETA_FINE_STEP_MRAD,
                     &local_stats);

  if ((local_stats.used_points >= (uint16_t)NAV_MATCH_MIN_USED_POINTS) &&
      (local_stats.best_score >= NAV_MATCH_MIN_SCORE) &&
      ((local_stats.best_score >= (local_stats.odom_score + NAV_MATCH_MIN_SCORE_GAIN)) ||
       ((local_stats.dx_mm == 0) && (local_stats.dy_mm == 0) && (local_stats.dtheta_mrad == 0))))
  {
    corrected->x_mm = pred->x_mm + local_stats.dx_mm;
    corrected->y_mm = pred->y_mm + local_stats.dy_mm;
    corrected->theta_mrad = pred->theta_mrad + local_stats.dtheta_mrad;
    local_stats.accepted = 1U;
  }

  if (stats != NULL)
  {
    *stats = local_stats;
  }

  return local_stats.accepted;
}
