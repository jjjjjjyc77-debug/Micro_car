#ifndef SLAM_H
#define SLAM_H

#include "lidar_scan.h"
#include "odom.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
  SLAM_CELL_UNKNOWN = 0U,
  SLAM_CELL_FREE    = 1U,
  SLAM_CELL_OCC     = 2U
} SlamCellState_t;

typedef struct
{
  int32_t x_mm;
  int32_t y_mm;
  int32_t theta_mrad;
  uint32_t ts_ms;
} SlamPose_t;

typedef struct
{
  uint16_t map_seq;
  uint8_t width;
  uint8_t height;
  uint16_t res_mm;
  uint8_t coverage_pct;
  uint32_t update_count;
} SlamMapInfo_t;

void Slam_Init(void);
uint8_t Slam_UpdateFromScan(const LidarScanFrame_t *scan, const OdomState_t *odom);
void Slam_GetPose(SlamPose_t *pose);
void Slam_GetMapInfo(SlamMapInfo_t *info);
uint8_t Slam_GetMapCell(uint16_t index);
uint16_t Slam_GetCellCount(void);

#ifdef __cplusplus
}
#endif

#endif /* SLAM_H */
