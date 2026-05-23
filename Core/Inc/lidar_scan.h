/**
 * @file lidar_scan.h
 * @brief RPLidar 整圈扫描缓存与快照接口。
 */
#ifndef LIDAR_SCAN_H
#define LIDAR_SCAN_H

#include "bt_proto.h"
#include "rplidar.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LIDAR_SCAN_POINTS_PER_SCAN      500U
#define LIDAR_SCAN_ANGLE_STEP_MILLI_DEG 720U

typedef struct
{
  uint8_t present;
  uint8_t start_new_scan;
  uint8_t quality;
  uint8_t valid;
  uint16_t distance_q2;
} LidarScanPoint_t;

typedef struct
{
  uint16_t scan_seq;
  uint16_t n_points;
  LidarScanPoint_t pts[LIDAR_SCAN_POINTS_PER_SCAN];
} LidarScanFrame_t;

void LidarScan_Reset(void);
void LidarScan_OnSampleDecoded(const rplidar_sample_t *sample);
uint8_t LidarScan_TryGetLatest(LidarScanFrame_t *frame, uint16_t scan_seq);
uint8_t LidarScan_FillBtPayload(BtpLidarScanPayload_t *payload, uint16_t scan_seq);
uint8_t LidarScan_GetCurrentCoveragePct(void);
uint8_t LidarScan_HasReadyFrame(void);

#ifdef __cplusplus
}
#endif

#endif /* LIDAR_SCAN_H */
