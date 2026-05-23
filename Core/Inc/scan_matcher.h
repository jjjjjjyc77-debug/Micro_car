#ifndef SCAN_MATCHER_H
#define SCAN_MATCHER_H

#include "lidar_scan.h"
#include "slam.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
  int32_t best_score;
  int32_t odom_score;
  int16_t dx_mm;
  int16_t dy_mm;
  int16_t dtheta_mrad;
  uint16_t used_points;
  uint16_t occupied_cells;
  uint8_t accepted;
} ScanMatcherStats_t;

void ScanMatcher_Init(void);
uint8_t ScanMatcher_Match(const LidarScanFrame_t *scan,
                          const SlamPose_t *pred,
                          SlamPose_t *corrected,
                          ScanMatcherStats_t *stats);

#ifdef __cplusplus
}
#endif

#endif /* SCAN_MATCHER_H */
