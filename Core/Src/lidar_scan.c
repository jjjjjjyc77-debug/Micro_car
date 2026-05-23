/**
 * @file lidar_scan.c
 * @brief RPLidar 样本聚合为固定角度整圈扫描。
 */
#include "lidar_scan.h"

#include "main.h"
#include <string.h>

static LidarScanPoint_t s_scan_work[LIDAR_SCAN_POINTS_PER_SCAN];
static LidarScanPoint_t s_scan_ready[LIDAR_SCAN_POINTS_PER_SCAN];
static LidarScanPoint_t s_scan_pending[LIDAR_SCAN_POINTS_PER_SCAN];
static volatile uint8_t s_scan_collecting;
static volatile uint8_t s_scan_ready_pending;
static volatile uint8_t s_scan_pending_valid;
static volatile uint8_t s_scan_output_active;

static uint32_t Q6ToMilli(uint16_t value_q6)
{
  return (((uint32_t)value_q6 * 1000U) + 32U) / 64U;
}

static uint32_t QuantizeAngleMilli(uint16_t angle_q6)
{
  uint32_t angle_milli = Q6ToMilli(angle_q6);
  uint32_t bin = (angle_milli + (LIDAR_SCAN_ANGLE_STEP_MILLI_DEG / 2U)) /
                 LIDAR_SCAN_ANGLE_STEP_MILLI_DEG;

  if (bin >= LIDAR_SCAN_POINTS_PER_SCAN)
  {
    bin = 0U;
  }

  return bin * LIDAR_SCAN_ANGLE_STEP_MILLI_DEG;
}

static void LidarScan_ReleaseReadyFrame(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  s_scan_output_active = 0U;
  s_scan_ready_pending = 0U;
  if (s_scan_pending_valid != 0U)
  {
    (void)memcpy(s_scan_ready, s_scan_pending, sizeof(s_scan_ready));
    s_scan_pending_valid = 0U;
    s_scan_ready_pending = 1U;
  }
  if (primask == 0U)
  {
    __enable_irq();
  }
}

void LidarScan_Reset(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  (void)memset(s_scan_work, 0, sizeof(s_scan_work));
  (void)memset(s_scan_ready, 0, sizeof(s_scan_ready));
  (void)memset(s_scan_pending, 0, sizeof(s_scan_pending));
  s_scan_collecting = 0U;
  s_scan_ready_pending = 0U;
  s_scan_pending_valid = 0U;
  s_scan_output_active = 0U;
  if (primask == 0U)
  {
    __enable_irq();
  }
}

void LidarScan_OnSampleDecoded(const rplidar_sample_t *sample)
{
  uint32_t bin;

  if (sample == NULL)
  {
    return;
  }

  if (sample->start_new_scan != 0U)
  {
    if (s_scan_collecting != 0U)
    {
      if ((s_scan_ready_pending == 0U) && (s_scan_output_active == 0U))
      {
        (void)memcpy(s_scan_ready, s_scan_work, sizeof(s_scan_ready));
        s_scan_ready_pending = 1U;
      }
      else
      {
        (void)memcpy(s_scan_pending, s_scan_work, sizeof(s_scan_pending));
        s_scan_pending_valid = 1U;
      }
    }

    (void)memset(s_scan_work, 0, sizeof(s_scan_work));
    s_scan_collecting = 1U;
  }

  if (s_scan_collecting == 0U)
  {
    return;
  }

  bin = QuantizeAngleMilli(sample->angle_q6) / LIDAR_SCAN_ANGLE_STEP_MILLI_DEG;
  if (bin >= LIDAR_SCAN_POINTS_PER_SCAN)
  {
    return;
  }

  s_scan_work[bin].present = 1U;
  s_scan_work[bin].start_new_scan = sample->start_new_scan;
  s_scan_work[bin].quality = sample->quality;
  s_scan_work[bin].valid = sample->valid;
  s_scan_work[bin].distance_q2 = sample->distance_q2;
}

uint8_t LidarScan_TryGetLatest(LidarScanFrame_t *frame, uint16_t scan_seq)
{
  if (frame == NULL)
  {
    return 0U;
  }

  if (s_scan_ready_pending == 0U)
  {
    return 0U;
  }

  s_scan_output_active = 1U;
  frame->scan_seq = scan_seq;
  frame->n_points = (uint16_t)LIDAR_SCAN_POINTS_PER_SCAN;
  (void)memcpy(frame->pts, s_scan_ready, sizeof(s_scan_ready));
  LidarScan_ReleaseReadyFrame();
  return 1U;
}

uint8_t LidarScan_FillBtPayload(BtpLidarScanPayload_t *payload, uint16_t scan_seq)
{
  if (payload == NULL)
  {
    return 0U;
  }

  if (s_scan_ready_pending == 0U)
  {
    return 0U;
  }

  s_scan_output_active = 1U;

  payload->scan_seq = scan_seq;
  payload->n_points = (uint16_t)BTP_LIDAR_N_POINTS;
  for (uint16_t i = 0U; i < (uint16_t)BTP_LIDAR_N_POINTS; i++)
  {
    payload->pts[i].angle_cdeg =
        (uint16_t)((uint32_t)i * (uint32_t)BTP_LIDAR_ANGLE_CDEG_STEP);
    if ((s_scan_ready[i].present != 0U) && (s_scan_ready[i].valid != 0U))
    {
      payload->pts[i].dist_mm = (uint16_t)(s_scan_ready[i].distance_q2 >> 2);
    }
    else
    {
      payload->pts[i].dist_mm = 0U;
    }
  }

  LidarScan_ReleaseReadyFrame();

  return 1U;
}

uint8_t LidarScan_GetCurrentCoveragePct(void)
{
  uint32_t map_valid = 0U;

  for (uint32_t i = 0U; i < LIDAR_SCAN_POINTS_PER_SCAN; i++)
  {
    if (s_scan_work[i].present != 0U)
    {
      map_valid++;
    }
  }

  return (uint8_t)((map_valid * 100U) / LIDAR_SCAN_POINTS_PER_SCAN);
}

uint8_t LidarScan_HasReadyFrame(void)
{
  return (s_scan_ready_pending != 0U) ? 1U : 0U;
}

void RPLidar_OnSampleDecoded(const rplidar_sample_t *sample)
{
  LidarScan_OnSampleDecoded(sample);
}
