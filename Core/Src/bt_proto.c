/**
 * @file bt_proto.c
 * @brief 蓝牙二进制帧打包 + CRC16。发送走 bluetooth.c 的 TX 环形缓冲（非阻塞）。
 */
#include "bt_proto.h"
#include "bluetooth.h"
#include <string.h>

/* ---- CRC-16/CCITT-FALSE，软件位级实现 ----
 * 2KB 输入在 180MHz Cortex-M4 上 < 100µs，相对 22ms 的串口耗时可忽略。
 */
uint16_t BtProto_Crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  for (uint16_t i = 0; i < len; i++)
  {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8U; b++)
    {
      if (crc & 0x8000U) crc = (uint16_t)((crc << 1) ^ 0x1021U);
      else               crc = (uint16_t)(crc << 1);
    }
  }
  return crc;
}

/* ---- 单帧工作缓冲：足够装下最大的 LidarScan 帧 ---- */
#define BTP_FRAME_BUF_SIZE      2048U
static uint8_t s_frame_buf[BTP_FRAME_BUF_SIZE];

bool BtProto_SendFrame(uint8_t type, const void *payload, uint16_t len)
{
  if (len > (uint16_t)(BTP_FRAME_BUF_SIZE - BTP_FRAME_OVERHEAD)) return false;

  /* 装帧 */
  s_frame_buf[0] = BT_SYNC0;
  s_frame_buf[1] = BT_SYNC1;
  s_frame_buf[2] = type;
  s_frame_buf[3] = (uint8_t)(len & 0xFFU);
  s_frame_buf[4] = (uint8_t)(len >> 8);

  if ((len > 0U) && (payload != NULL))
  {
    (void)memcpy(&s_frame_buf[5], payload, len);
  }

  /* CRC 覆盖 TYPE + LEN + PAYLOAD */
  uint16_t crc = BtProto_Crc16(&s_frame_buf[2], (uint16_t)(3U + len));
  s_frame_buf[5U + len]      = (uint8_t)(crc & 0xFFU);
  s_frame_buf[5U + len + 1U] = (uint8_t)(crc >> 8);

  uint16_t total = (uint16_t)(BTP_FRAME_OVERHEAD + len);
  return BT_QueueBytes(s_frame_buf, total);
}

bool BtProto_SendLidarScan(const BtpLidarScanPayload_t *scan)
{
  if (scan == NULL) return false;
  return BtProto_SendFrame(BTP_TYPE_LIDAR, scan, (uint16_t)sizeof(BtpLidarScanPayload_t));
}

bool BtProto_SendPose(int32_t x_mm, int32_t y_mm, int32_t theta_mrad)
{
  BtpPosePayload_t p;
  p.x_mm       = x_mm;
  p.y_mm       = y_mm;
  p.theta_mrad = theta_mrad;
  return BtProto_SendFrame(BTP_TYPE_POSE, &p, (uint16_t)sizeof(p));
}

bool BtProto_SendMapChunk(const BtpMapChunkPayload_t *chunk)
{
  if (chunk == NULL) return false;
  return BtProto_SendFrame(BTP_TYPE_MAP_CHUNK, chunk, (uint16_t)sizeof(BtpMapChunkPayload_t));
}

bool BtProto_SendPath(const BtpPathPayload_t *path)
{
  if (path == NULL) return false;
  return BtProto_SendFrame(BTP_TYPE_PATH, path, (uint16_t)sizeof(BtpPathPayload_t));
}

bool BtProto_SendNavStatus(const BtpNavStatusPayload_t *status)
{
  if (status == NULL) return false;
  return BtProto_SendFrame(BTP_TYPE_NAV_STATUS, status, (uint16_t)sizeof(BtpNavStatusPayload_t));
}
