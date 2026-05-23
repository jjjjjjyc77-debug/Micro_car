/**
 * @file bt_proto.h
 * @brief 蓝牙二进制帧协议（上行 MCU → 上位机）。
 *
 * 帧格式：
 *   ┌────┬────┬──────┬─────────┬──────────┬─────────┐
 *   │AA  │ 55 │ TYPE │ LEN(LE) │ PAYLOAD  │ CRC(LE) │
 *   │1B  │ 1B │ 1B   │  2B     │ LEN 字节 │  2B     │
 *   └────┴────┴──────┴─────────┴──────────┴─────────┘
 *   CRC-16/CCITT-FALSE (init=0xFFFF, poly=0x1021)，覆盖 TYPE+LEN+PAYLOAD
 *
 * 支持的类型：
 *   0x01 LidarScan : 500 点 (angle_cdeg, dist_mm) 一次发完
 *   0x02 Pose      : (x_mm, y_mm, theta_mrad)
 *   0x03 MapChunk  : 低分辨率占用栅格分块
 *   0x04 Path      : STM32 A* 规划结果
 *   0x05 NavStatus : 导航/建图状态摘要
 */
#ifndef BT_PROTO_H
#define BT_PROTO_H

#include "nav_config.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 同步字节 ---- */
#define BT_SYNC0                0xAAU
#define BT_SYNC1                0x55U

/* ---- 报文类型 ---- */
#define BTP_TYPE_LIDAR          0x01U
#define BTP_TYPE_POSE           0x02U
#define BTP_TYPE_MAP_CHUNK      0x03U
#define BTP_TYPE_PATH           0x04U
#define BTP_TYPE_NAV_STATUS     0x05U

/* ---- 雷达常量 ---- */
#define BTP_LIDAR_N_POINTS      500U
#define BTP_LIDAR_ANGLE_CDEG_STEP  72U   /* 每点 0.72° × 100 = 72 百分度 */

/* ---- 单个雷达点（4 字节） ---- */
typedef struct __attribute__((packed))
{
  uint16_t angle_cdeg;     /* 角度 × 100，单位百分度，范围 [0, 35928] */
  uint16_t dist_mm;        /* 距离 mm，0 = 无效/无返回 */
} BtpLidarPoint_t;

/* ---- LidarScan payload (2004 字节) ---- */
typedef struct __attribute__((packed))
{
  uint16_t        scan_seq;                 /* 帧序号，每帧递增 */
  uint16_t        n_points;                 /* 点数（固定 500） */
  BtpLidarPoint_t pts[BTP_LIDAR_N_POINTS];  /* 按角度递增顺序 */
} BtpLidarScanPayload_t;

/* ---- Pose payload (12 字节) ---- */
typedef struct __attribute__((packed))
{
  int32_t x_mm;            /* X (毫米) */
  int32_t y_mm;            /* Y (毫米) */
  int32_t theta_mrad;      /* θ × 1000 (毫弧度) */
} BtpPosePayload_t;

/* ---- MapChunk payload ---- */
typedef struct __attribute__((packed))
{
  uint16_t map_seq;
  uint8_t width;
  uint8_t height;
  uint16_t res_mm;
  uint16_t chunk_index;
  uint16_t chunk_count;
  uint16_t offset;
  uint8_t payload_len;
  uint8_t coverage_pct;
  uint8_t data[NAV_MAP_CHUNK_SIZE];   /* 0 unknown, 1 free, 2 occupied */
} BtpMapChunkPayload_t;

/* ---- Path payload ---- */
typedef struct __attribute__((packed))
{
  int16_t x_mm;
  int16_t y_mm;
} BtpPathPoint_t;

typedef struct __attribute__((packed))
{
  uint16_t path_seq;
  uint8_t status;
  uint8_t point_count;
  uint16_t expanded_nodes;
  uint16_t raw_nodes;
  uint16_t inflated_cells;
  uint16_t total_cost;
  int32_t start_x_mm;
  int32_t start_y_mm;
  int32_t goal_x_mm;
  int32_t goal_y_mm;
  BtpPathPoint_t points[NAV_ASTAR_MAX_PATH];
} BtpPathPayload_t;

/* ---- NavStatus payload ---- */
typedef struct __attribute__((packed))
{
  uint8_t mode;
  uint8_t sys_state;
  uint8_t fault_code;
  uint8_t fault_active;
  uint8_t pwm_enabled;
  uint8_t map_pct;
  uint16_t map_seq;
  int32_t x_mm;
  int32_t y_mm;
  int32_t theta_mrad;
  int32_t v_mmps;
  int32_t w_mradps;
} BtpNavStatusPayload_t;

/* ---- 帧总长辅助常量 ---- */
#define BTP_FRAME_OVERHEAD      7U          /* SYNC(2) + TYPE(1) + LEN(2) + CRC(2) */
#define BTP_LIDAR_FRAME_LEN     (BTP_FRAME_OVERHEAD + sizeof(BtpLidarScanPayload_t))
#define BTP_POSE_FRAME_LEN      (BTP_FRAME_OVERHEAD + sizeof(BtpPosePayload_t))
#define BTP_MAP_CHUNK_FRAME_LEN (BTP_FRAME_OVERHEAD + sizeof(BtpMapChunkPayload_t))
#define BTP_PATH_FRAME_LEN      (BTP_FRAME_OVERHEAD + sizeof(BtpPathPayload_t))
#define BTP_NAV_STATUS_FRAME_LEN (BTP_FRAME_OVERHEAD + sizeof(BtpNavStatusPayload_t))

/* ---- API ---- */

/** CRC-16/CCITT-FALSE：init=0xFFFF, poly=0x1021, 无反射、无 XOR-out */
uint16_t BtProto_Crc16(const uint8_t *data, uint16_t len);

/** 通用：把 payload 打成完整帧并 enqueue 到 BT TX 环形缓冲（非阻塞）。
 *  TX 缓冲不足 → 返回 false，调用方自行决定丢弃 / 重试 */
bool BtProto_SendFrame(uint8_t type, const void *payload, uint16_t len);

/** 便捷接口 */
bool BtProto_SendLidarScan(const BtpLidarScanPayload_t *scan);
bool BtProto_SendPose(int32_t x_mm, int32_t y_mm, int32_t theta_mrad);
bool BtProto_SendMapChunk(const BtpMapChunkPayload_t *chunk);
bool BtProto_SendPath(const BtpPathPayload_t *path);
bool BtProto_SendNavStatus(const BtpNavStatusPayload_t *status);

#ifdef __cplusplus
}
#endif

#endif /* BT_PROTO_H */
