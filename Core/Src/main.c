/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bluetooth.h"
#include "bt_proto.h"
#include "lidar_scan.h"
#include "motion.h"
#include "mpu6500.h"
#include "nav_config.h"
#include "nav_controller.h"
#include "odom.h"
#include "oled_ui.h"
#include "robot_status.h"
#include "rplidar.h"
#include "planner_astar.h"
#include "slam.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/* 按键运动驾驶被移除：四键现仅用于 OLED 翻页 / 故障清除（见 Buttons_Update） */
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_DMA_BUF_LEN            3U
#define ADC_FULL_SCALE             4095U
#define BUTTON_DEBOUNCE_MS         30U
#define DEBUG_PRINT_PERIOD_MS      200U
#define SWV_PRINT_BUF_LEN          96U
#define SWV_CHAR_RETRY_MAX         1024U
#define SWV_MPU_PORT               0U
#define LIDAR_BOOT_DELAY_MS        1500U
#define LIDAR_RETRY_PERIOD_MS      2000U
/* 与 Refer 1.0 一致：过长会频繁 STOP/重进 SCAN，转盘反复被打断、体感“电机不响” */
#define LIDAR_START_TIMEOUT_MS     3000U
#define LIDAR_DEBUG_START_TIMEOUT_MS 10000U
#define CONTROL_PERIOD_S           0.01f
/* 物理参数集中在 odom.h；下面这些是兼容老符号，已迁移到 ODOM_* */
#define BT_MAX_WHEEL_SPEED_MPS     0.60f
#define BT_BINARY_UPLINK_ENABLE    1U
#define BT_SEND_RAW_LIDAR_ENABLE   0U
#define BT_SPEED_TEXT_PERIOD_MS    20U
#define BATTERY_VOLTAGE_NOMINAL_V  12.0f
#define LIDAR_HZ_UPDATE_MS         1000U
#define ASTAR_DEMO_GOAL_X_MM       1000
#define ASTAR_DEMO_GOAL_Y_MM       1000
#define ASTAR_DEMO_BLOCK_UNKNOWN   0U
#define ASTAR_DEMO_MIN_MAP_UPDATES 3U
#define ASTAR_DEMO_MIN_MAP_COVERAGE_PCT 1U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;
DMA_HandleTypeDef hdma_i2c1_rx;
DMA_HandleTypeDef hdma_i2c2_rx;

TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart3;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
static uint32_t adc_dma_buf[ADC_DMA_BUF_LEN];
static uint32_t last_debug_tick;
static uint32_t lidar_last_samples_total;
static uint32_t lidar_last_activity_tick;
static uint32_t lidar_last_restart_tick;
static uint8_t lidar_started;
static uint8_t lidar_streaming;
static uint8_t mpu6500_ready;
/* OLED 翻页：按键边沿检测前一态 */
static uint8_t btn_forward_prev;
static uint8_t btn_backward_prev;
static uint8_t btn_left_prev;
static uint8_t btn_right_prev;
/* Lidar 频率统计 */
static uint32_t lidar_hz_last_tick;
static uint32_t lidar_hz_last_samples;
static float    lidar_hz_value;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM6_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM8_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Buttons_Update(void);
static int32_t FloatToMilli(float value);
static uint32_t MilliFracPart(int32_t milli_value);
static uint8_t DebuggerAttached(void);
static void SWV_WritePortString(uint32_t port, const char *str);
static void SWV_WriteString(const char *str);
#if (BT_BINARY_UPLINK_ENABLE != 0U)
#if (BT_SEND_RAW_LIDAR_ENABLE != 0U)
static void Lidar_SendBinaryFrame(void);
#endif
static void Pose_SendPeriodic(void);
static void MapChunk_SendPeriodic(void);
static void Path_SendPeriodic(void);
static void NavStatus_SendPeriodic(void);
#else
static void EncoderSpeed_SendTextFrame(void);
#endif
static void RPLidar_Service(void);
static void Debug_PrintPeriodic(void);
static void RobotStatus_Publish(uint32_t now);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  uint8_t stable_pressed;
  uint8_t last_sample;
  uint32_t last_change_tick;
} ButtonState_t;

typedef enum
{
  BTN_IDX_FORWARD = 0,
  BTN_IDX_LEFT,
  BTN_IDX_RIGHT,
  BTN_IDX_BACKWARD
} ButtonIndex_t;

static ButtonState_t buttons[] =
{
  {BTN_FORWARD_GPIO_Port, BTN_FORWARD_Pin, 0U, 0U, 0U},
  {BTN_LEFT_GPIO_Port, BTN_LEFT_Pin, 0U, 0U, 0U},
  {BTN_RIGHT_GPIO_Port, BTN_RIGHT_Pin, 0U, 0U, 0U},
  {BTN_BACKWARD_GPIO_Port, BTN_BACKWARD_Pin, 0U, 0U, 0U}
};

/* 老 OLED 代码（Oled_WriteCommand/.../Oled_DrawSpeedScreen/Oled_Init）已整体迁移到
 * Core/Src/oled.c 与 Core/Src/oled_ui.c。
 * 左右轮速度显示作为 OLED_PAGE_SPEED 保留为可切换页面（见 oled_ui.c::DrawPageSpeed）。
 * 老的 oled_buffer / oled_i2c_addr / oled_ready 等模块内静态变量也已删除。 */

static uint8_t DebuggerAttached(void)
{
  return ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) != 0U) ? 1U : 0U;
}

static void SWV_WritePortString(uint32_t port, const char *str)
{
  if (str == NULL)
  {
    return;
  }

  if (port >= 32U)
  {
    return;
  }

  if (((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0U) ||
      ((ITM->TCR & ITM_TCR_ITMENA_Msk) == 0U) ||
      ((ITM->TER & (1UL << port)) == 0U))
  {
    return;
  }

  while (*str != '\0')
  {
    uint32_t retry = SWV_CHAR_RETRY_MAX;

    while ((ITM->PORT[port].u32 == 0UL) && (retry > 0U))
    {
      retry--;
    }

    if (retry == 0U)
    {
      break;
    }

    ITM->PORT[port].u8 = (uint8_t)*str;
    str++;
  }
}

static void SWV_WriteString(const char *str)
{
  SWV_WritePortString(SWV_MPU_PORT, str);
}

#if (BT_BINARY_UPLINK_ENABLE != 0U)
#if (BT_SEND_RAW_LIDAR_ENABLE != 0U)
/* 雷达整圈一帧二进制发送：
 * 1) 把 lidar_scan_ready[] 编码成 BtpLidarScanPayload_t（角度、距离）。
 * 2) 立即释放 ready 缓冲（pending → ready），让 RPLidar IRQ 继续生产。
 * 3) 投递到 BT TX 环形缓冲；若缓冲不足，保留 payload，下次再投。 */
static void Lidar_SendBinaryFrame(void)
{
  static BtpLidarScanPayload_t s_lidar_payload;
  static uint16_t              s_lidar_scan_seq;
  static uint8_t               s_payload_ready;

  /* 若已有未发送 payload，直接重试 enqueue */
  if (s_payload_ready == 0U)
  {
    if (LidarScan_FillBtPayload(&s_lidar_payload, (uint16_t)(s_lidar_scan_seq + 1U)) == 0U)
    {
      return;
    }
    s_lidar_scan_seq++;
    s_payload_ready = 1U;
  }

  if (BtProto_SendLidarScan(&s_lidar_payload))
  {
    s_payload_ready = 0U;
  }
  /* else: TX 环形缓冲不足，保留 payload，下次主循环再试 */
}
#endif

/* 20Hz 上报当前位姿 (x_mm, y_mm, θ_mrad) */
static void Pose_SendPeriodic(void)
{
  static uint32_t s_last_pose_tx_ms;
  const uint32_t  POSE_TX_PERIOD_MS = 50U;

  uint32_t now = HAL_GetTick();
  if ((now - s_last_pose_tx_ms) < POSE_TX_PERIOD_MS)
  {
    return;
  }
  s_last_pose_tx_ms = now;

  SlamPose_t pose;

  Slam_GetPose(&pose);
  (void)BtProto_SendPose(pose.x_mm, pose.y_mm, pose.theta_mrad);
}

static void MapChunk_SendPeriodic(void)
{
  static uint32_t s_last_map_tx_ms;
  static uint16_t s_next_offset;
  BtpMapChunkPayload_t chunk;
  SlamMapInfo_t info;
  uint16_t cell_count;
  uint16_t chunk_count;
  uint16_t remaining;
  uint32_t now = HAL_GetTick();

  if ((now - s_last_map_tx_ms) < NAV_MAP_TX_PERIOD_MS)
  {
    return;
  }
  s_last_map_tx_ms = now;

  Slam_GetMapInfo(&info);
  cell_count = Slam_GetCellCount();
  chunk_count = (uint16_t)((cell_count + (NAV_MAP_CHUNK_SIZE - 1U)) / NAV_MAP_CHUNK_SIZE);
  if (s_next_offset >= cell_count)
  {
    s_next_offset = 0U;
  }

  remaining = (uint16_t)(cell_count - s_next_offset);
  (void)memset(&chunk, 0, sizeof(chunk));
  chunk.map_seq = info.map_seq;
  chunk.width = info.width;
  chunk.height = info.height;
  chunk.res_mm = info.res_mm;
  chunk.chunk_index = (uint16_t)(s_next_offset / NAV_MAP_CHUNK_SIZE);
  chunk.chunk_count = chunk_count;
  chunk.offset = s_next_offset;
  chunk.payload_len = (remaining > NAV_MAP_CHUNK_SIZE) ? (uint8_t)NAV_MAP_CHUNK_SIZE : (uint8_t)remaining;
  chunk.coverage_pct = info.coverage_pct;

  for (uint16_t i = 0U; i < chunk.payload_len; i++)
  {
    chunk.data[i] = Slam_GetMapCell((uint16_t)(s_next_offset + i));
  }

  if (BtProto_SendMapChunk(&chunk))
  {
    s_next_offset = (uint16_t)(s_next_offset + chunk.payload_len);
  }
}

static void Path_SendPeriodic(void)
{
  static uint32_t s_last_path_tx_ms;
  static uint16_t s_path_seq;
  BtpPathPayload_t payload;
  PlannerAstarWorldPath_t path;
  PlannerAstarStats_t stats;
  PlannerAstarStatus_t status;
  SlamPose_t pose;
  SlamMapInfo_t map;
  uint32_t now = HAL_GetTick();

  if ((now - s_last_path_tx_ms) < NAV_PATH_TX_PERIOD_MS)
  {
    return;
  }
  s_last_path_tx_ms = now;

  Slam_GetPose(&pose);
  Slam_GetMapInfo(&map);
  (void)memset(&payload, 0, sizeof(payload));
  (void)memset(&path, 0, sizeof(path));
  (void)memset(&stats, 0, sizeof(stats));

  payload.path_seq = ++s_path_seq;
  payload.status = (uint8_t)PLANNER_ASTAR_NO_PATH;
  payload.start_x_mm = pose.x_mm;
  payload.start_y_mm = pose.y_mm;
  payload.goal_x_mm = ASTAR_DEMO_GOAL_X_MM;
  payload.goal_y_mm = ASTAR_DEMO_GOAL_Y_MM;

  if ((map.update_count < ASTAR_DEMO_MIN_MAP_UPDATES) ||
      (map.coverage_pct < ASTAR_DEMO_MIN_MAP_COVERAGE_PCT))
  {
    (void)BtProto_SendPath(&payload);
    return;
  }

  status = PlannerAstar_PlanWorld(pose.x_mm,
                                  pose.y_mm,
                                  ASTAR_DEMO_GOAL_X_MM,
                                  ASTAR_DEMO_GOAL_Y_MM,
                                  ASTAR_DEMO_BLOCK_UNKNOWN,
                                  &path,
                                  &stats);

  payload.status = (uint8_t)status;
  payload.point_count = (path.count > NAV_ASTAR_MAX_PATH) ? (uint8_t)NAV_ASTAR_MAX_PATH : (uint8_t)path.count;
  payload.expanded_nodes = stats.expanded_nodes;
  payload.raw_nodes = stats.raw_nodes;
  payload.inflated_cells = stats.inflated_cells;
  payload.total_cost = stats.total_cost;
  payload.start_x_mm = pose.x_mm;
  payload.start_y_mm = pose.y_mm;
  payload.goal_x_mm = ASTAR_DEMO_GOAL_X_MM;
  payload.goal_y_mm = ASTAR_DEMO_GOAL_Y_MM;

  for (uint16_t i = 0U; i < payload.point_count; i++)
  {
    payload.points[i].x_mm = (int16_t)path.points[i].x_mm;
    payload.points[i].y_mm = (int16_t)path.points[i].y_mm;
  }

  (void)BtProto_SendPath(&payload);
}

static void NavStatus_SendPeriodic(void)
{
  static uint32_t s_last_nav_tx_ms;
  BtpNavStatusPayload_t payload;
  NavStatus_t nav;
  SlamPose_t pose;
  SlamMapInfo_t map;
  OdomState_t odom;
  uint32_t now = HAL_GetTick();

  if ((now - s_last_nav_tx_ms) < NAV_STATUS_TX_PERIOD_MS)
  {
    return;
  }
  s_last_nav_tx_ms = now;

  NavController_GetStatus(&nav);
  Slam_GetPose(&pose);
  Slam_GetMapInfo(&map);
  Odom_GetSnapshot(&odom);

  (void)memset(&payload, 0, sizeof(payload));
  payload.mode = (uint8_t)nav.mode;
  payload.sys_state = (uint8_t)nav.sys_state;
  payload.fault_code = (uint8_t)nav.fault_code;
  payload.fault_active = nav.fault_active;
  payload.pwm_enabled = nav.pwm_enabled;
  payload.map_pct = map.coverage_pct;
  payload.map_seq = map.map_seq;
  payload.x_mm = pose.x_mm;
  payload.y_mm = pose.y_mm;
  payload.theta_mrad = pose.theta_mrad;
  payload.v_mmps = (int32_t)lroundf(odom.v_mps * 1000.0f);
  payload.w_mradps = (int32_t)lroundf(odom.w_rps * 1000.0f);

  (void)BtProto_SendNavStatus(&payload);
}
#else
/* BT_BINARY_UPLINK_ENABLE=0 时，上行改为文本速度帧：
 * #v1=<left_mps>v2=<right_mps>$，数值为编码器测到的左右轮实际速度。 */
static void EncoderSpeed_SendTextFrame(void)
{
  static uint32_t s_last_speed_tx_ms;
  OdomState_t snap;
  char frame[48];
  int32_t left_milli;
  int32_t right_milli;
  int32_t left_abs;
  int32_t right_abs;
  int len;
  uint32_t now = HAL_GetTick();

  if ((now - s_last_speed_tx_ms) < BT_SPEED_TEXT_PERIOD_MS)
  {
    return;
  }
  s_last_speed_tx_ms = now;

  Odom_GetSnapshot(&snap);
  left_milli = FloatToMilli(snap.wheel_speed_left_mps);
  right_milli = FloatToMilli(snap.wheel_speed_right_mps);
  left_abs = (left_milli < 0) ? -left_milli : left_milli;
  right_abs = (right_milli < 0) ? -right_milli : right_milli;

  len = snprintf(frame,
                 sizeof(frame),
                 "#v1=%s%ld.%03luv2=%s%ld.%03lu$",
                 (left_milli < 0) ? "-" : "",
                 (long)(left_abs / 1000),
                 (unsigned long)(left_abs % 1000),
                 (right_milli < 0) ? "-" : "",
                 (long)(right_abs / 1000),
                 (unsigned long)(right_abs % 1000));
  if ((len > 0) && (len < (int)sizeof(frame)))
  {
    (void)BT_QueueBytes((const uint8_t *)frame, (uint16_t)len);
  }
}
#endif

static int32_t FloatToMilli(float value)
{
  if (value >= 0.0f)
  {
    return (int32_t)(value * 1000.0f + 0.5f);
  }

  return (int32_t)(value * 1000.0f - 0.5f);
}

static uint32_t MilliFracPart(int32_t milli_value)
{
  int32_t frac = milli_value % 1000;

  if (frac < 0)
  {
    frac = -frac;
  }

  return (uint32_t)frac;
}

/* 按键不再驱动运动，全部改为 OLED 翻页 / 故障清除（边沿触发）：
 *   Forward  → 下一页
 *   Backward → 上一页
 *   Right    → 跳回主页 (Home)
 *   Left     → 清除当前故障
 */
static void Buttons_Update(void)
{
  uint32_t now = HAL_GetTick();
  uint8_t  cur_fwd, cur_bwd, cur_left, cur_right;

  /* 1) 去抖：所有 4 个按键采样 + 稳定态判定 */
  for (uint32_t i = 0; i < (sizeof(buttons) / sizeof(buttons[0])); i++)
  {
    uint8_t sample = (HAL_GPIO_ReadPin(buttons[i].port, buttons[i].pin) == GPIO_PIN_RESET) ? 1U : 0U;

    if (sample != buttons[i].last_sample)
    {
      buttons[i].last_sample = sample;
      buttons[i].last_change_tick = now;
    }

    if ((now - buttons[i].last_change_tick) >= BUTTON_DEBOUNCE_MS)
    {
      buttons[i].stable_pressed = sample;
    }
  }

  cur_fwd   = buttons[BTN_IDX_FORWARD].stable_pressed;
  cur_bwd   = buttons[BTN_IDX_BACKWARD].stable_pressed;
  cur_left  = buttons[BTN_IDX_LEFT].stable_pressed;
  cur_right = buttons[BTN_IDX_RIGHT].stable_pressed;

  /* 2) 边沿触发（按下瞬间动一次，长按不重复）：
   *    单键独立，多键同按时仅响应最先按下的（由本顺序决定优先级）。 */
  if ((cur_fwd != 0U) && (btn_forward_prev == 0U))
  {
    OledUI_OnPageNext();
  }
  if ((cur_bwd != 0U) && (btn_backward_prev == 0U))
  {
    OledUI_OnPagePrev();
  }
  if ((cur_right != 0U) && (btn_right_prev == 0U))
  {
    OledUI_OnPageHome();
  }
  if ((cur_left != 0U) && (btn_left_prev == 0U))
  {
    OledUI_ClearFault();
    NavController_ClearFault();
  }

  btn_forward_prev  = cur_fwd;
  btn_backward_prev = cur_bwd;
  btn_left_prev     = cur_left;
  btn_right_prev    = cur_right;
}

/* 把当前系统/传感器状态打包成 robot_status_t，OledUI_Service 读它来画屏。
 * 这是“控制 ↔ 显示”解耦：本函数不画屏，画屏在 OledUI_Service。 */
static void RobotStatus_Publish(uint32_t now)
{
  robot_status_t st;
  robot_status_t prev;
  uint32_t raw0;
  uint32_t raw1;
  uint32_t raw2;
  const OdomState_t *od = Odom_Get();
  NavStatus_t nav;
  SlamPose_t slam_pose;
  SlamMapInfo_t map_info;
  float theta_deg;

  RobotStatus_GetSnapshot(&prev);
  NavController_GetStatus(&nav);
  Slam_GetPose(&slam_pose);
  Slam_GetMapInfo(&map_info);
  (void)memset(&st, 0, sizeof(st));

  /* sys_state / target / nav_mode 由导航状态机统一发布。 */
  st.sys_state = nav.sys_state;
  st.fault_active = nav.fault_active;
  st.fault_code = nav.fault_code;
  st.pwm_enabled = nav.pwm_enabled;
  (void)strncpy(st.target, nav.target, sizeof(st.target) - 1U);
  (void)strncpy(st.nav_mode, nav.mode_name, sizeof(st.nav_mode) - 1U);

  /* 电源（暂无 ADC 通道接电池电压，使用名义值 12V；后续可换 ADC） */
  st.battery_v = BATTERY_VOLTAGE_NOMINAL_V;

  /* 雷达健康度 */
  if (lidar_started != 0U)
  {
    if ((now - lidar_last_activity_tick) > OLED_UI_LIDAR_TIMEOUT_MS)
    {
      st.lidar = LIDAR_STATE_LOST;
      st.fault_active = 1U;
      st.fault_code = FAULT_F01_LIDAR_TIMEOUT;
      st.sys_state = SYS_STATE_FAULT;
    }
    else
    {
      st.lidar = LIDAR_STATE_OK;
    }
  }
  else
  {
    st.lidar = LIDAR_STATE_INIT;
  }

  /* 雷达频率（1Hz 统计） */
  if ((now - lidar_hz_last_tick) >= LIDAR_HZ_UPDATE_MS)
  {
    uint32_t delta = g_rplidar_stats.samples_total - lidar_hz_last_samples;
    uint32_t dt_ms = now - lidar_hz_last_tick;
    if (dt_ms > 0U)
    {
      lidar_hz_value = ((float)delta * 1000.0f) / (float)dt_ms;
    }
    lidar_hz_last_tick = now;
    lidar_hz_last_samples = g_rplidar_stats.samples_total;
  }
  st.lidar_hz = lidar_hz_value;

  /* 地图状态来自 STM32 端低分辨率占用栅格。 */
  st.map_pct = map_info.coverage_pct;
  st.frontier_count = 0U;
  st.astar_found = nav.astar_ok;
  st.dist_target_m = nav.dist_target_m;

  /* 位姿取 SLAM 输出；第一版 SLAM 用里程计预测位姿并更新地图。 */
  st.x_m = (float)slam_pose.x_mm / 1000.0f;
  st.y_m = (float)slam_pose.y_mm / 1000.0f;
  theta_deg = ((float)slam_pose.theta_mrad / 1000.0f) * 57.2957795f;
  if (theta_deg < 0.0f) theta_deg += 360.0f;
  st.theta_deg = theta_deg;
  st.v_mps = od->v_mps;
  st.wheel_speed_left_mps  = od->wheel_speed_left_mps;
  st.wheel_speed_right_mps = od->wheel_speed_right_mps;

  (void)strncpy(st.path_status,
                (st.lidar == LIDAR_STATE_OK) ? "OK" : "WAIT",
                sizeof(st.path_status) - 1U);

  st.enc_left  = od->enc_count_left;
  st.enc_right = od->enc_count_right;

  /* ADC 三路百分比 + 调参映射（电位器） */
  raw0 = adc_dma_buf[0] & 0x0FFFU;
  raw1 = adc_dma_buf[1] & 0x0FFFU;
  raw2 = adc_dma_buf[2] & 0x0FFFU;
  st.adc_pct[0] = (uint8_t)((raw0 * 100U) / ADC_FULL_SCALE);
  st.adc_pct[1] = (uint8_t)((raw1 * 100U) / ADC_FULL_SCALE);
  st.adc_pct[2] = (uint8_t)((raw2 * 100U) / ADC_FULL_SCALE);

  st.tune_kp   = 0.50f + ((float)raw0 / (float)ADC_FULL_SCALE) * 2.00f;
  st.tune_ki   = 0.01f + ((float)raw1 / (float)ADC_FULL_SCALE) * 0.20f;
  st.tune_vmax = 0.10f + ((float)raw2 / (float)ADC_FULL_SCALE) * 0.30f;

  /* 低电压告警（当前 battery_v 是常量，本分支暂不会触发；将来接 ADC 后生效） */
  if (st.battery_v < OLED_UI_LOW_BATTERY_V)
  {
    st.fault_active = 1U;
    st.fault_code = FAULT_F04_LOW_BATTERY;
    st.sys_state = SYS_STATE_FAULT;
  }

  /* OLED I2C 故障保持：一次设置后由 Left 键清除 */
  if ((prev.fault_active != 0U) && (prev.fault_code == FAULT_F06_OLED_I2C))
  {
    st.fault_active = 1U;
    st.fault_code = FAULT_F06_OLED_I2C;
    st.sys_state = SYS_STATE_FAULT;
  }

  RobotStatus_SetSnapshot(&st);
}

static void RPLidar_Service(void)
{
  uint32_t now = HAL_GetTick();
  uint32_t samples_now = g_rplidar_stats.samples_total;
  uint32_t start_timeout_ms = DebuggerAttached() ? LIDAR_DEBUG_START_TIMEOUT_MS : LIDAR_START_TIMEOUT_MS;

  if (samples_now != lidar_last_samples_total)
  {
    lidar_last_samples_total = samples_now;
    lidar_last_activity_tick = now;
    lidar_streaming = 1U;
  }

  if (lidar_started == 0U)
  {
    if (now < LIDAR_BOOT_DELAY_MS)
    {
      return;
    }

    if ((now - lidar_last_restart_tick) < LIDAR_RETRY_PERIOD_MS)
    {
      return;
    }

    if (RPLidar_InitAndStartScan() == 0)
    {
      lidar_started = 1U;
      lidar_streaming = 0U;
      lidar_last_activity_tick = now;
      lidar_last_samples_total = g_rplidar_stats.samples_total;
      printf("lidar start request sent\r\n");
    }
    else
    {
      printf("lidar start failed\r\n");
    }

    lidar_last_restart_tick = now;
    return;
  }

  if (lidar_streaming != 0U)
  {
    return;
  }

  if ((now - lidar_last_restart_tick) < start_timeout_ms)
  {
    return;
  }

  if (DebuggerAttached() != 0U)
  {
    printf("lidar wait longer in debug mode\r\n");
    lidar_last_restart_tick = now;
    return;
  }

  if (RPLidar_RestartScan() == 0)
  {
    printf("lidar retry: startup timeout\r\n");
    lidar_last_activity_tick = now;
    lidar_last_samples_total = g_rplidar_stats.samples_total;
    lidar_streaming = 0U;
  }
  else
  {
    printf("lidar retry failed: startup timeout\r\n");
    lidar_started = 0U;
    lidar_streaming = 0U;
  }

  lidar_last_restart_tick = now;
}

static void Debug_PrintPeriodic(void)
{
  const MPU6500_Data_t *mpu = MPU6500_GetData();
  uint32_t now = HAL_GetTick();
  char swv_buf[SWV_PRINT_BUF_LEN];
  int swv_len;
  int32_t enc_l_milli;
  int32_t enc_r_milli;
  int32_t odom_x_milli;
  int32_t odom_y_milli;
  int32_t odom_theta_milli;
  int32_t ax_milli;
  int32_t ay_milli;
  int32_t az_milli;
  int32_t gx_milli;
  int32_t gy_milli;
  int32_t gz_milli;

  if ((now - last_debug_tick) < DEBUG_PRINT_PERIOD_MS)
  {
    return;
  }

  last_debug_tick = now;
  if (mpu6500_ready != 0U)
  {
    printf("page=%u adc[R,F,L]=%lu,%lu,%lu accel=%d,%d,%d gyro=%d,%d,%d lidar=%lu bt_drop=%lu err=%lu\r\n",
           (unsigned int)OledUI_GetUserPage(),
           (unsigned long)(adc_dma_buf[0] & 0x0FFFU),
           (unsigned long)(adc_dma_buf[1] & 0x0FFFU),
           (unsigned long)(adc_dma_buf[2] & 0x0FFFU),
           mpu->accel_x_raw,
           mpu->accel_y_raw,
           mpu->accel_z_raw,
           mpu->gyro_x_raw,
           mpu->gyro_y_raw,
           mpu->gyro_z_raw,
           (unsigned long)g_rplidar_stats.samples_total,
           (unsigned long)BT_GetDroppedTxCount(),
           (unsigned long)mpu->error_count);

    ax_milli = FloatToMilli(mpu->accel_x_g);
    ay_milli = FloatToMilli(mpu->accel_y_g);
    az_milli = FloatToMilli(mpu->accel_z_g);
    gx_milli = FloatToMilli(mpu->gyro_x_dps);
    gy_milli = FloatToMilli(mpu->gyro_y_dps);
    gz_milli = FloatToMilli(mpu->gyro_z_dps);
  }
  else
  {
    printf("page=%u adc[R,F,L]=%lu,%lu,%lu accel=NA gyro=NA lidar=%lu bt_drop=%lu err=imu_off\r\n",
           (unsigned int)OledUI_GetUserPage(),
           (unsigned long)(adc_dma_buf[0] & 0x0FFFU),
           (unsigned long)(adc_dma_buf[1] & 0x0FFFU),
           (unsigned long)(adc_dma_buf[2] & 0x0FFFU),
           (unsigned long)g_rplidar_stats.samples_total,
           (unsigned long)BT_GetDroppedTxCount());

    ax_milli = 0;
    ay_milli = 0;
    az_milli = 0;
    gx_milli = 0;
    gy_milli = 0;
    gz_milli = 0;
  }
  const OdomState_t *odom_ptr = Odom_Get();
  enc_l_milli      = FloatToMilli(odom_ptr->wheel_speed_left_mps);
  enc_r_milli      = FloatToMilli(odom_ptr->wheel_speed_right_mps);
  odom_x_milli     = FloatToMilli(odom_ptr->x_m);
  odom_y_milli     = FloatToMilli(odom_ptr->y_m);
  odom_theta_milli = FloatToMilli(odom_ptr->theta_rad);

  swv_len = snprintf(swv_buf,
                     sizeof(swv_buf),
                     "AX=%ld.%03lu AY=%ld.%03lu AZ=%ld.%03lu GX=%ld.%03lu GY=%ld.%03lu GZ=%ld.%03lu\r\n",
                     (long)(ax_milli / 1000),
                     (unsigned long)MilliFracPart(ax_milli),
                     (long)(ay_milli / 1000),
                     (unsigned long)MilliFracPart(ay_milli),
                     (long)(az_milli / 1000),
                     (unsigned long)MilliFracPart(az_milli),
                     (long)(gx_milli / 1000),
                     (unsigned long)MilliFracPart(gx_milli),
                     (long)(gy_milli / 1000),
                     (unsigned long)MilliFracPart(gy_milli),
                     (long)(gz_milli / 1000),
                     (unsigned long)MilliFracPart(gz_milli));
  if (swv_len > 0)
  {
    SWV_WriteString(swv_buf);
  }

  {
    MotionDebug_t motion_dbg;
    Motion_GetDebugSnapshot(&motion_dbg);
    int32_t bt_l_milli = FloatToMilli(motion_dbg.target_left_mps);
    int32_t bt_r_milli = FloatToMilli(motion_dbg.target_right_mps);
    printf("bt_tgt[L,R]=%ld.%03lu,%ld.%03lu mot_pwm[L,R]=%ld,%ld enc cnt[L,R]=%ld,%ld v[L,R]=%ld.%03lu,%ld.%03lu odom=%ld.%03lu,%ld.%03lu,%ld.%03lu f=0x%02X\r\n",
           (long)(bt_l_milli / 1000),
           (unsigned long)MilliFracPart(bt_l_milli),
           (long)(bt_r_milli / 1000),
           (unsigned long)MilliFracPart(bt_r_milli),
           (long)motion_dbg.motor_left_cmd,
           (long)motion_dbg.motor_right_cmd,
           (long)odom_ptr->enc_count_left,
         (long)odom_ptr->enc_count_right,
         (long)(enc_l_milli / 1000),
         (unsigned long)MilliFracPart(enc_l_milli),
         (long)(enc_r_milli / 1000),
         (unsigned long)MilliFracPart(enc_r_milli),
         (long)(odom_x_milli / 1000),
         (unsigned long)MilliFracPart(odom_x_milli),
         (long)(odom_y_milli / 1000),
         (unsigned long)MilliFracPart(odom_y_milli),
         (long)(odom_theta_milli / 1000),
         (unsigned long)MilliFracPart(odom_theta_milli),
         (unsigned int)odom_ptr->flags);
  }
}

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  MPU6500_I2C_RxCpltCallback(hi2c);
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  MPU6500_I2C_ErrorCallback(hi2c);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  BT_HandleTxCpltCallback(huart);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    if (mpu6500_ready != 0U)
    {
      (void)MPU6500_StartGyroReadDMA();
    }
    /* 编码器 + 陀螺互补滤波；上一拍 DMA 已完成，本拍直接读到最新 gyro_z */
    Odom_Update(CONTROL_PERIOD_S);
    Motion_Update();
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_I2C2_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* 先以 9600 发 AT+BAUD，再切到 BT_TARGET_BAUD(921600) 与 stm6 一致 */
  BT_Init(&huart3);
  BT_ClearVelocityCmd();

  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }


  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }


  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }


  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }


  if (HAL_ADC_Start_DMA(&hadc1, adc_dma_buf, ADC_DMA_BUF_LEN) != HAL_OK)
  {
    Error_Handler();
  }


  if (MPU6500_Init(&hi2c2) != HAL_OK)
  {
    mpu6500_ready = 0U;

  }
  else
  {
    mpu6500_ready = 1U;

  }

  /* 里程计：编码器启动 + 静止 500ms 标定陀螺零偏 */
  Odom_Init(&htim4, &htim8);
  if (mpu6500_ready == 0U)
  {
    /* MPU 失败时退化为纯编码器里程计 */
    Odom_SetUseIMU(0U);
  }

  Motion_Init(&htim3);
  NavController_Init();

  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
  {
    Error_Handler();
  }

  if (mpu6500_ready != 0U)
  {
    Odom_CalibrateGyroBias(500U);
  }

  /* OLED 多页面仪表盘：oled.c 底层驱动 + oled_ui.c 状态机；
   * 模块自带 I2C 失联自愈与 F06 故障上报。 */
  OledUI_Init(&hi2c1);

  printf("FinalWork init done, MPU WHO_AM_I=0x%02X, odom flags=0x%02X\r\n",
         MPU6500_GetData()->who_am_i,
         (unsigned int)Odom_Get()->flags);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    RPLidar_Maintenance();
    BT_Service(HAL_GetTick());
    Buttons_Update();
    RPLidar_Service();
    NavController_Update(HAL_GetTick());
    BT_PumpTx();
#if (BT_BINARY_UPLINK_ENABLE != 0U)
    /* 上行二进制帧：SLAM 位姿、地图块和导航状态；原始雷达默认关闭以释放带宽。 */
#if (BT_SEND_RAW_LIDAR_ENABLE != 0U)
    Lidar_SendBinaryFrame();
#endif
    Pose_SendPeriodic();
    MapChunk_SendPeriodic();
    Path_SendPeriodic();
    NavStatus_SendPeriodic();
    BT_PumpTx();
#else
    /* PID 调试阶段：上行编码器实际速度文本，格式同 #v1=...v2=...$，单位 m/s。 */
    EncoderSpeed_SendTextFrame();
    BT_PumpTx();
#endif

    if (MPU6500_GetData()->data_ready)
    {
      MPU6500_ClearDataReady();
    }

    /* OLED 仪表盘：先快照系统状态，再非阻塞画屏（5Hz/10Hz/2.5Hz 动态周期） */
    {
      uint32_t now = HAL_GetTick();
      RobotStatus_Publish(now);
      OledUI_Service(now);
    }

    Debug_PrintPeriodic();
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 180;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 2;
  RCC_OscInitStruct.PLL.PLLR = 2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 3;
  hadc1.Init.DMAContinuousRequests = ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_15CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_1;
  sConfig.Rank = 2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure for the selected ADC regular channel its corresponding rank in the sequencer and its sample time.
  */
  sConfig.Channel = ADC_CHANNEL_4;
  sConfig.Rank = 3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 8;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8999;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 99;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim8, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 460800;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 9600;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream0_IRQn);
  /* DMA1_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
  /* DMA2_Stream0_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PC0 PC1 PC2 PC3 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* syscalls 里 _write 会调 weak __io_putchar；未实现时可能跳 0 导致 HardFault，主循环永远进不去 */
int __io_putchar(int ch)
{
  (void)ch;
  return ch;
}

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
//  if (uart2_ready != 0U)
//  {
////    Uart2_SendLine("Error_Handler hit");
//  }
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
