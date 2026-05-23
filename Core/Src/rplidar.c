/**
 * @file rplidar.c
 * @brief RPLidar SCAN 模式：STOP/RESET/SCAN 请求、起始应答与 5 字节测量样本解析。
 */
#include "rplidar.h"
#include "bluetooth.h"
#include "main.h"
#include <string.h>

extern UART_HandleTypeDef huart1;

uint8_t g_rplidar_rx_dma_buf[RPLIDAR_RX_DMA_BUF_SIZE];
volatile rplidar_stats_t g_rplidar_stats;

typedef enum
{
  RPL_WAIT_A5 = 0,
  RPL_WAIT_5A,
  RPL_READ_DESC,
  RPL_READ_SAMPLE
} rplidar_parse_state_t;

static rplidar_parse_state_t s_state;
static uint8_t s_desc_idx;
static uint8_t s_desc[5];
static uint8_t s_sample_idx;
static uint8_t s_sample[5];
static volatile uint8_t s_rplidar_err_pending;

#define RPL_SCAN_SAMPLE_LEN 5U

__weak void RPLidar_OnSampleDecoded(const rplidar_sample_t *sample)
{
  (void)sample;
}

void RPLidar_ClearStats(void)
{
  (void)memset((void *)&g_rplidar_stats, 0, sizeof(g_rplidar_stats));
}

/* 主循环 RPLidar_Maintenance 中排空 RX（与 Refer 1.0 行为一致：Init/Restart 仅用 HAL_UART_DMAStop + 直接 Transmit） */
static void Rplidar_UartDrainRxHardware(void)
{
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_RXNE) != RESET)
  {
    (void)READ_REG(huart1.Instance->DR);
  }
}

static uint8_t sample_packet_is_valid(const uint8_t s[5])
{
  uint8_t start_flag = (uint8_t)(s[0] & 1U);
  uint8_t inv_start_flag = (uint8_t)((s[0] >> 1) & 1U);
  uint8_t check_bit = (uint8_t)(s[1] & 1U);

  if (check_bit != 1U)
  {
    return 0U;
  }

  if (inv_start_flag == start_flag)
  {
    return 0U;
  }

  return 1U;
}

static void decode_and_store_sample(const uint8_t s[5])
{
  uint8_t b0 = s[0];
  uint8_t b1 = s[1];
  uint16_t angle_q6 = (uint16_t)(((uint16_t)s[2] << 7) | (b1 >> 1));
  uint16_t dist_q2 = (uint16_t)(((uint16_t)s[4] << 8) | (uint16_t)s[3]);

  g_rplidar_stats.samples_total++;
  if ((b0 & 1U) != 0U)
  {
    g_rplidar_stats.new_scan_count++;
  }

  g_rplidar_stats.last.quality = (uint8_t)(b0 >> 2);
  g_rplidar_stats.last.start_new_scan = (uint8_t)(b0 & 1U);
  g_rplidar_stats.last.valid = (dist_q2 != 0U) ? 1U : 0U;
  g_rplidar_stats.last.angle_q6 = angle_q6;
  g_rplidar_stats.last.distance_q2 = dist_q2;
  RPLidar_OnSampleDecoded((const rplidar_sample_t *)&g_rplidar_stats.last);
}

static void finish_descriptor(void)
{
  (void)memcpy((void *)g_rplidar_stats.last_descriptor, s_desc, 5U);
  g_rplidar_stats.descriptor_seen = 1U;
  s_state = RPL_READ_SAMPLE;
  s_sample_idx = 0U;
}

static void feed_byte(uint8_t b)
{
  switch (s_state)
  {
    case RPL_WAIT_A5:
      if (b == 0xA5U)
      {
        s_state = RPL_WAIT_5A;
      }
      break;

    case RPL_WAIT_5A:
      if (b == 0x5AU)
      {
        s_state = RPL_READ_DESC;
        s_desc_idx = 0U;
      }
      else if (b == 0xA5U)
      {
        s_state = RPL_WAIT_5A;
      }
      else
      {
        s_state = RPL_WAIT_A5;
      }
      break;

    case RPL_READ_DESC:
      s_desc[s_desc_idx++] = b;
      if (s_desc_idx >= 5U)
      {
        finish_descriptor();
      }
      break;

    case RPL_READ_SAMPLE:
      s_sample[s_sample_idx++] = b;
      if (s_sample_idx >= RPL_SCAN_SAMPLE_LEN)
      {
        if (sample_packet_is_valid(s_sample) != 0U)
        {
          decode_and_store_sample(s_sample);
          s_sample_idx = 0U;
        }
        else
        {
          (void)memmove(&s_sample[0], &s_sample[1], RPL_SCAN_SAMPLE_LEN - 1U);
          s_sample_idx = RPL_SCAN_SAMPLE_LEN - 1U;
        }
      }
      break;

    default:
      s_state = RPL_WAIT_A5;
      break;
  }
}

void RPLidar_FeedBytes(const uint8_t *data, size_t len)
{
  for (size_t i = 0; i < len; i++)
  {
    feed_byte(data[i]);
  }
}

void RPLidar_ParserReset(void)
{
  s_state = RPL_WAIT_A5;
  s_desc_idx = 0U;
  s_sample_idx = 0U;
  g_rplidar_stats.descriptor_seen = 0U;
}

void RPLidar_SendStop(void)
{
  uint8_t buf[2] = {0xA5U, 0x25U};
  (void)HAL_UART_Transmit(&huart1, buf, 2U, 100U);
}

void RPLidar_SendReset(void)
{
  uint8_t buf[2] = {0xA5U, 0x40U};
  (void)HAL_UART_Transmit(&huart1, buf, 2U, 100U);
}

void RPLidar_SendScan(void)
{
  uint8_t buf[2] = {0xA5U, 0x20U};
  (void)HAL_UART_Transmit(&huart1, buf, 2U, 100U);
}

int RPLidar_InitAndStartScan(void)
{
  (void)HAL_UART_DMAStop(&huart1);
  RPLidar_ClearStats();
  (void)memset(g_rplidar_rx_dma_buf, 0, sizeof(g_rplidar_rx_dma_buf));

  RPLidar_SendStop();
  HAL_Delay(50);
  RPLidar_SendReset();
  HAL_Delay(800);
  RPLidar_ParserReset();

  if (HAL_UART_Receive_DMA(&huart1, g_rplidar_rx_dma_buf, RPLIDAR_RX_DMA_BUF_SIZE) != HAL_OK)
  {
    return -1;
  }

  HAL_Delay(20);
  RPLidar_SendScan();
  return 0;
}

int RPLidar_RestartScan(void)
{
  (void)HAL_UART_DMAStop(&huart1);
  RPLidar_SendStop();
  HAL_Delay(50);
  RPLidar_ParserReset();

  if (HAL_UART_Receive_DMA(&huart1, g_rplidar_rx_dma_buf, RPLIDAR_RX_DMA_BUF_SIZE) != HAL_OK)
  {
    return -1;
  }

  HAL_Delay(20);
  RPLidar_SendScan();
  return 0;
}

void RPLidar_SampleToPhysical(const rplidar_sample_t *s, float *angle_deg, float *dist_mm)
{
  if (s == NULL || angle_deg == NULL || dist_mm == NULL)
  {
    return;
  }

  *angle_deg = (float)s->angle_q6 / 64.0f;
  *dist_mm = (float)s->distance_q2 / 4.0f;
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    RPLidar_FeedBytes(g_rplidar_rx_dma_buf, RPLIDAR_RX_DMA_BUF_SIZE / 2U);
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    RPLidar_FeedBytes(&g_rplidar_rx_dma_buf[RPLIDAR_RX_DMA_BUF_SIZE / 2U], RPLIDAR_RX_DMA_BUF_SIZE / 2U);
    return;
  }

  BT_HandleRxCpltCallback(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    BT_HandleErrorCallback(huart);
    return;
  }

  /* 禁止在此调用 HAL_UART_Abort / HAL_UART_DMAStop：内部 HAL_DMA_Abort 依赖 HAL_GetTick，
   * 而 USART1/DMA 中断优先级常高于 SysTick，会导致在 while(等待DMA关闭) 中永久死锁，
   * 进而卡死 TIM6（编码器）、主循环（OLED/蓝牙）。恢复放到 RPLidar_Maintenance()。 */
  g_rplidar_stats.dma_errors++;
  g_rplidar_stats.uart_hal_errors |= (uint32_t)HAL_UART_GetError(huart);
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);
  s_rplidar_err_pending = 1U;
}

void RPLidar_Maintenance(void)
{
  static uint32_t s_last_maint_ms;
  uint32_t now;

  if (s_rplidar_err_pending == 0U)
  {
    return;
  }

  /* 若每圈都进恢复（误报/噪声），DMAStop+SCAN 会把解析打回 A5 同步前，表现为蓝牙完全无雷达行 */
  now = HAL_GetTick();
  if (s_last_maint_ms != 0U)
  {
    if (((uint32_t)(now - s_last_maint_ms)) < 400U)
    {
      return;
    }
  }
  s_last_maint_ms = now;
  s_rplidar_err_pending = 0U;

  /* 与 Refer 1.0 错误恢复路径一致用 DMAStop（在 SysTick 有效的主循环中安全）；补发 SCAN 使测距流继续 */
  (void)HAL_UART_DMAStop(&huart1);
  Rplidar_UartDrainRxHardware();
  __HAL_UART_CLEAR_OREFLAG(&huart1);
  RPLidar_ParserReset();

  if (HAL_UART_Receive_DMA(&huart1, g_rplidar_rx_dma_buf, RPLIDAR_RX_DMA_BUF_SIZE) != HAL_OK)
  {
    g_rplidar_stats.dma_errors++;
    return;
  }

  RPLidar_SendScan();
}
