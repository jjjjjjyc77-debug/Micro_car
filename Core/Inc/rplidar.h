/**
 * @file rplidar.h
 * @brief RPLidar S/C 系列 UART：SCAN 模式请求、起始应答与 5 字节测量点解析（DMA 接收）。
 */
#ifndef RPLIDAR_H
#define RPLIDAR_H

#include <stdint.h>
#include <stddef.h>

#define RPLIDAR_RX_DMA_BUF_SIZE 2048U

typedef struct
{
  uint16_t angle_q6;
  uint16_t distance_q2;
  uint8_t quality;
  uint8_t valid;
  uint8_t start_new_scan;
} rplidar_sample_t;

typedef struct
{
  uint32_t samples_total;
  uint32_t new_scan_count;
  uint32_t dma_errors;
  uint32_t uart_hal_errors;
  uint8_t descriptor_seen;
  uint8_t last_descriptor[5];
  rplidar_sample_t last;
} rplidar_stats_t;

extern volatile rplidar_stats_t g_rplidar_stats;
extern uint8_t g_rplidar_rx_dma_buf[RPLIDAR_RX_DMA_BUF_SIZE];

void RPLidar_FeedBytes(const uint8_t *data, size_t len);
void RPLidar_ParserReset(void);
void RPLidar_SendStop(void);
void RPLidar_SendReset(void);
void RPLidar_SendScan(void);
int RPLidar_InitAndStartScan(void);
int RPLidar_RestartScan(void);
void RPLidar_ClearStats(void);
void RPLidar_SampleToPhysical(const rplidar_sample_t *s, float *angle_deg, float *dist_mm);
/* 主循环中调用：完成 USART1 错误后的 DMA/SCAN 恢复（禁止在 UART 错误中断里调 HAL_UART_Abort，会死锁 SysTick） */
void RPLidar_Maintenance(void);

#endif /* RPLIDAR_H */
