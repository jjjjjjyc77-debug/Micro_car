/**
 * @file bluetooth.h
 * @brief HC-04 蓝牙模块（USART3）驱动。
 *
 * 收：ASCII 命令 #v1=<left_mps>v2=<right_mps>$，分别表示左右轮目标速度，单位 m/s
 * 发：字节环形缓冲非阻塞发送，可承载雷达文本行或其他上行数据
 *     - 环形缓冲扩大到 4KB，可削峰一批雷达文本行
 *     - 单次 HAL_UART_Transmit_IT 块大小放大到 256 字节，降低重启 IT 的开销
 *     - 移除遗留的 BT_SendString / BT_QueueString ASCII 发送 API
 */
#ifndef BLUETOOTH_H
#define BLUETOOTH_H

#include "stm32f4xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#define BT_CMD_BUFFER_SIZE      64U
#define BT_PACKET_HEADER        '#'
#define BT_PACKET_TAIL          '$'
#define BT_WHEEL_SPEED_LIMIT_MPS 2.0f
/* 下行速度指令是否参与电机控制；0 = 仅遥测，电机由 NavController 全权驱动 */
#ifndef BT_MOTOR_CMD_ENABLE
#define BT_MOTOR_CMD_ENABLE         0U
#endif

/* 启动时把 HC-04 + MCU USART 都切换到高速波特率 */
#ifndef BT_TARGET_BAUD
#define BT_TARGET_BAUD          921600U
#endif
#define BT_UART_BAUD_DEFAULT    9600U
#define BT_ENABLE_BAUD_SYNC     1U

/* TX 环形缓冲：配合非阻塞分块发送，削峰雷达文本上行 */
#define BT_TX_RING_BUFFER_SIZE  4096U
#define BT_TX_CHUNK_SIZE        256U

void BT_Init(UART_HandleTypeDef *huart);
void BT_Service(uint32_t now_tick);
void BT_PumpTx(void);

/* ---- 字节发送（非阻塞，写入 TX 环形缓冲） ---- */
bool     BT_QueueBytes(const uint8_t *data, uint16_t len);
uint16_t BT_TxBytesFree(void);
uint32_t BT_GetDroppedTxCount(void);

/* ---- HAL 回调入口 ---- */
void BT_HandleRxCpltCallback(UART_HandleTypeDef *huart);
void BT_HandleTxCpltCallback(UART_HandleTypeDef *huart);
void BT_HandleErrorCallback(UART_HandleTypeDef *huart);

/* ---- 下行 ASCII 左右轮速度指令 ---- */
bool     BT_CommandIsActive(uint32_t now_tick);
float    BT_GetTargetLeftVelocity(void);
float    BT_GetTargetRightVelocity(void);
uint32_t BT_GetLastCommandTick(void);
void     BT_ClearVelocityCmd(void);

#endif /* BLUETOOTH_H */
