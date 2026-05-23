/**
 * @file bluetooth.c
 * @brief HC-04 蓝牙模块（USART3）驱动。
 *        发送：字节流入环形缓冲，IT 模式分块送出（非阻塞）。
 *        接收：单字节 IT，组装 #...$ ASCII 速度指令。
 */
#include "bluetooth.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ===== 状态 ===== */
static UART_HandleTypeDef *s_bt_huart;

/* RX：ASCII 左右轮速度指令，v1/v2 单位均为 m/s */
static uint8_t  s_bt_rx_byte;
static char     s_bt_cmd_buffer[BT_CMD_BUFFER_SIZE];
static uint16_t s_bt_cmd_index;
static uint8_t  s_bt_in_frame;
static volatile uint8_t  s_bt_velocity_cmd_valid;
static volatile float    s_bt_target_left_velocity;
static volatile float    s_bt_target_right_velocity;
static volatile uint32_t s_bt_last_cmd_tick;

/* TX：环形缓冲 + IT 块发送 */
static uint8_t  s_bt_tx_ring[BT_TX_RING_BUFFER_SIZE];
static uint8_t  s_bt_tx_chunk[BT_TX_CHUNK_SIZE];
static volatile uint16_t s_bt_tx_head;
static volatile uint16_t s_bt_tx_tail;
static volatile uint8_t  s_bt_tx_active;
static uint32_t s_bt_tx_drop_count;

/* ===== 环形缓冲辅助 ===== */
static uint16_t BT_TxQueuedBytes(void)
{
  uint16_t head = s_bt_tx_head;
  uint16_t tail = s_bt_tx_tail;
  if (head >= tail) return (uint16_t)(head - tail);
  return (uint16_t)(BT_TX_RING_BUFFER_SIZE - tail + head);
}

static uint16_t BT_TxFreeBytes(void)
{
  return (uint16_t)((BT_TX_RING_BUFFER_SIZE - 1U) - BT_TxQueuedBytes());
}

/* ===== TX 启动一次块发送 ===== */
static void BT_KickTransmitIT(void)
{
  if ((s_bt_huart == NULL) || (s_bt_tx_active != 0U)) return;
  if (s_bt_huart->gState != HAL_UART_STATE_READY) return;

  uint16_t queued = BT_TxQueuedBytes();
  if (queued == 0U) return;

  uint16_t tx_len = (queued > BT_TX_CHUNK_SIZE) ? BT_TX_CHUNK_SIZE : queued;
  uint16_t temp_tail = s_bt_tx_tail;
  for (uint16_t i = 0U; i < tx_len; i++)
  {
    s_bt_tx_chunk[i] = s_bt_tx_ring[temp_tail];
    if (++temp_tail >= BT_TX_RING_BUFFER_SIZE) temp_tail = 0U;
  }

  if (HAL_UART_Transmit_IT(s_bt_huart, s_bt_tx_chunk, tx_len) == HAL_OK)
  {
    s_bt_tx_tail   = temp_tail;
    s_bt_tx_active = 1U;
  }
}

/* ===== RX 一次性单字节 IT ===== */
static void BT_StartReceiveIT(void)
{
  if (s_bt_huart != NULL)
  {
    (void)HAL_UART_Receive_IT(s_bt_huart, &s_bt_rx_byte, 1U);
  }
}

static void BT_ResetFrame(void)
{
  s_bt_cmd_index = 0U;
  s_bt_in_frame  = 0U;
  (void)memset(s_bt_cmd_buffer, 0, sizeof(s_bt_cmd_buffer));
}

/* ===== ASCII 左右轮速度指令解析  #v1=<left_mps>v2=<right_mps>$ ===== */
static bool BT_ParseVelocityCommand(const char *cmd_str, float *left_v, float *right_v)
{
  if ((cmd_str == NULL) || (left_v == NULL) || (right_v == NULL)) return false;

  const char *v1_pos = strstr(cmd_str, "v1=");
  const char *v2_pos = strstr(cmd_str, "v2=");
  if ((v1_pos == NULL) || (v2_pos == NULL) || (v2_pos <= v1_pos)) return false;

  char   temp[32];
  size_t len;

  v1_pos += 3;
  len = (size_t)(v2_pos - v1_pos);
  if ((len == 0U) || (len >= sizeof(temp))) return false;
  (void)memcpy(temp, v1_pos, len);
  temp[len] = '\0';
  *left_v = strtof(temp, NULL);

  v2_pos += 3;
  len = 0U;
  while ((v2_pos[len] != '\0') && (v2_pos[len] != '\r') &&
         (v2_pos[len] != '\n') && (v2_pos[len] != ' '))
  {
    len++;
    if (len >= (sizeof(temp) - 1U)) return false;
  }
  if (len == 0U) return false;
  (void)memcpy(temp, v2_pos, len);
  temp[len] = '\0';
  *right_v = strtof(temp, NULL);

  if ((*left_v < -BT_WHEEL_SPEED_LIMIT_MPS) || (*left_v > BT_WHEEL_SPEED_LIMIT_MPS) ||
      (*right_v < -BT_WHEEL_SPEED_LIMIT_MPS) || (*right_v > BT_WHEEL_SPEED_LIMIT_MPS)) return false;
  return true;
}

static void BT_ProcessStringCommand(const char *cmd_str)
{
#if (BT_MOTOR_CMD_ENABLE != 0U)
  float left_v;
  float right_v;
  if (BT_ParseVelocityCommand(cmd_str, &left_v, &right_v))
  {
    s_bt_target_left_velocity  = left_v;
    s_bt_target_right_velocity = right_v;
    s_bt_velocity_cmd_valid    = 1U;
    s_bt_last_cmd_tick         = HAL_GetTick();
  }
#else
  (void)cmd_str;
#endif
}

static void BT_ProcessReceivedByte(uint8_t data)
{
  if (data == (uint8_t)BT_PACKET_HEADER)
  {
    s_bt_in_frame  = 1U;
    s_bt_cmd_index = 0U;
    (void)memset(s_bt_cmd_buffer, 0, sizeof(s_bt_cmd_buffer));
    return;
  }
  if (s_bt_in_frame == 0U) return;
  if (data == (uint8_t)BT_PACKET_TAIL)
  {
    s_bt_cmd_buffer[s_bt_cmd_index] = '\0';
    BT_ProcessStringCommand(s_bt_cmd_buffer);
    BT_ResetFrame();
    return;
  }
  if (s_bt_cmd_index >= (BT_CMD_BUFFER_SIZE - 1U))
  {
    BT_ResetFrame();
    return;
  }
  s_bt_cmd_buffer[s_bt_cmd_index++] = (char)data;
}

/* ===== 切换 HC-04 与 MCU UART 到目标波特率（仅启动期调用） ===== */
static HAL_StatusTypeDef BT_SetModuleBaud(uint32_t baud)
{
  if (s_bt_huart == NULL) return HAL_ERROR;
  if ((s_bt_huart->gState != HAL_UART_STATE_READY) ||
      (s_bt_huart->RxState != HAL_UART_STATE_READY)) return HAL_BUSY;

  char    cmd[24];
  char    expect[32];
  uint8_t rxbuf[48] = {0};

  int ncmd = snprintf(cmd,    sizeof(cmd),    "AT+BAUD=%lu\r\n",     (unsigned long)baud);
  int nexp = snprintf(expect, sizeof(expect), "OK+BAUD=%lu,NONE",    (unsigned long)baud);
  if ((ncmd <= 0) || (nexp <= 0)) return HAL_ERROR;

  (void)HAL_UART_Transmit(s_bt_huart, (uint8_t *)cmd, (uint16_t)ncmd, 200U);

  uint16_t idx   = 0U;
  uint32_t start = HAL_GetTick();
  while (((HAL_GetTick() - start) < 200U) && (idx < (sizeof(rxbuf) - 1U)))
  {
    uint8_t ch;
    if (HAL_UART_Receive(s_bt_huart, &ch, 1U, 10U) == HAL_OK)
    {
      rxbuf[idx++] = ch;
      rxbuf[idx]   = 0U;
      if (strstr((char *)rxbuf, expect) != NULL) break;
    }
  }

  s_bt_huart->Init.BaudRate = baud;
  if (HAL_UART_DeInit(s_bt_huart) != HAL_OK) return HAL_ERROR;
  if (HAL_UART_Init(s_bt_huart)   != HAL_OK) return HAL_ERROR;
  return (strstr((char *)rxbuf, expect) != NULL) ? HAL_OK : HAL_TIMEOUT;
}

/* ===== 公开 API ===== */
void BT_Init(UART_HandleTypeDef *huart)
{
  s_bt_huart                 = huart;
  s_bt_target_left_velocity  = 0.0f;
  s_bt_target_right_velocity = 0.0f;
  s_bt_velocity_cmd_valid    = 0U;
  s_bt_last_cmd_tick         = 0U;
  s_bt_tx_head               = 0U;
  s_bt_tx_tail               = 0U;
  s_bt_tx_active             = 0U;
  s_bt_tx_drop_count         = 0U;
  BT_ResetFrame();
#if (BT_ENABLE_BAUD_SYNC != 0U)
  (void)BT_SetModuleBaud(BT_TARGET_BAUD);
#endif
  BT_StartReceiveIT();
}

void BT_Service(uint32_t now_tick)
{
  (void)now_tick;
  if (s_bt_huart == NULL) return;
  if (s_bt_huart->RxState == HAL_UART_STATE_READY) BT_StartReceiveIT();
  BT_KickTransmitIT();
}

void BT_PumpTx(void) { BT_KickTransmitIT(); }

bool BT_QueueBytes(const uint8_t *data, uint16_t len)
{
  if ((s_bt_huart == NULL) || (data == NULL)) return false;
  if (len == 0U) return true;
  if (len > BT_TxFreeBytes())
  {
    s_bt_tx_drop_count++;
    return false;
  }

  uint16_t head = s_bt_tx_head;
  for (uint16_t i = 0U; i < len; i++)
  {
    s_bt_tx_ring[head] = data[i];
    if (++head >= BT_TX_RING_BUFFER_SIZE) head = 0U;
  }
  s_bt_tx_head = head;
  BT_KickTransmitIT();
  return true;
}

uint16_t BT_TxBytesFree(void)        { return BT_TxFreeBytes(); }
uint32_t BT_GetDroppedTxCount(void)  { return s_bt_tx_drop_count; }

/* ---- HAL 回调 ---- */
void BT_HandleRxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((s_bt_huart == NULL) || (huart == NULL) ||
      (huart->Instance != s_bt_huart->Instance)) return;
  BT_ProcessReceivedByte(s_bt_rx_byte);
  BT_StartReceiveIT();
}

void BT_HandleTxCpltCallback(UART_HandleTypeDef *huart)
{
  if ((s_bt_huart == NULL) || (huart == NULL) ||
      (huart->Instance != s_bt_huart->Instance)) return;
  s_bt_tx_active = 0U;
  BT_KickTransmitIT();
}

void BT_HandleErrorCallback(UART_HandleTypeDef *huart)
{
  if ((s_bt_huart == NULL) || (huart == NULL) ||
      (huart->Instance != s_bt_huart->Instance)) return;
  s_bt_tx_active = 0U;
  __HAL_UART_CLEAR_OREFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_PEFLAG(huart);
  BT_StartReceiveIT();
  BT_KickTransmitIT();
}

/* ---- 速度指令查询 ---- */
bool BT_CommandIsActive(uint32_t now_tick)
{
#if (BT_MOTOR_CMD_ENABLE != 0U)
  (void)now_tick;

  if (s_bt_velocity_cmd_valid == 0U) return false;

  /* 最后一条合法 #v1=...v2=...$ 指令持续生效，直到下一条合法指令覆盖。 */
  return true;
#else
  (void)now_tick;
  return false;
#endif
}

float    BT_GetTargetLeftVelocity(void)    { return s_bt_target_left_velocity; }
float    BT_GetTargetRightVelocity(void)   { return s_bt_target_right_velocity; }
uint32_t BT_GetLastCommandTick(void)       { return s_bt_last_cmd_tick; }

void BT_ClearVelocityCmd(void)
{
  s_bt_velocity_cmd_valid    = 0U;
  s_bt_target_left_velocity  = 0.0f;
  s_bt_target_right_velocity = 0.0f;
}
