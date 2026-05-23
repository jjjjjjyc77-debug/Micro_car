#include "mpu6500.h"

#define MPU6500_ADDR        0x68U
#define MPU6500_WHO_AM_I    0x75U
#define MPU6500_PWR_MGMT_1  0x6BU
#define MPU6500_ACCEL_CONFIG 0x1CU
#define MPU6500_GYRO_CONFIG 0x1BU
#define MPU6500_ACCEL_XOUT_H 0x3BU
#define MPU6500_BURST_LEN   14U
#define MPU6500_ACCEL_SENS_2G 16384.0f
#define MPU6500_GYRO_SENS_250DPS 131.0f

static I2C_HandleTypeDef *s_hi2c;
static uint8_t s_rx_buf[MPU6500_BURST_LEN];
static MPU6500_Data_t s_data;

static HAL_StatusTypeDef MPU6500_WriteReg(uint8_t reg, uint8_t value)
{
  return HAL_I2C_Mem_Write(s_hi2c,
                           MPU6500_ADDR << 1,
                           reg,
                           I2C_MEMADD_SIZE_8BIT,
                           &value,
                           1,
                           HAL_MAX_DELAY);
}

static HAL_StatusTypeDef MPU6500_ReadReg(uint8_t reg, uint8_t *value)
{
  return HAL_I2C_Mem_Read(s_hi2c,
                          MPU6500_ADDR << 1,
                          reg,
                          I2C_MEMADD_SIZE_8BIT,
                          value,
                          1,
                          HAL_MAX_DELAY);
}

HAL_StatusTypeDef MPU6500_Init(I2C_HandleTypeDef *hi2c)
{
  HAL_StatusTypeDef status;

  if (hi2c == NULL)
  {
    return HAL_ERROR;
  }

  s_hi2c = hi2c;
  s_data = (MPU6500_Data_t){0};

  HAL_Delay(100);

  status = MPU6500_ReadReg(MPU6500_WHO_AM_I, &s_data.who_am_i);
  if (status != HAL_OK)
  {
    s_data.error_count++;
    return status;
  }

  status = MPU6500_WriteReg(MPU6500_PWR_MGMT_1, 0x00U);
  if (status != HAL_OK)
  {
    s_data.error_count++;
    return status;
  }

  HAL_Delay(10);

  status = MPU6500_WriteReg(MPU6500_ACCEL_CONFIG, 0x00U);
  if (status != HAL_OK)
  {
    s_data.error_count++;
    return status;
  }

  status = MPU6500_WriteReg(MPU6500_GYRO_CONFIG, 0x00U);
  if (status != HAL_OK)
  {
    s_data.error_count++;
  }

  return status;
}

HAL_StatusTypeDef MPU6500_StartGyroReadDMA(void)
{
  HAL_StatusTypeDef status;

  if (s_hi2c == NULL)
  {
    return HAL_ERROR;
  }

  if (s_data.dma_busy)
  {
    return HAL_BUSY;
  }

  s_data.dma_busy = 1U;
  status = HAL_I2C_Mem_Read_DMA(s_hi2c,
                                MPU6500_ADDR << 1,
                                MPU6500_ACCEL_XOUT_H,
                                I2C_MEMADD_SIZE_8BIT,
                                s_rx_buf,
                                sizeof(s_rx_buf));
  if (status != HAL_OK)
  {
    s_data.dma_busy = 0U;
    s_data.error_count++;
    s_data.last_error = s_hi2c->ErrorCode;
  }

  return status;
}

void MPU6500_I2C_RxCpltCallback(I2C_HandleTypeDef *hi2c)
{
  if (s_hi2c == NULL || hi2c->Instance != s_hi2c->Instance)
  {
    return;
  }

  s_data.accel_x_raw = (int16_t)((s_rx_buf[0] << 8) | s_rx_buf[1]);
  s_data.accel_y_raw = (int16_t)((s_rx_buf[2] << 8) | s_rx_buf[3]);
  s_data.accel_z_raw = (int16_t)((s_rx_buf[4] << 8) | s_rx_buf[5]);
  s_data.gyro_x_raw = (int16_t)((s_rx_buf[8] << 8) | s_rx_buf[9]);
  s_data.gyro_y_raw = (int16_t)((s_rx_buf[10] << 8) | s_rx_buf[11]);
  s_data.gyro_z_raw = (int16_t)((s_rx_buf[12] << 8) | s_rx_buf[13]);

  s_data.accel_x_g = s_data.accel_x_raw / MPU6500_ACCEL_SENS_2G;
  s_data.accel_y_g = s_data.accel_y_raw / MPU6500_ACCEL_SENS_2G;
  s_data.accel_z_g = s_data.accel_z_raw / MPU6500_ACCEL_SENS_2G;

  s_data.gyro_x_dps = s_data.gyro_x_raw / MPU6500_GYRO_SENS_250DPS;
  s_data.gyro_y_dps = s_data.gyro_y_raw / MPU6500_GYRO_SENS_250DPS;
  s_data.gyro_z_dps = s_data.gyro_z_raw / MPU6500_GYRO_SENS_250DPS;

  s_data.dma_busy = 0U;
  s_data.data_ready = 1U;
}

void MPU6500_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
  if (s_hi2c == NULL || hi2c->Instance != s_hi2c->Instance)
  {
    return;
  }

  s_data.dma_busy = 0U;
  s_data.error_count++;
  s_data.last_error = hi2c->ErrorCode;
}

const MPU6500_Data_t *MPU6500_GetData(void)
{
  return &s_data;
}

void MPU6500_ClearDataReady(void)
{
  s_data.data_ready = 0U;
}
