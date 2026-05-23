#ifndef MPU6500_H
#define MPU6500_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

typedef struct
{
  uint8_t who_am_i;
  uint8_t data_ready;
  uint8_t dma_busy;
  uint32_t error_count;
  uint32_t last_error;
  int16_t accel_x_raw;
  int16_t accel_y_raw;
  int16_t accel_z_raw;
  int16_t gyro_x_raw;
  int16_t gyro_y_raw;
  int16_t gyro_z_raw;
  float accel_x_g;
  float accel_y_g;
  float accel_z_g;
  float gyro_x_dps;
  float gyro_y_dps;
  float gyro_z_dps;
} MPU6500_Data_t;

HAL_StatusTypeDef MPU6500_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef MPU6500_StartGyroReadDMA(void);
void MPU6500_I2C_RxCpltCallback(I2C_HandleTypeDef *hi2c);
void MPU6500_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);
const MPU6500_Data_t *MPU6500_GetData(void);
void MPU6500_ClearDataReady(void);

#endif /* MPU6500_H */
