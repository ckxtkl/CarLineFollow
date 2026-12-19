#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H  

#include "main.h"

HAL_StatusTypeDef LineSensor_StartRead(I2C_HandleTypeDef *i2c);
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef LineSensor_GetData(uint8_t *raw);
int16_t LineSensor_GetError(uint8_t raw, uint8_t *line_count);

#endif