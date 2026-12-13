#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H  

#include "main.h"

HAL_StatusTypeDef LineSensor_Read(I2C_HandleTypeDef *i2c, uint8_t *raw);
int16_t LineSensor_GetError(uint8_t line_raw, uint8_t *line_count);

#endif