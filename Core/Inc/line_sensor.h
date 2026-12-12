#ifndef LINE_SENSOR_H
#define LINE_SENSOR_H  

#include "main.h"

HAL_StatusTypeDef LineSensor_Read(I2C_HandleTypeDef *i2c, uint8_t *raw);

#endif