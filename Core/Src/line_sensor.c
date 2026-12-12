#include "line_sensor.h"

HAL_StatusTypeDef LineSensor_Read(I2C_HandleTypeDef *i2c, uint8_t *raw) {
    return HAL_I2C_Mem_Read(
        i2c,
        0x12U << 1,
        0x30U,
        I2C_MEMADD_SIZE_8BIT,
        raw,
        1U,
        4U
    );
}