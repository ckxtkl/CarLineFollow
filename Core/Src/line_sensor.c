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

int16_t LineSensor_GetError(uint8_t line_raw, uint8_t *line_count) {
    static const int16_t positions[8] = {-7, -5, -3, -1, 1, 3, 5, 7};

    uint8_t black = (uint8_t) ~ line_raw;
    uint8_t count = 0;
    int16_t sum = 0;

    for(int i = 0; i<8; i++) {
        if((black >> (7 - i) )& 1U){
            sum += positions[i];
            count++;
        }
    }

    *line_count = count;

    if(count == 0) {
        return 0;
    }

    return (int16_t)(sum / count);
}