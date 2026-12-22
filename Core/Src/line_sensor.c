#include "line_sensor.h"
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_def.h"
#define LINE_TIMEOUT_MS 10U

// 循迹传感器读取状态
typedef enum {
    LINE_IDLE,      // 空闲，允许发起读取
    LINE_BUSY,      // 正在进行 I2C 通信
    LINE_READY,     // 接收完成，等待主循环处理
    LINE_ERROR,     // 通信异常，等待处理
    LINE_ABORTING   // 正在终止通信
} LineSensorState;

// 读取状态，供主循环与中断回调共享
static volatile LineSensorState line_state = LINE_IDLE;

// 接收缓冲区，保存八路循迹传感器的原始数据
static uint8_t line_raw;

// 记录本次 I2C 读取的开始时间
static uint32_t line_start_tick = 0;

// 保存当前使用的 I2C 句柄指针
static I2C_HandleTypeDef *line_i2c;

/**
 * @brief  中断式读取八路循迹传感器数据
 * @param  i2c  I2C 句柄指针
 * @return 读取任务的启动状态
 */
HAL_StatusTypeDef LineSensor_StartRead(I2C_HandleTypeDef *i2c) {
    if(line_state != LINE_IDLE)
    return HAL_BUSY;

    line_i2c = i2c;

    line_start_tick = HAL_GetTick();
    line_state = LINE_BUSY;
    
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read_IT(
        i2c, 
        0x12U << 1, 
        0x30U, 
        I2C_MEMADD_SIZE_8BIT, 
        &line_raw, 
        1U
    );

    if(status != HAL_OK)
    line_state = LINE_IDLE;

    return status;
}

/**
 * @brief  I2C 寄存器读取完成回调函数
 * @param  hi2c  触发回调的 I2C 句柄指针
 * @note   由 HAL 库在中断中调用，接收数据已存入 line_raw，
 *         此处仅更新状态，通知主循环处理数据。
 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        if(line_state == LINE_BUSY)
        line_state = LINE_READY;
    }
}

/**
 * @brief  I2C 通信错误回调函数
 * @param  hi2c  触发回调的 I2C 句柄指针
 * @note   通信发生异常时更新状态，交由主循环处理
 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c){
    if(hi2c->Instance == I2C1){
        if(line_state == LINE_BUSY)
        line_state = LINE_ERROR;
    }
}

/**
 * @brief  获取循迹传感器的接收数据
 * @param  raw  用于接收原始数据的变量地址
 * @return HAL_OK    成功获取数据
 *         HAL_BUSY  暂无新数据
 *         HAL_ERROR 通信异常
 *         HAL_TIMEOUT 接收超时
 */
HAL_StatusTypeDef LineSensor_GetData(uint8_t *raw){
    switch (line_state) {
        case LINE_IDLE:
            return HAL_BUSY;
        case LINE_BUSY:

            if((HAL_GetTick() - line_start_tick) >= LINE_TIMEOUT_MS){

                // 保存 I2C1 事件中断和错误中断的使能状态
                uint32_t ev_enabled = NVIC_GetEnableIRQ(I2C1_EV_IRQn);
                uint32_t er_enabled = NVIC_GetEnableIRQ(I2C1_ER_IRQn);
                //中断保护(关闭中断)
                HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
                HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);

                // 临界区
                if(line_state == LINE_BUSY){
                    line_state = LINE_ABORTING;
                }

                // 恢复原来的中断使能状态
                if(ev_enabled)
                    HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);

                if(er_enabled)
                    HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);

                // 如果通信已经完成或发生错误，留给下次调用处理
                if(line_state != LINE_ABORTING)
                    return HAL_BUSY;

                // 尝试终止本次 I2C 通信
                HAL_StatusTypeDef status = HAL_I2C_Master_Abort_IT(line_i2c, 0x12U << 1);
                if(status == HAL_OK){
                    line_state = LINE_IDLE;
                    return HAL_TIMEOUT; //接收超时
                }
                // 终止通信失败，尝试重新初始化 I2C
                status = HAL_I2C_Init(line_i2c);
                if(status == HAL_OK){
                    line_state = LINE_IDLE;
                }
                else{
                    line_start_tick = HAL_GetTick();
                }
                return HAL_ERROR;
            }
            return HAL_BUSY;
        case LINE_ABORTING:
            // 等待一段时间后再次尝试初始化
            if((HAL_GetTick() - line_start_tick) < LINE_TIMEOUT_MS)
                return HAL_BUSY;

            // 尝试重新初始化 I2C
            if(HAL_I2C_Init(line_i2c) == HAL_OK){
                line_state = LINE_IDLE;
                return HAL_BUSY;
            }

            // 初始化失败，重新计时
            line_start_tick = HAL_GetTick();
            return HAL_ERROR;
        case LINE_READY:
            *raw = line_raw;
            line_state = LINE_IDLE;
            return HAL_OK;
        case LINE_ERROR:
            line_state = LINE_IDLE;
            return HAL_ERROR;
        default:
            line_state = LINE_IDLE;
            return HAL_ERROR;
    }
}

/**
 * @brief  计算黑线相对于传感器中心的位置偏差
 * @param  raw    八路传感器原始数据
 * @param  line_count  输出检测到黑线的传感器数量
 * @return 位置偏差，范围 -7 ~ 7
 * @note   丢线时也返回 0，需结合 line_count 判断
 */
int16_t LineSensor_GetError(uint8_t raw, uint8_t *line_count) {
    static const int16_t positions[8] = {-7, -5, -3, -1, 1, 3, 5, 7};	// 八路传感器的位置权重，中心为零

    uint8_t black = (uint8_t) ~ raw; 	// 黑线对应低电平，取反后用 1 表示黑线
    uint8_t count = 0;
    int16_t sum = 0;

    // 从最高位到最低位遍历八路传感器，累计位置权重
    for(int i = 0; i<8; i++) {
        if((black >> (7 - i) )& 1U){
            sum += positions[i]; 
            count++;
        }
    }

    // 将检测到黑线的路数传回调用者
    *line_count = count;

    // 未检测到黑线，避免除零
    if(count == 0) {
        return 0;
    }

    return (int16_t)(sum / count); // 计算并且返回黑线位置的平均偏差
}
