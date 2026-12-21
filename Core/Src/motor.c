/**
  ******************************************************************************
  * @file    motor.c
  * @brief   双电机驱动实现（TB6612 / L298N 通用逻辑）
  *
  * 通道分配：右侧 = TIM1_CH1，左侧 = TIM1_CH2
  * 真值表（以右侧为例）：
  *   IN1  IN2   状态
  *    1    0    正转（前进）
  *    0    1    反转
  *    0    0    滑行（自由停）
  *    1    1    刹车（短接电枢）
  *
  * 注意：左右电机减速箱镜像安装，同一组 IN1/IN2 电平下实际转向相反，
  *       因此两侧的「前进组合」在 motor.h 里分别定义，可独立调整。
  ******************************************************************************
  */

#include "motor.h"

/**
  * @brief  取 PWM 满量程（ARR + 1）
  */
static uint32_t Motor_Period(TIM_HandleTypeDef *timer)
{
    return (uint32_t)__HAL_TIM_GET_AUTORELOAD(timer) + 1U;
}

/**
  * @brief  百分比 → 比较值
  */
static uint16_t Motor_PctToCompare(TIM_HandleTypeDef *timer, uint8_t pct)
{
    if (pct > MOTOR_DUTY_MAX) {
        pct = MOTOR_DUTY_MAX;
    }
    return (uint16_t)((Motor_Period(timer) * (uint32_t)pct) / MOTOR_DUTY_MAX);
}

HAL_StatusTypeDef Motor_Start(TIM_HandleTypeDef *timer)
{
    HAL_StatusTypeDef st_right;
    HAL_StatusTypeDef st_left;

    if (timer == NULL) {
        return HAL_ERROR;
    }

    /* 1. 先把两路比较值设为 0，避免启动瞬间输出占空比 */
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, 0U);
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  0U);

    /* 2. 分别启动两路 PWM */
    st_right = HAL_TIM_PWM_Start(timer, MOTOR_CH_RIGHT);
    st_left  = HAL_TIM_PWM_Start(timer, MOTOR_CH_LEFT);

    /* 3. 任何一路失败：保持两路占空比为 0，返回错误 */
    if ((st_right != HAL_OK) || (st_left != HAL_OK)) {
        __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, 0U);
        __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  0U);
        return HAL_ERROR;
    }

    return HAL_OK;
}

void Motor_SetForwardDuty(TIM_HandleTypeDef *timer, uint8_t left_pct, uint8_t right_pct)
{
    if (timer == NULL) {
        return;
    }

    if (left_pct  > MOTOR_DUTY_MAX) {
        left_pct  = MOTOR_DUTY_MAX;
    }
    if (right_pct > MOTOR_DUTY_MAX) {
        right_pct = MOTOR_DUTY_MAX;
    }

    /* 1. 先把占空比归零，再切方向（避免切换瞬间出现两路同时导通的组合） */
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, 0U);
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  0U);

    /* 2. 设定前进方向 */
    HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, MOTOR_RIGHT_IN1_FWD);
    HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, MOTOR_RIGHT_IN2_FWD);

    HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port,  MOTOR_LEFT_IN1_Pin,  MOTOR_LEFT_IN1_FWD);
    HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port,  MOTOR_LEFT_IN2_Pin,  MOTOR_LEFT_IN2_FWD);

    /* 3. 写入占空比：左值 → CH2，右值 → CH1 */
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  Motor_PctToCompare(timer, left_pct));
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, Motor_PctToCompare(timer, right_pct));
}

void Motor_Stop(TIM_HandleTypeDef *timer)
{
    if (timer == NULL) {
        return;
    }

    /* 两路比较值归零 —— 电机失电滑行 */
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, 0U);
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  0U);
}

void Motor_SetDuty(TIM_HandleTypeDef *timer, int8_t left_pct, int8_t right_pct)
{
    uint8_t l_abs;
    uint8_t r_abs;

    if (timer == NULL) {
        return;
    }

    if(left_pct > 100) left_pct = 100;
    if(right_pct > 100) right_pct = 100;
    if(left_pct < -100) left_pct = -100;
    if(right_pct < -100) right_pct = -100;

    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, 0U);
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  0U);

    /* ===== 左侧 ===== */
    if (left_pct > 0) {
        l_abs = left_pct;
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, MOTOR_LEFT_IN1_FWD);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, MOTOR_LEFT_IN2_FWD);
    }
    else if (left_pct < 0) {
        l_abs = -left_pct;
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, MOTOR_LEFT_IN1_REV);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, MOTOR_LEFT_IN2_REV);
    }
    else {
        l_abs = 0;
        HAL_GPIO_WritePin(MOTOR_LEFT_IN1_GPIO_Port, MOTOR_LEFT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_LEFT_IN2_GPIO_Port, MOTOR_LEFT_IN2_Pin, GPIO_PIN_RESET);
    }

        /* ===== 右侧 ===== */
    if (right_pct > 0) {
        r_abs = right_pct;
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, MOTOR_RIGHT_IN1_FWD);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, MOTOR_RIGHT_IN2_FWD);
    }
    else if (right_pct < 0) {
        r_abs = -right_pct;
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, MOTOR_RIGHT_IN1_REV);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, MOTOR_RIGHT_IN2_REV);
    }
    else {
        r_abs = 0;
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_RIGHT_IN2_GPIO_Port, MOTOR_RIGHT_IN2_Pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_LEFT,  Motor_PctToCompare(timer, l_abs));
    __HAL_TIM_SET_COMPARE(timer, MOTOR_CH_RIGHT, Motor_PctToCompare(timer, r_abs));
}