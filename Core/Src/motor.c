/**
  ******************************************************************************
  * @file    motor.c
  * @brief   双电机驱动实现
  *
  * 输入速度范围 -100 ~ +100，内部映射到 PWM 计的 0 ~ MOTOR_PWM_MAX
  *
  * 真值表（以左电机为例）：
  *   IN1  IN2   状态
  *    1    0    正转
  *    0    1    反转
  *    0    0    滑行（自由停）
  *    1    1    刹车（短接电枢）
  ******************************************************************************
  */

#include "motor.h"

/* 内部：输出占空比 */
static void motor_set_duty(TIM_HandleTypeDef *htim, uint32_t ch, uint16_t duty)
{
    if (duty > MOTOR_PWM_MAX) {
        duty = MOTOR_PWM_MAX;
    }
    __HAL_TIM_SET_COMPARE(htim, ch, duty);
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(MOTOR_TIM, MOTOR_L_CHANNEL);
    HAL_TIM_PWM_Start(MOTOR_TIM, MOTOR_R_CHANNEL);
    Motor_Stop();
}

void Motor_Left(int16_t speed)
{
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0) {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
        speed = (int16_t)(-speed);
    } else {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
    }

    motor_set_duty(MOTOR_TIM, MOTOR_L_CHANNEL,
                   (uint16_t)((uint32_t)speed * MOTOR_PWM_MAX / 100));
}

void Motor_Right(int16_t speed)
{
    if (speed > 100)  speed = 100;
    if (speed < -100) speed = -100;

    if (speed > 0) {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
    } else if (speed < 0) {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);
        speed = (int16_t)(-speed);
    } else {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
    }

    motor_set_duty(MOTOR_TIM, MOTOR_R_CHANNEL,
                   (uint16_t)((uint32_t)speed * MOTOR_PWM_MAX / 100));
}

void Motor_Stop(void)
{
    Motor_Left(0);
    Motor_Right(0);
}

void Motor_Brake(void)
{
    HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);
    motor_set_duty(MOTOR_TIM, MOTOR_L_CHANNEL, MOTOR_PWM_MAX);
    motor_set_duty(MOTOR_TIM, MOTOR_R_CHANNEL, MOTOR_PWM_MAX);
}

/**
  * @brief  差速驱动
  * @param  speed  前进速度 -100 ~ +100
  * @param  turn   转向量   -100 ~ +100（正数右转，负数左转）
  */
void Car_Drive(int16_t speed, int16_t turn)
{
    int16_t l = (int16_t)(speed - turn);
    int16_t r = (int16_t)(speed + turn);

    if (l > 100)  l = 100;
    if (l < -100) l = -100;
    if (r > 100)  r = 100;
    if (r < -100) r = -100;

    Motor_Left(l);
    Motor_Right(r);
}

/**
  * @brief  原地转圈
  * @param  speed  正数右转，负数左转
  */
void Car_Spin(int16_t speed)
{
    Motor_Left(speed);
    Motor_Right((int16_t)(-speed));
}
