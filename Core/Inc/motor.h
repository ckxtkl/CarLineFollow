/**
  ******************************************************************************
  * @file    motor.h
  * @brief   双电机驱动模块（TB6612）
  *
  * 引脚与通道分配（按任务书约定，勿随意更改）：
  *
  *   右侧 CN1/CN2 ：PWM = TIM1_CH1 (PA8)
  *                   方向 = MOTOR_RIGHT_IN1 (PA10) / MOTOR_RIGHT_IN2 (PB0)
  *   左侧 CN3/CN4 ：PWM = TIM1_CH2 (PA9)
  *                   方向 = MOTOR_LEFT_IN1  (PB1)  / MOTOR_LEFT_IN2  (PB5)
  *
  * 方向脚宏来自 CubeMX 生成的 main.h。
  *
  * TIM1 ：PSC = 0，ARR = 399，时钟 8MHz → PWM 20kHz
  *        比较值满量程 = ARR + 1 = 400
  ******************************************************************************
  */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---------- PWM 通道（右 = CH1，左 = CH2）---------- */
#define MOTOR_CH_RIGHT              TIM_CHANNEL_1
#define MOTOR_CH_LEFT               TIM_CHANNEL_2

/* ---------- 前进方向组合 ----------
 * 实车验证后如果发现某一侧在「前进」时反转，
 * 只需把对应的 IN1/IN2 的 SET / RESET 对调，不用改接线。
 */
#define MOTOR_RIGHT_IN1_FWD         GPIO_PIN_SET
#define MOTOR_RIGHT_IN2_FWD         GPIO_PIN_RESET

#define MOTOR_LEFT_IN1_FWD          GPIO_PIN_RESET
#define MOTOR_LEFT_IN2_FWD          GPIO_PIN_SET

#define MOTOR_RIGHT_IN1_REV         GPIO_PIN_RESET
#define MOTOR_RIGHT_IN2_REV         GPIO_PIN_SET

#define MOTOR_LEFT_IN1_REV          GPIO_PIN_SET
#define MOTOR_LEFT_IN2_REV          GPIO_PIN_RESET
/* 占空比上限（百分比） */
#define MOTOR_DUTY_MAX              100U

/* ---------- 接口 ---------- */

/**
  * @brief  启动两路 PWM。
  *         先把两路比较值清零，再分别启动 CH1、CH2。
  *         任一路启动失败时保持两路占空比为 0，并返回错误。
  * @param  timer  TIM1 句柄
  * @retval HAL_OK 成功；HAL_ERROR 失败
  */
HAL_StatusTypeDef Motor_Start(TIM_HandleTypeDef *timer);

/**
  * @brief  设置两侧前进占空比。
  *         参数顺序固定为「左、右」。
  *         比较值 = (ARR + 1) × 百分比 ÷ 100。
  *         左值写入 CH2，右值写入 CH1。
  *         切方向前先把两路占空比归零。
  * @param  timer      TIM1 句柄
  * @param  left_pct   左侧占空比 0~100（超过 100 按 100 处理）
  * @param  right_pct  右侧占空比 0~100（超过 100 按 100 处理）
  */
void Motor_SetForwardDuty(TIM_HandleTypeDef *timer, uint8_t left_pct, uint8_t right_pct);

/**
  * @brief  停止：把两路比较值归零（电机断电滑行）。
  * @param  timer  TIM1 句柄
  */
void Motor_SetDuty(TIM_HandleTypeDef *timer, int8_t left_pct, int8_t right_pct);

void Motor_Stop(TIM_HandleTypeDef *timer);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
