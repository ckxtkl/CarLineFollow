/**
  ******************************************************************************
  * @file    motor.h
  * @brief   双电机驱动（L298N / TB6612 通用）
  *
  * 引脚分配（与 CarLineFollow.ioc 一致）：
  *   左电机  IN1 = PB1    IN2 = PB5    PWM = TIM1_CH1 (PA8)
  *   右电机  IN1 = PA10   IN2 = PB0    PWM = TIM1_CH2 (PA9)
  *
  * PWM：TIM1，PSC = 0，ARR = 399，时钟 8MHz → 20kHz
  ******************************************************************************
  */

#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---------- CubeMX 句柄（定义在 main.c，这里声明 extern） ---------- */
extern TIM_HandleTypeDef htim1;

/* ---------- 引脚定义 ---------- */
#define MOTOR_L_IN1_PORT   GPIOB
#define MOTOR_L_IN1_PIN    GPIO_PIN_1

#define MOTOR_L_IN2_PORT   GPIOB
#define MOTOR_L_IN2_PIN    GPIO_PIN_5

#define MOTOR_R_IN1_PORT   GPIOA
#define MOTOR_R_IN1_PIN    GPIO_PIN_10

#define MOTOR_R_IN2_PORT   GPIOB
#define MOTOR_R_IN2_PIN    GPIO_PIN_0

/* PWM 定时器与通道 */
#define MOTOR_TIM          (&htim1)
#define MOTOR_L_CHANNEL    TIM_CHANNEL_1
#define MOTOR_R_CHANNEL    TIM_CHANNEL_2

/* ARR + 1，即 PWM 满量程 */
#define MOTOR_PWM_MAX      400

/* ---------- 接口 ---------- */
void Motor_Init(void);                    /* 启动 PWM，初始化到停止 */
void Motor_Left(int16_t speed);           /* -100 ~ +100 */
void Motor_Right(int16_t speed);          /* -100 ~ +100 */
void Motor_Stop(void);                    /* 两轮刹车 */
void Motor_Brake(void);                   /* 短接刹车（比 Stop 更快停） */
void Car_Drive(int16_t speed, int16_t turn);  /* speed: 前进量, turn: 转向量 */
void Car_Spin(int16_t speed);             /* 原地转圈，speed 正右负左 */

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H__ */
