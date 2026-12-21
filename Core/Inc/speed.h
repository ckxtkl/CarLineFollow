/**
  ******************************************************************************
  * @file    speed.h
  * @brief   速度闭环模块（P / PI 控制）
  *
  * 单位约定：
  *   目标值 / 实际值都用「每 10ms 的脉冲数」，已归一化到四倍频：
  *     右侧：TIM2 硬件编码器直接读（4倍频）
  *     左侧：EXTI 二倍频 × 2 → 等价于四倍频
  *   例：40% 占空比时约 38 脉冲/10ms
  *
  * 用法：
  *   Speed_Init();
  *   Speed_SetTarget(38, 38);     // 设置左右目标
  *   // 每 10ms：
  *   Speed_Update();
  ******************************************************************************
  */

#ifndef __SPEED_H__
#define __SPEED_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
  * @brief  初始化速度环
  */
void Speed_Init(void);

/**
  * @brief  设置左右目标速度（单位：脉冲/10ms，四倍频归一）
  */
void Speed_SetTarget(int16_t left_target, int16_t right_target);

/**
  * @brief  速度环更新，建议每 10ms 调用一次
  */
void Speed_Update(void);

/**
  * @brief  读取最近一次测得的左右速度（脉冲/10ms）
  */
int16_t Speed_GetLeft(void);
int16_t Speed_GetRight(void);

/**
  * @brief  读取最近一次输出的左右占空比（调试用）
  */
int16_t Speed_GetLeftDuty(void);
int16_t Speed_GetRightDuty(void);

#ifdef __cplusplus
}
#endif

#endif /* __SPEED_H__ */
