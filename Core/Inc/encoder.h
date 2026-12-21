/**
  ******************************************************************************
  * @file    encoder.h
  * @brief   编码器模块
  *
  * 引脚（已实测确认）：
  *   右侧编码器：PA0 (A相) / PA1 (B相) → TIM2 硬件编码器模式，四倍频
  *   左侧编码器：PB8 (A相) / PB9 (B相) → EXTI 外部中断软件解码（二倍频）
  *
  * 计数方向：
  *   轮子正转（车前进方向）→ 计数增加
  *   轮子反转             → 计数减少
  *
  * 用法：
  *   Encoder_Init();                       // 初始化一次
  *   int32_t total = Encoder_GetRight();    // 累计脉冲
  *   int32_t delta = Encoder_GetRightDelta(); // 本周期新增脉冲（测速用）
  ******************************************************************************
  */

#ifndef __ENCODER_H__
#define __ENCODER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
  * @brief  初始化编码器（目前实现右侧 TIM2 硬件编码器）
  */
void Encoder_Init(void);

/**
  * @brief  读取右侧编码器累计计数
  * @retval 带符号的脉冲数（正 = 前进方向）
  */
/**
  * @brief  初始化左侧编码器（PB8 = EXTI 双边沿，PB9 = 普通输入）
  */
void Encoder_InitLeft(void);

/**
  * @brief  读取左侧编码器累计计数
  */
int32_t Encoder_GetLeft(void);

/**
  * @brief  读取左侧编码器增量（测速用）
  */
int32_t Encoder_GetLeftDelta(void);

int32_t Encoder_GetRight(void);

/**
  * @brief  读取右侧编码器自上次调用以来的增量（测速用）
  * @note   每次调用会更新内部「上次值」
  * @retval 增量脉冲数
  */
int32_t Encoder_GetRightDelta(void);

/**
  * @brief  清零右侧编码器累计值（软件基准归零，不重置硬件计数器）
  */
void Encoder_Reset(void);

#ifdef __cplusplus
}
#endif

#endif /* __ENCODER_H__ */
