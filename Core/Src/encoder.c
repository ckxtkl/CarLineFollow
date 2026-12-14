/**
  ******************************************************************************
  * @file    encoder.c
  * @brief   编码器模块实现
  *
  * 已完成：右侧 TIM2 硬件编码器初始化
  * 读数函数：Encoder_GetRight / GetRightDelta / Reset
  ******************************************************************************
  */

#include "encoder.h"

/* TIM2 句柄（只在本文件用）*/
static TIM_HandleTypeDef s_htim2;

/* 内部状态 */
static int32_t s_last_cnt = 0;   /* 上次读到的计数（算增量用）*/

/* ============================================================
 * 已完成：初始化
 *
 * TIM2 编码器模式原理：
 *   编码器的 A/B 两相接到 TIM2_CH1(PA0) 和 TIM2_CH2(PA1)
 *   TIM2 内部硬件自动做「正交解码」：
 *     A/B 每变化一次，计数器 +1 或 -1（四倍频 = 一圈数更多，分辨率高）
 *     方向由 A/B 的相位先后自动判断，不需要软件介入
 *   所以读取时只要看 CNT 寄存器的值即可，CPU 零负担
 * ============================================================ */
void Encoder_Init(void)
{
    TIM_Encoder_InitTypeDef sConfig = {0};
    GPIO_InitTypeDef        gpio    = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    /* 1. GPIO：PA0 / PA1 配成输入（上拉，防止悬空抖动）*/
    gpio.Pin   = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* 2. 定时器基本参数 */
    s_htim2.Instance               = TIM2;
    s_htim2.Init.Prescaler         = 0U;                    /* 不分频 */
    s_htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim2.Init.Period            = 0xFFFFU;               /* 计数上限 */
    s_htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    /* 3. 编码器接口参数 */
    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;            /* TI1 + TI2 四倍频 */
    sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = 10U;                             /* 输入滤波，抗抖动 */
    sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = 10U;

    HAL_TIM_Encoder_Init(&s_htim2, &sConfig);

    /* 4. 启动编码器计数 */
    HAL_TIM_Encoder_Start(&s_htim2, TIM_CHANNEL_ALL);

    /* 5. 记录初始值 */
    s_last_cnt = 0;
    __HAL_TIM_SET_COUNTER(&s_htim2, 0U);
}


int32_t Encoder_GetRight(void)
{
     int16_t cnt;
     cnt = (int16_t)__HAL_TIM_GET_COUNTER(&s_htim2);
    return cnt;
}


int32_t Encoder_GetRightDelta(void)
{
   int32_t now = Encoder_GetRight();
   int32_t d = now - s_last_cnt;
   s_last_cnt = now;
   return d;
}

void Encoder_Reset(void)
{
   s_last_cnt = 0;
    __HAL_TIM_SET_COUNTER(&s_htim2, 0U);
}