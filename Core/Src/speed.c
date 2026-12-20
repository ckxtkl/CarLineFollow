/**
  ******************************************************************************
  * @file    speed.c
  * @brief   速度闭环模块实现（先做 P，再加 I）
  ******************************************************************************
  */

#include "speed.h"
#include "encoder.h"
#include "motor.h"

extern TIM_HandleTypeDef htim1;   /* 定义在 main.c */

/* ---------- 可调参数 ---------- */
#define SPEED_FF_NUM    102     /* 前馈系数（%）：占空比 ≈ 目标 × 1.02 （实测 34% ↔ 33.5 脉冲/10ms）*/
#define SPEED_KP        1       /* P 增益（误差每 1 脉冲/10ms 补多少占空比）*/
#define SPEED_KI_DIV    64      /* 积分项除数（越大 I 越弱）*/
#define SPEED_SUM_MAX   1000    /* 积分项限幅（加 I 之后用）*/

/* ---------- 内部状态 ---------- */
static int16_t s_target_l = 0;
static int16_t s_target_r = 0;

static int16_t s_meas_l   = 0;
static int16_t s_meas_r   = 0;

static int16_t s_duty_l   = 0;
static int16_t s_duty_r   = 0;

static int16_t s_sum_l    = 0;   /* 积分累加（下一步加 I 才用）*/
static int16_t s_sum_r    = 0;

void Speed_Init(void)
{
    s_target_l = 0;
    s_target_r = 0;
    s_meas_l   = 0;
    s_meas_r   = 0;
    s_duty_l   = 0;
    s_duty_r   = 0;
    s_sum_l    = 0;
    s_sum_r    = 0;
}

void Speed_SetTarget(int16_t left_target, int16_t right_target)
{
    s_target_l = left_target;
    s_target_r = right_target;
}

int16_t Speed_GetLeft(void)  { return s_meas_l; }
int16_t Speed_GetRight(void) { return s_meas_r; }
int16_t Speed_GetLeftDuty(void)  { return s_duty_l; }
int16_t Speed_GetRightDuty(void) { return s_duty_r; }

void Speed_Update(void)
{
    int16_t dl;
    int16_t dr;
    int16_t el;
    int16_t er;
    int16_t ff_l;
    int16_t ff_r;

    /* 1. 测速：左 ×2 归一化到四倍频 */
    dl = (int16_t)(Encoder_GetLeftDelta() * 2);
    dr = (int16_t)Encoder_GetRightDelta();

    s_meas_l = dl;
    s_meas_r = dr;

    /* 2. 前馈：和目标成正比（目标 0 → 前馈 0，车才能停住） */
    ff_l = (int16_t)(((int32_t)s_target_l * SPEED_FF_NUM) / 100);
    ff_r = (int16_t)(((int32_t)s_target_r * SPEED_FF_NUM) / 100);

    /* 3. 两侧目标都为 0 → 直接停，清积分 */
    if ((s_target_l == 0) && (s_target_r == 0))
    {
        s_sum_l  = 0;
        s_sum_r  = 0;
        s_duty_l = 0;
        s_duty_r = 0;
        Motor_Stop(&htim1);
        return;
    }

    /* 4. 误差 = 目标 - 实际 */
    el = (int16_t)(s_target_l - dl);
    er = (int16_t)(s_target_r - dr);

    /* 5. 积分累加（带抗饱和限幅）*/
    s_sum_l = (int16_t)(s_sum_l + el);
    if (s_sum_l >  SPEED_SUM_MAX) s_sum_l =  SPEED_SUM_MAX;
    if (s_sum_l < -SPEED_SUM_MAX) s_sum_l = -SPEED_SUM_MAX;
    s_sum_r = (int16_t)(s_sum_r + er);
    if (s_sum_r >  SPEED_SUM_MAX) s_sum_r =  SPEED_SUM_MAX;
    if (s_sum_r < -SPEED_SUM_MAX) s_sum_r = -SPEED_SUM_MAX;

    /* 6. 前馈 + P + I */
    s_duty_l = (int16_t)(ff_l + SPEED_KP * el + s_sum_l / SPEED_KI_DIV);
    s_duty_r = (int16_t)(ff_r + SPEED_KP * er + s_sum_r / SPEED_KI_DIV);

    /* 7. 限幅到 ±100 */
    if (s_duty_l >  100) s_duty_l =  100;
    if (s_duty_l < -100) s_duty_l = -100;
    if (s_duty_r >  100) s_duty_r =  100;
    if (s_duty_r < -100) s_duty_r = -100;

    /* 8. 输出到电机 */
    Motor_SetDuty(&htim1, (int8_t)s_duty_l, (int8_t)s_duty_r);
}
