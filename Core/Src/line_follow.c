/**
  ******************************************************************************
  * @file    line_follow.c
  * @brief   循迹控制模块实现
  ******************************************************************************
  */

#include "line_follow.h"
#include "line_sensor.h"
#include "motor.h"
#include "speed.h"

/* ---------- 模块内部状态 ---------- */
static I2C_HandleTypeDef *s_i2c = NULL;
static TIM_HandleTypeDef *s_tim = NULL;

static LineFollow_Config_t s_cfg;

static LineFollow_State_t s_state   = LINE_FOLLOW_STOPPED;
static uint16_t           s_lost_ms = 0U;   /* 连续丢线累计时长 */
static int8_t             s_last_err = 0;   /* 上一次偏差（丢线时用）*/
static int8_t             s_pd_last  = 0;   /* 微分用：上上次偏差 */

/* 最近一次读数（供外部查询/调试）*/
static volatile uint8_t s_raw   = 0xFFU;
static volatile int8_t  s_err   = 0;
static volatile uint8_t s_black = 0U;

/* ---------- 内部：默认参数 ---------- */
static void config_default(LineFollow_Config_t *c)
{
    c->base_speed   = LINE_FOLLOW_DEF_BASE_SPEED;
    c->turn_max     = LINE_FOLLOW_DEF_TURN_MAX;
    c->min_run      = LINE_FOLLOW_DEF_MIN_RUN;
    c->kd_gain      = LINE_FOLLOW_DEF_KD_GAIN;
    c->search_speed = LINE_FOLLOW_DEF_SEARCH_SPEED;
    c->lost_ms      = LINE_FOLLOW_DEF_LOST_MS;
}

/* ---------- 内部：输出左右占空比（含上下限保护）---------- */
static void drive(int16_t left, int16_t right)
{
    if (s_tim == NULL)
    {
        return;
    }
    Speed_SetTarget((int16_t)left, (int16_t)right);
    Speed_Update();
}

/* ---------- 内部：丢线搜索 ---------- */
static void enter_search(void)
{
    int16_t inner = -(int16_t)(s_cfg.search_speed / 2);   /* 反转 */
    int16_t outer = s_cfg.search_speed;

    if (s_last_err < 0)
    {
        /* 线原本在左侧 → 原地左转：左轮慢、右轮快 */
        drive(inner, outer);
    }
    else
    {
        /* 线原本在右侧 → 原地右转：左轮快、右轮慢 */
        drive(outer, inner);
    }
}

/* ============================================================
 * 接口实现
 * ============================================================ */

void LineFollow_Init(I2C_HandleTypeDef *i2c, TIM_HandleTypeDef *tim)
{
    s_i2c = i2c;
    s_tim = tim;

    config_default(&s_cfg);

    s_state    = LINE_FOLLOW_STOPPED;
    s_lost_ms  = 0U;
    s_last_err = 0;
    s_pd_last  = 0;
    s_raw      = 0xFFU;
    s_err      = 0;
    s_black    = 0U;
}

void LineFollow_SetConfig(const LineFollow_Config_t *cfg)
{
    if (cfg == NULL)
    {
        config_default(&s_cfg);
    }
    else
    {
        s_cfg = *cfg;
    }
}

const LineFollow_Config_t *LineFollow_GetConfig(void)
{
    return &s_cfg;
}

void LineFollow_Start(void)
{
    s_state    = LINE_FOLLOW_RUNNING;
    s_lost_ms  = 0U;
    s_last_err = 0;
    s_pd_last  = 0;

    Speed_Init();       /* 清掉速度环的积分，避免带上次残留启动 */
}

void LineFollow_Stop(void)
{
    s_state   = LINE_FOLLOW_STOPPED;
    s_lost_ms = 0U;
    if (s_tim != NULL)
    {
        Motor_Stop(s_tim);
    }
}

LineFollow_State_t LineFollow_GetState(void)
{
    return s_state;
}

uint8_t LineFollow_GetRaw(void)
{
    return s_raw;
}

int8_t LineFollow_GetError(void)
{
    return s_err;
}

uint8_t LineFollow_GetBlackCount(void)
{
    return s_black;
}

LineFollow_State_t LineFollow_Update(void)
{
    uint8_t  raw = 0xFFU;
    uint8_t  cnt = 0U;
    int16_t  err;
    int16_t  e;
    int16_t  ae;
    int16_t  sq;
    int16_t  de;
    int32_t  t;
    int16_t  turn;
    int16_t  left;
    int16_t  right;
    uint8_t  base;

    if ((s_i2c == NULL) || (s_tim == NULL))
    {
        return LINE_FOLLOW_STOPPED;
    }

    if (s_state == LINE_FOLLOW_STOPPED)
    {
        Motor_Stop(s_tim);
        return LINE_FOLLOW_STOPPED;
    }

    /* ---------- 读传感器（中断式异步接口）---------- */
    if (LineSensor_GetData(&raw) == HAL_OK)
    {
        s_raw = raw;
    }
    else
    {
        raw = s_raw;
    }
    (void)LineSensor_StartRead(s_i2c);

    err = LineSensor_GetError(raw, &cnt);
    s_black = cnt;

    /* ---------- 丢线判断 ---------- */
    if (cnt == 0U)
    {
        s_lost_ms = (uint16_t)(s_lost_ms + 10U);
        de = 0;

        if (s_lost_ms >= s_cfg.lost_ms)
        {
            /* 长时间丢线：原地旋转搜索 */
            s_state = LINE_FOLLOW_SEARCHING;
            s_err   = s_last_err;
            enter_search();
            return s_state;
        }

        /* 短暂丢线：沿用上次偏差，速度减半 */
        s_state = LINE_FOLLOW_RUNNING;
        e    = s_last_err;
        base = (uint8_t)(s_cfg.base_speed / 2U);
    }
    else
    {
        /* ---------- 正常跟线 ---------- */
        s_lost_ms  = 0U;
        s_state    = LINE_FOLLOW_RUNNING;

        e    = err;
        de   = (int16_t)(e - s_pd_last);
        s_pd_last  = e;
        s_last_err = (int8_t)e;
        base = s_cfg.base_speed;
    }

    s_err = (int8_t)e;

    /* 微分限幅（防噪声尖峰）*/
    if (de >  7) de =  7;
    if (de < -7) de = -7;

    /* 混合律：60% 线性 + 40% 平方，范围 -49 ~ +49 */
    ae = (e < 0) ? (int16_t)(-e) : e;
    sq = (int16_t)((e * 3) + ((e * ae * 4) / 7));
    t  = ((int32_t)sq * (int32_t)s_cfg.turn_max) / 49;

    /* 微分项 */
    t += (int32_t)de * (int32_t)s_cfg.kd_gain;

    /* 限幅 */
    if (t >  (int32_t)s_cfg.turn_max) t =  (int32_t)s_cfg.turn_max;
    if (t < -(int32_t)s_cfg.turn_max) t = -(int32_t)s_cfg.turn_max;
    turn = (int16_t)t;

    left  = (int16_t)base + turn;
    right = (int16_t)base - turn;

    /* 偏差达到阈值 → 直接原地转（一侧正、一侧反）*/
    if (e >= LINE_FOLLOW_SPIN_ERR)
    {
        left  =  LINE_FOLLOW_SPIN_SPEED;
        right = -LINE_FOLLOW_SPIN_SPEED;
    }
    else if (e <= -LINE_FOLLOW_SPIN_ERR)
    {
        left  = -LINE_FOLLOW_SPIN_SPEED;
        right =  LINE_FOLLOW_SPIN_SPEED;
    }

    /* 上限 */
    if (left  > 100) left  = 100;
    if (right > 100) right = 100;

    /* 下限 */
    if (left  < (int16_t)s_cfg.min_run) left  = (int16_t)s_cfg.min_run;
    if (right < (int16_t)s_cfg.min_run) right = (int16_t)s_cfg.min_run;

    drive(left, right);

    return s_state;
}
