/**
  ******************************************************************************
  * @file    line_follow.h
  * @brief   循迹控制模块
  *
  * 依赖：
  *   line_sensor.c  —— LineSensor_Read / LineSensor_GetError
  *   motor.c        —— Motor_SetForwardDuty / Motor_Stop
  *
  * 用法：
  *   1. 初始化（在 motor 和 I2C 都初始化之后）：
  *        LineFollow_Init(&hi2c1, &htim1);
  *
  *   2. 主循环里每 10ms 调一次：
  *        if (HAL_GetTick() - t_last >= 10) { t_last = HAL_GetTick(); LineFollow_Update(); }
  *
  *   3. 启动/停止：
  *        LineFollow_Start();
  *        LineFollow_Stop();
  *
  * 控制律：
  *   正常跟线   turn = 混合律(err) + KD * (err - last_err)
  *              混合律 = 60% 线性 + 40% 平方，兼顾小偏差灵敏与大偏差力度
  *   短暂丢线   < lost_ms  → 沿用上次偏差，速度减半
  *   长时间丢线 ≥ lost_ms  → 原地朝上次偏差方向旋转搜索
  ******************************************************************************
  */

#ifndef __LINE_FOLLOW_H__
#define __LINE_FOLLOW_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/* ---------- 状态 ---------- */
typedef enum
{
    LINE_FOLLOW_STOPPED = 0,   /* 已停止 */
    LINE_FOLLOW_RUNNING,       /* 正常跟线 */
    LINE_FOLLOW_SEARCHING      /* 丢线搜索中 */
} LineFollow_State_t;

/* ---------- 参数（集成方可调用 SetConfig 调整）---------- */
typedef struct
{
    uint8_t  base_speed;    /* 基础占空比 0~100 */
    uint8_t  turn_max;      /* 最大差速 0~100 */
    int8_t   min_run;       /* 内侧轮最低速度（可为负：负值 = 允许反转）*/
    uint8_t  kd_gain;       /* 微分增益（0 = 关闭微分）*/
    uint8_t  search_speed;  /* 丢线搜索时外侧轮占空比 */
    uint16_t lost_ms;       /* 丢线多久进入搜索模式（毫秒）*/
} LineFollow_Config_t;

/* ---------- 赛道状态 ---------- */
typedef enum{
    TRACK_NORMAL,           // 正常循迹
    TRACK_FORWARD_90_LEFT,  // 左转前补走
    TRACK_FORWARD_90_RIGHT, // 右转前补走
    TRACK_90_LEFT,          // 左直角转弯
    TRACK_90_RIGHT,         // 右直角转弯
    TRACK_RING_MERGE,       // 等待黑线汇合
    TRACK_RING_SPLIT,       // 等待再次分叉
    TRACK_RING_ENTER,       // 进入环岛
    TRACK_RING_FOLLOW,      // 环内循迹
    TRACK_RING_EXIT         // 驶出环岛
} TrackState;

/* ---------- 默认参数 ---------- */
#define LINE_FOLLOW_DEF_BASE_SPEED     120U
#define LINE_FOLLOW_DEF_TURN_MAX       220U
#define LINE_FOLLOW_DEF_MIN_RUN        (-100)
#define LINE_FOLLOW_DEF_KD_GAIN        6U
#define LINE_FOLLOW_DEF_SEARCH_SPEED   70U
#define LINE_FOLLOW_DEF_LOST_MS        50U

/* |偏差| 达到这个值 → 直接原地转（一侧反转）*/
#define LINE_FOLLOW_SPIN_ERR           3
#define LINE_FOLLOW_SPIN_SPEED         70

/* ---------- 接口 ---------- */

/**
  * @brief  初始化模块，绑定 I2C 与 TIM 句柄。参数恢复默认值。
  * @param  i2c  循迹传感器所在 I2C（通常 &hi2c1）
  * @param  tim  电机 PWM 定时器（通常 &htim1）
  */
void LineFollow_Init(I2C_HandleTypeDef *i2c, TIM_HandleTypeDef *tim);

/**
  * @brief  设置运行参数。传入 NULL 则恢复默认值。
  */
void LineFollow_SetConfig(const LineFollow_Config_t *cfg);

/**
  * @brief  读取当前参数。
  */
const LineFollow_Config_t *LineFollow_GetConfig(void);

/**
  * @brief  启动循迹（从停止状态进入运行）。
  */
void LineFollow_Start(void);

/**
  * @brief  停止循迹，并把电机置停。
  */
void LineFollow_Stop(void);

/**
  * @brief  控制更新，建议每 10ms 调用一次。
  * @retval 当前状态
  */
LineFollow_State_t LineFollow_Update(void);

/**
  * @brief  读取状态。
  */
LineFollow_State_t LineFollow_GetState(void);

/** @brief 读取赛道状态，供黑匣子记录。 */
TrackState LineFollow_GetTrackState(void);

/**
  * @brief  读取最近一次传感器原始值（0xFF = 全白，0x00 = 全黑）。
  */
uint8_t LineFollow_GetRaw(void);

/**
  * @brief  读取最近一次偏差（-7 ~ +7）。
  */
int8_t LineFollow_GetError(void);

/**
  * @brief  读取最近一次检测到黑的探头数量（0 = 丢线）。
  */
uint8_t LineFollow_GetBlackCount(void);

#ifdef __cplusplus
}
#endif

#endif /* __LINE_FOLLOW_H__ */
