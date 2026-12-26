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
#include "stm32f1xx_hal.h"
#include "stm32f1xx_hal_def.h"
#include <stdint.h>

/* ---------- 模块内部状态 ---------- */
static I2C_HandleTypeDef *s_i2c = NULL;
static TIM_HandleTypeDef *s_tim = NULL;

static LineFollow_Config_t s_cfg;

static LineFollow_State_t s_state   = LINE_FOLLOW_STOPPED;
static uint16_t           s_lost_ms = 0U;    /* 连续丢线累计时长 */
static int8_t             s_last_err = 0;    /* 上一次偏差（丢线时用）*/
static int8_t             s_pd_last  = 0;    /* 微分用：上上次偏差 */
static uint8_t            s_last_base = 75U; // 上一次基础速度
static int8_t             s_fork_last = 0;   // 上一帧分叉方向
static uint32_t           s_fork_start = 0;  // 分叉保护开始时间

static TrackState s_track_state = TRACK_NORMAL;  	/* 当前赛道状态 */
static uint32_t   s_forward_start = 0;              /* 	补走开始时间 */
static uint32_t   s_turn_start = 0;                 /* 	转向开始时间 */
static uint8_t    s_left_old_line = 0;              /* 是否已经离开原有黑线 */
static uint8_t    s_turn_lock = 0;                    // 直角防重复识别锁
static uint32_t   s_turn_lock_start = 0;              // 锁定开始时间

static int8_t   s_ring_side = 0;    // 环岛方向，左-1，右1
static uint32_t s_ring_start = 0;   // 环岛入口识别开始时间
static uint8_t  s_exit_turning = 0; // 是否开始出环转向
static uint8_t  s_ring_count = 0;   // 连续有效帧计数
static uint8_t  s_ring_lock = 0;    // 出环后禁止重复识别环岛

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
    // 环岛内提高丢线搜索速度
    int16_t outer = (s_track_state == TRACK_RING_FOLLOW)
                    ? 100 : s_cfg.search_speed;

    // 环岛大偏差丢线后，短暂保持高速转向
    if (s_track_state == TRACK_RING_FOLLOW &&
        s_lost_ms <= 60U &&
        (s_last_err <= -5 || s_last_err >= 5)){
        outer = 120;
    }

    int16_t inner = (s_track_state == TRACK_RING_FOLLOW)
                ? -(outer * 7 / 10)
                : -(outer / 2);

    // 岛内丢线初期加强反转，减少前冲
    if (s_track_state == TRACK_RING_FOLLOW &&
        s_lost_ms <= 60U){
        inner = -(outer * 3 / 4);
    }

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

/**
 * @brief 根据一帧探头数据判断直角候选，返回对应的补走状态。
 * @param raw 八路原始电平，bit7 对应最左侧，bit0 对应最右侧，0 表示黑线。
 * @param line_count 同一帧中检测到黑线的探头数量。
 * @return 未识别到直角候选时返回 TRACK_NORMAL。
 */
static TrackState search_90(uint8_t raw, uint8_t line_count){
    /* 7～8 路见黑可能是十字路口，不触发直角补走。 */
    if(line_count >=7){
        return TRACK_NORMAL;
    }
    /* 取反后 1 表示黑线。高四位全为 1，左侧四路都见黑。 */
    else if(line_count>=4 && ((~raw & 0xF0) == 0xF0)){
        return TRACK_FORWARD_90_LEFT;
    }
    /* 低四位全为 1，右侧四路都见黑。 */
    else if (line_count >=4 && ((~raw & 0x0F) == 0x0F)){
        return TRACK_FORWARD_90_RIGHT;
    }
    else {
        return TRACK_NORMAL;
    }
}

/**
 * @brief 统计八路探头检测到的独立黑线段数。
 * @param raw 八路原始电平，bit7 对应最左侧，0 表示黑线。
 * @return 黑线段数，取值范围为 0～4。
 * @note  连续多个探头检测到黑线视为同一段，
 *        两段黑线之间至少间隔一个白色探头。
 *        用于辅助判断环岛分叉与汇合。
 */
static uint8_t count_black_runs(uint8_t raw){
    uint8_t black = (uint8_t)~raw;
    uint8_t runs = 0;  // 黑线段数
    uint8_t prev = 0;  // 上一个探头的状态

    // 从左往右遍历八个探头
    for (int i = 7; i >= 0; i--){
        uint8_t now = (black >> i) & 1U;

        // 从白色进入黑色，说明出现了新的一段黑线
        if (now == 1 && prev == 0){
            runs++;
        }

        prev = now;
    }

    return runs;
}

/**
 * @brief 判断分叉方向
 * @param raw 八路探头原始数据
 * @return -1 左侧分叉，1 右侧分叉，0 未识别
 */
static int8_t fork_side(uint8_t raw){
    uint8_t black = (uint8_t)~raw;

    // 中间两路必须见黑，并且存在两段独立黑线
    if ((black & 0x18U) != 0x18U || count_black_runs(raw) != 2U){
        return 0;
    }

    // 判断分叉方向
    if(count_black_runs(raw | 0x0F) != 1){
        return -1;
    }
    return 1;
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
    s_last_base = 75U;
    s_track_state = TRACK_NORMAL;
    s_ring_lock = 0;
    s_turn_lock = 0;
    s_fork_last = 0;
    s_fork_start = HAL_GetTick() - 300U;

    // 每次启动清除入环标志
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port,
                  LED_STATUS_Pin, GPIO_PIN_SET);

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

TrackState LineFollow_GetTrackState(void)
{
    return s_track_state;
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
    HAL_StatusTypeDef status = LineSensor_GetData(&raw);
    if (status == HAL_OK)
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

    /* ---------- 出环后解除锁定 ---------- */
    if (s_ring_lock && HAL_GetTick() - s_ring_start >= 500U){
        s_ring_lock = 0;
    }

    /* ---------- 环岛入口识别 ---------- */
    if (s_track_state == TRACK_NORMAL &&
        status == HAL_OK && !s_ring_lock){

        int8_t side = (cnt < 7U) ? fork_side(raw) : 0;

        // 检测到分叉，刷新直角禁用时间
        if (side != 0){
            s_fork_start = HAL_GetTick();
        }

        // 连续两帧检测到同侧分叉
        if (side != 0 && side == s_fork_last){
            s_ring_side = side;
            s_ring_start = HAL_GetTick();
            s_ring_count = 0;

            s_track_state = TRACK_RING_MERGE;
            s_state = LINE_FOLLOW_RUNNING;
            s_lost_ms = 0;
        }

        s_fork_last = side;
    }
    else{
        s_fork_last = 0;
    }
    

    /* ---------- 直角防重复识别 ---------- */
    if (s_turn_lock && HAL_GetTick() - s_turn_lock_start >= 750U){
        s_turn_lock = 0;
    }

    /* ---------- 直角识别 ---------- */
    if (s_track_state == TRACK_NORMAL && status == HAL_OK){
        // 直角未锁定且最近300ms没有检测到分叉
        if (!s_turn_lock && !s_ring_lock &&
            HAL_GetTick() - s_fork_start >= 300U){
            s_track_state = search_90(raw, s_black);
        }

        // 十字路口保持正常速度直行
        if (s_track_state == TRACK_NORMAL && cnt >= 7)
        {
            drive(s_cfg.base_speed, s_cfg.base_speed);
            return s_state;
        }
        // 如果识别到了直角，记录补走开始时间
        if(s_track_state == TRACK_FORWARD_90_LEFT){
            s_forward_start = HAL_GetTick();
            s_left_old_line = 0;
        }
        else if(s_track_state == TRACK_FORWARD_90_RIGHT){
            s_forward_start = HAL_GetTick();
            s_left_old_line = 0;
        }

    }

    /* ---------- 直角补走 ---------- */
    switch(s_track_state){
        case TRACK_FORWARD_90_LEFT:
        case TRACK_FORWARD_90_RIGHT:

            // 第一阶段：等待中间四路离开黑线
            if (!s_left_old_line){
                if (status == HAL_OK && ((~raw & 0x3CU) == 0U)){
                    s_left_old_line = 1;
                    s_forward_start = HAL_GetTick();
                }
                else if (HAL_GetTick() - s_forward_start >= 200U){
                    s_track_state = TRACK_NORMAL;
                    s_pd_last = (int8_t)err;
                    break;
                }
            }

            if (s_left_old_line){

                if (s_track_state == TRACK_FORWARD_90_LEFT){
                    s_track_state = TRACK_90_LEFT;
                    drive(-100, 100);
                }
                else{
                    s_track_state = TRACK_90_RIGHT;
                    drive(100, -100);
                }

                s_turn_start = HAL_GetTick();
                return s_state;
            }

            drive(50, 50);
            return s_state;
        case TRACK_90_LEFT:
        case TRACK_90_RIGHT:
             // 转向超时保护
            if (HAL_GetTick() - s_turn_start >= 1500){
                LineFollow_Stop();
                return s_state;
            }

            // 首次捕获中心黑线，立即恢复循迹
            if (status == HAL_OK){
                uint8_t black = (uint8_t)~raw;

                if (s_left_old_line &&
                    (black & 0x18U) &&
                    err >= -1 && err <= 1){

                    s_track_state = TRACK_NORMAL;
                    s_pd_last = (int8_t)err;
                    s_last_err = (int8_t)err;

                    // 防止重复识别直角
                    s_turn_lock = 1;
                    s_turn_lock_start = HAL_GetTick();

                    // 出弯重新加速
                    s_last_base = 100U;

                    // 清除速度环积分
                    Speed_Init();

                    // 本周期直接恢复PD循迹
                    break;
                }
            }

            // 分段控制转向速度
            int16_t spin;

            if (cnt == 0U)
                spin = 120;
            else if (err >= -5 && err <= 5)
                spin = 35;
            else
                spin = 50;

            if (s_track_state == TRACK_90_LEFT)
                drive(-spin, spin);
            else
                drive(spin, -spin);

            return s_state;

        case TRACK_RING_MERGE:
        case TRACK_RING_SPLIT:
            // 等待汇合超时保护，时间暂定
            if (HAL_GetTick() - s_ring_start >= 600U){
                LineFollow_Stop();
                return s_state;
            }
            // 汇合判断
            if(s_track_state == TRACK_RING_MERGE && status == HAL_OK){
                uint8_t black = (uint8_t)~raw;

                // 第一次分叉结束，黑线重新收窄
                if (count_black_runs(raw) == 1U &&
                    (black & 0x18U) != 0U && cnt <= 4U){
                    s_ring_count++;
                    
                    //2帧判断
                    if(s_ring_count >= 2){
                        s_track_state = TRACK_RING_SPLIT;
                        s_ring_count = 0;
                        s_ring_start = HAL_GetTick();
                    }
                }
                else{
                    s_ring_count = 0;
                }
            }
            // 判断黑线是否再次向环岛方向扩宽
                else if (s_track_state == TRACK_RING_SPLIT && status == HAL_OK){
                    uint8_t black = (uint8_t)~raw;

                    if (cnt >= 5U && cnt < 7U &&
                        (black & 0x18U) &&
                        ((s_ring_side < 0 && (black & 0xC0U)) ||
                        (s_ring_side > 0 && (black & 0x03U)))){
                    s_ring_count++;

                    // 连续两帧确认第二次分叉
                    if (s_ring_count >= 2U){
                        s_track_state = TRACK_RING_ENTER;
                        s_ring_count = 0;
                        s_ring_start = HAL_GetTick();

                        // 成功触发入环，点亮板载LED
                        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port,
                                        LED_STATUS_Pin, GPIO_PIN_RESET);
                    }
                }
                else{
                    s_ring_count = 0;
                }
            }

            drive(s_cfg.base_speed, s_cfg.base_speed);
            return s_state;

        case TRACK_RING_ENTER:

            // 入环超时保护
            if (HAL_GetTick() - s_ring_start >= 1000U){
                LineFollow_Stop();
                return s_state;
            }

            // 入环完成判断
            if (status == HAL_OK){
                uint8_t runs = count_black_runs(raw);

                // 入环至少380ms后，检测中间是否重新捕获单段黑线
                if (HAL_GetTick() - s_ring_start >= 380U &&
                runs == 1U && cnt <= 3U &&
                ((~raw & 0x18U) != 0U)){
                    s_ring_count++;

                    // 连续两帧确认入环完成
                    if (s_ring_count >= 2){
                        s_track_state = TRACK_RING_FOLLOW;
                        s_ring_start = HAL_GetTick();  // 记录入环成功时间
                        s_pd_last = (int8_t)err;
                        s_ring_count = 0;
                        break;
                    }
                }
                else{
                    s_ring_count = 0;
                }
            }

            // 根据环岛方向差速入环
            if (s_ring_side < 0){
                drive(0, 95);
            }
            else{
                drive(95, 0);
            }

            return s_state;

        case TRACK_RING_FOLLOW:
            // 入环500ms后才允许识别出口
            if (HAL_GetTick() - s_ring_start >= 500U && status == HAL_OK){
                // 检测环岛出口方向的分叉
                uint8_t black = (uint8_t)~raw;

                // 保留中间两路及出口方向三路
                uint8_t exit_raw = (uint8_t)(raw |
                    (s_ring_side < 0 ? 0xE0U : 0x07U));

                if (cnt < 7U &&
                    (black & 0x18U) &&
                    count_black_runs(raw) == 2U &&
                    count_black_runs(exit_raw) == 2U){
                    s_ring_count++;
                }
                else{
                    s_ring_count = 0;
                }

            }
            // 检测到出口候选，暂时保持直行
            if (s_ring_count > 0U){
                // 连续两帧确认出口
                if (s_ring_count >= 2U){
                    s_track_state = TRACK_RING_EXIT;
                    s_exit_turning = 0;
                    s_ring_count = 0;
                    s_ring_start = HAL_GetTick();
                }

                drive(s_cfg.base_speed, s_cfg.base_speed);
                return s_state;
            }
            break;  

        case TRACK_RING_EXIT:
            // 出环超时保护
            if (HAL_GetTick() - s_ring_start >= 1000U){
                LineFollow_Stop();
                return s_state;
            }

            // 第一阶段：直行通过连接点
            if (!s_exit_turning){
                if (status == HAL_OK && cnt < 7U && err * s_ring_side >= 2){
                    s_exit_turning = 1;
                }
                else{
                    drive(80, 80);
                    return s_state;
                }
            }
            // 第二阶段：判断是否只剩一段窄黑线
            else if (status == HAL_OK){
                if (count_black_runs(raw) == 1U && cnt <= 3U){
                    s_ring_count++;

                    // 连续两帧确认出环完成
                    if (s_ring_count >= 2U){
                        s_track_state = TRACK_NORMAL;
                        s_ring_count = 0;
                        s_pd_last = (int8_t)err;

                        // 出环后500ms内禁止重复识别环岛
                        s_ring_lock = 1;
                        s_ring_start = HAL_GetTick();
                        break;
                    }
                }
                else{
                    s_ring_count = 0;
                }
            }

            // 差速转向，回到主线
            if (s_ring_side < 0)
                drive(35, 98);
            else
                drive(98, 35);

            return s_state;

                case TRACK_NORMAL:
                    break;
     }
    
    /* ---------- 丢线判断 ---------- */
    if (cnt == 0U)
    {
        s_lost_ms = (uint16_t)(s_lost_ms + 10U);
        de = 0;

        // 环岛内提前进入丢线搜索
        uint16_t lost_limit = (s_track_state == TRACK_RING_FOLLOW)
                            ? 10U : s_cfg.lost_ms;

        if (s_lost_ms >= lost_limit)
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
        base = 80U;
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
    /* 动态调速：偏差越大，基础速度越低 */
    if (cnt > 0U)
    {
        if (ae == 0)
        {
            base = 125U;  // 直道高速
        }
        else if (ae == 1)
        {
            base = (s_track_state == TRACK_RING_FOLLOW) ? 114U : 125U;
        }   
        else
        {
            // 环岛保持原速度，普通弯道提速
            base = (s_track_state == TRACK_RING_FOLLOW) ? 100U : 115U;
        }
    }
    /* 平滑加速，减速不受限制 */
    uint8_t step = (s_track_state == TRACK_NORMAL &&
                ae <= 1 && cnt > 0U) ? 20U : 10U;

    if (base > s_last_base + step)
    {
        base = s_last_base + step;
    }

    s_last_base = base;
    sq = (int16_t)((e * 3) + ((e * ae * 4) / 7));
    t  = ((int32_t)sq * (int32_t)s_cfg.turn_max) / 49;

    /* 微分项 */
    if (ae >= 2){
                t += (int32_t)de * (int32_t)s_cfg.kd_gain;
                }

    // 小偏差时减弱纠偏，减少直道摆动
    if (ae <= 1){
        t /= 2;
    }

    // 环岛内动态加强纠偏
    if (s_track_state == TRACK_RING_FOLLOW && ae >= 2){
        // 黑线正在向外侧移动，提前加强转向
        if (ae <= 3 && e * de > 0 &&
            de >= -ae && de <= ae){
            t = t * 2;
        }
        // 偏差稳定或仍然较大时加强纠偏
        else if (ae > 3 || e * de >= 0){
            t = t * 3 / 2;
        }
    }

    /* 限幅 */
    if (t >  (int32_t)s_cfg.turn_max) t =  (int32_t)s_cfg.turn_max;
    if (t < -(int32_t)s_cfg.turn_max) t = -(int32_t)s_cfg.turn_max;
    turn = (int16_t)t;

    left  = (int16_t)base + turn;
    right = (int16_t)base - turn;

    /* 环岛内部仅使用普通PD循迹 */
    if (s_track_state != TRACK_RING_FOLLOW)
    {
        // 中等偏差：保持前进的同时急转
        if (ae == 4 && cnt > 0U){
            if (e > 0){
                left  = 90;
                right = -30;
            }
            else{
                left  = -30;
                right = 90;
            }
        }
        // 大偏差：原地旋转
        else if (e >= LINE_FOLLOW_SPIN_ERR){
            left  =  LINE_FOLLOW_SPIN_SPEED;
            right = -LINE_FOLLOW_SPIN_SPEED;
        }
        else if (e <= -LINE_FOLLOW_SPIN_ERR){
            left  = -LINE_FOLLOW_SPIN_SPEED;
            right =  LINE_FOLLOW_SPIN_SPEED;
        }
    }

    /* 上限 */
    if (left  > 125) left  = 125;
    if (right > 125) right = 125;

    /* 下限 */
    if (left  < (int16_t)s_cfg.min_run) left  = (int16_t)s_cfg.min_run;
    if (right < (int16_t)s_cfg.min_run) right = (int16_t)s_cfg.min_run;

    // 岛内偏差较大且仍在远离黑线时提前急转
    if (s_track_state == TRACK_RING_FOLLOW && cnt > 0U){
        if (ae >= 3 && e * de >= 0 && count_black_runs(raw) == 1U){
            if (e > 0 && right > -50) right = -50;
            if (e < 0 && left > -50) left = -50;
        }

        if (left < -60)  left = -60;
        if (right < -60) right = -60;
    }

    drive(left, right);

    return s_state;
}
