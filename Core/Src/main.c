/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "line_sensor.h"
#include "motor.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */

/* ============================================================
 * 循迹参数（先按这套跑，偏了再调）
 *
 *   传感器映射（已实测）：
 *     bit7 = 最左探头 ... bit0 = 最右探头
 *     1 = 白底   0 = 黑线
 *     0xFF = 全白（线丢了）
 * ============================================================ */
#define BASE_SPEED      42      /* 基础速度 % */
#define TURN_MAX        70      /* 最大差速量 % */
#define MIN_RUN         0       /* 内侧轮最低占空比（0=关闭）*/
#define SEARCH_SPEED    70      /* 丢线搜索时的外侧轮速度 */
#define LOST_SEARCH_MS  10000U  /* 丢线多久进入搜索（很大=关闭）*/
#define KD_GAIN         2       /* 微分增益 */
#define CTRL_PERIOD_MS  10U     /* 控制周期(ms) */

/* 运行中的变量 */
volatile uint8_t  g_raw   = 0xFF;   /* 最新传感器值 */
volatile int8_t   g_err   = 0;      /* 当前误差 -7~+7 */
volatile int8_t   g_last_err = 0;   /* 丢线时用 */
volatile uint8_t  g_cnt    = 0;    /* 检测到黑的探头数 */

static uint8_t  s_running = 0U;
static uint8_t  s_key_prev = 1U;
static uint32_t s_t_last = 0U;

/* 黑匣子：记录最近 512 次原始读数 */
volatile uint8_t  g_rec[512];
volatile uint16_t g_rec_i = 0;

static int16_t  s_pd_last = 0;
static uint16_t s_lost_ms = 0;   /* 连续丢线时长 */   /* PD 微分用：上一次误差 */

/* 一次控制更新：混合律（线性+平方）+ 微分 + 丢线搜索
 *
 *   正常跟线：turn = 混合律(err) + KD*(err-last)
 *   短暂丢线（<80ms）：沿用上次误差，速度减半
 *   长时间丢线（≥80ms）：进入搜索模式，朝上次偏差方向原地旋转找线
 *                        —— 这是过 U 型弯顶点的关键
 */
static void Control_Update(void)
{
    uint8_t  raw;
    uint8_t  cnt;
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

    if (LineSensor_Read(&hi2c1, &raw) != HAL_OK)
    {
        Motor_Stop(&htim1);
        return;
    }
    g_raw = raw;

    /* 黑匣子：每次读数记一笔 */
    g_rec[(uint16_t)(g_rec_i & 0x01FFU)] = raw;
    g_rec_i = (uint16_t)(g_rec_i + 1U);

    err = LineSensor_GetError(raw, &cnt);
    g_cnt = cnt;

    if (cnt == 0U)
    {
        /* ---------- 丢线 ---------- */
        s_lost_ms = (uint16_t)(s_lost_ms + CTRL_PERIOD_MS);
        de = 0;

        if (s_lost_ms >= LOST_SEARCH_MS)
        {
            /* 长时间丢线：原地朝上次偏差方向旋转找线 */
            if (g_last_err < 0)
            {
                left  = MIN_RUN;            /* 线在左边 → 左轮慢右轮快 = 左转 */
                right = SEARCH_SPEED;
            }
            else
            {
                left  = SEARCH_SPEED;
                right = MIN_RUN;
            }
            Motor_SetForwardDuty(&htim1, (uint8_t)left, (uint8_t)right);
            return;
        }

        e    = g_last_err;
        base = (uint8_t)(BASE_SPEED / 2U);
    }
    else
    {
        /* ---------- 正常跟线 ---------- */
        s_lost_ms = 0U;
        e    = err;
        de   = (int16_t)(e - s_pd_last);
        s_pd_last  = e;
        g_last_err = (int8_t)e;
        base = BASE_SPEED;
    }

    g_err = (int8_t)e;

    /* 微分限幅 */
    if (de >  7) de =  7;
    if (de < -7) de = -7;

    /* 混合律：60% 线性 + 40% 平方（保留小偏差响应）*/
    ae = (e < 0) ? (int16_t)(-e) : e;
    sq = (int16_t)((e * 3) + ((e * ae * 4) / 7));   /* -49 ~ +49 */
    t  = ((int32_t)sq * TURN_MAX) / 49;

    /* 微分项 */
    t += (int32_t)de * KD_GAIN;

    /* 限幅 */
    if (t >  TURN_MAX) t =  TURN_MAX;
    if (t < -TURN_MAX) t = -TURN_MAX;
    turn = (int16_t)t;

    left  = (int16_t)base + turn;
    right = (int16_t)base - turn;

    /* 上限 */
    if (left  > 100) left  = 100;
    if (right > 100) right = 100;

    /* 下限（MIN_RUN = 0 时等价于「不小于 0」）*/
    if (left  < MIN_RUN) left  = MIN_RUN;
    if (right < MIN_RUN) right = MIN_RUN;

    Motor_SetForwardDuty(&htim1, (uint8_t)left, (uint8_t)right);
}

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  if (Motor_Start(&htim1) != HAL_OK)
  {
    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
    while (1) { }
  }
  s_t_last = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    {
      uint8_t  key;
      uint32_t now;

      /* 按键：U8 开始 / U9 停止 */
      key = (HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin) == GPIO_PIN_RESET) ? 0U : 1U;
      if ((s_key_prev == 1U) && (key == 0U))
      {
        s_running = 1U;
        g_last_err = 0;
        s_pd_last  = 0;
        s_lost_ms  = 0;
        g_rec_i    = 0;
        s_t_last = HAL_GetTick();
      }
      s_key_prev = key;

      if (HAL_GPIO_ReadPin(KEY_STOP_GPIO_Port, KEY_STOP_Pin) == GPIO_PIN_RESET)
      {
        s_running = 0U;
        Motor_Stop(&htim1);
      }

      /* 10ms 控制节拍 */
      now = HAL_GetTick();
      if ((now - s_t_last) >= CTRL_PERIOD_MS)
      {
        s_t_last = now;

        if (s_running)
        {
          HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
          Control_Update();
        }
        else
        {
          Motor_Stop(&htim1);
          /* 待机心跳 */
          if ((now % 1000U) < 500U)
          {
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
          }
          else
          {
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
          }
        }
      }

      HAL_Delay(1U);
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 399;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, MOTOR_RIGHT_IN2_Pin|MOTOR_LEFT_IN1_Pin|MOTOR_LEFT_IN2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(MOTOR_RIGHT_IN1_GPIO_Port, MOTOR_RIGHT_IN1_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED_STATUS_Pin */
  GPIO_InitStruct.Pin = LED_STATUS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_STATUS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : MOTOR_RIGHT_IN2_Pin MOTOR_LEFT_IN1_Pin MOTOR_LEFT_IN2_Pin */
  GPIO_InitStruct.Pin = MOTOR_RIGHT_IN2_Pin|MOTOR_LEFT_IN1_Pin|MOTOR_LEFT_IN2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pins : KEY_STOP_Pin KEY_START_Pin */
  GPIO_InitStruct.Pin = KEY_STOP_Pin|KEY_START_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : MOTOR_RIGHT_IN1_Pin */
  GPIO_InitStruct.Pin = MOTOR_RIGHT_IN1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOTOR_RIGHT_IN1_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
