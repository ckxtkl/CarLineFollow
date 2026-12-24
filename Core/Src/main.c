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
#include "line_follow.h"
#include "encoder.h"
#include "motor.h"
#include "speed.h"
#include "oled.h"
#include <stdio.h>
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
I2C_HandleTypeDef hi2c2;   /* OLED 用 I2C2 (PB10/PB11) */

TIM_HandleTypeDef htim1;

/* USER CODE BEGIN PV */

#define CTRL_MS   10U
#define REC_N     512U          /* 512 × 10ms ≈ 5.12 秒 */

volatile uint8_t  g_raw[REC_N];
volatile int8_t   g_err[REC_N];
volatile int16_t  g_dl[REC_N];
volatile int16_t  g_dr[REC_N];
volatile int16_t  g_ml[REC_N];
volatile int16_t  g_mr[REC_N];
volatile uint8_t  g_track[REC_N]; /* TrackState */
volatile uint8_t  g_state[REC_N]; /* LineFollow_State_t */
volatile uint16_t g_n = 0;        /* 已记录数 */
volatile uint8_t  g_full = 0;     /* 1 = 记录满了 */
volatile uint8_t  g_started = 0;

static uint32_t s_t_last = 0U;
static uint8_t  s_key_prev = 1U;
static uint8_t  s_oled_page = 0U;
static uint8_t  s_oled_cnt  = 0U;

/* ---------- 赛道状态切换记录（OLED 停车复盘） ---------- */
#define HIST_N        5U                  /* 记最近 5 次 */
static uint8_t  s_hist_state[HIST_N];     /* 状态号 */
static uint16_t s_hist_ms[HIST_N];        /* 在该状态停留的 ms */
static uint8_t  s_hist_pos  = 0U;         /* 下一条写到哪 */
static uint8_t  s_hist_cnt  = 0U;         /* 已有多少条（≤ HIST_N） */

static uint8_t  s_track_now  = 0U;        /* 当前 TrackState */
static uint8_t  s_track_last = 0U;        /* 上一个 TrackState */
static uint32_t s_track_t0   = 0U;        /* 进入当前状态的时刻 */

static uint8_t  s_oled_mode   = 0U;       /* 0 = 运行实时页；1 = 停车复盘页 */
static uint8_t  s_oled_sub    = 0U;       /* 实时页子页：0 主数据 / 1 LAST·TIME */
static uint8_t  s_oled_subcnt = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static const char *track_name(uint8_t st)
{
    switch (st)
    {
        case TRACK_NORMAL:           return "NORMAL";
        case TRACK_FORWARD_90_LEFT:  return "FWD_90_L";
        case TRACK_FORWARD_90_RIGHT: return "FWD_90_R";
        case TRACK_90_LEFT:          return "90_LEFT";
        case TRACK_90_RIGHT:         return "90_RIGHT";
        case TRACK_RING_MERGE:       return "RING_MERGE";
        case TRACK_RING_SPLIT:       return "RING_SPLIT";
        case TRACK_RING_ENTER:       return "RING_ENTER";
        case TRACK_RING_FOLLOW:      return "RING_FOLLOW";
        case TRACK_RING_EXIT:        return "RING_EXIT";
        default:                     return "?";
    }
}

static const char *lfstate_name(uint8_t st)
{
    switch (st)
    {
        case LINE_FOLLOW_STOPPED:   return "STOP";
        case LINE_FOLLOW_RUNNING:   return "RUN";
        case LINE_FOLLOW_SEARCHING: return "SEARCH";
        default:                    return "?";
    }
}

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
  MX_I2C2_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
  if (Motor_Start(&htim1) != HAL_OK)
  {
    while (1) { }
  }
  Encoder_Init();
  Encoder_InitLeft();
  LineFollow_Init(&hi2c1, &htim1);
  OLED_Init(&hi2c2);                 /* SSD1306：没接会自己跳过 */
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

      /* U8：开始，并清空记录 */
      key = (HAL_GPIO_ReadPin(KEY_START_GPIO_Port, KEY_START_Pin) == GPIO_PIN_RESET) ? 0U : 1U;
      if ((s_key_prev == 1U) && (key == 0U))
      {
        g_n = 0;
        g_full = 0;
        g_started = 1U;
        LineFollow_Start();

        /* 新的一次跑：清空切换记录、回到实时页 */
        s_oled_mode   = 0U;
        s_oled_sub    = 0U;
        s_oled_subcnt = 0U;
        s_hist_cnt    = 0U;
        s_hist_pos    = 0U;
        s_track_now   = (uint8_t)TRACK_NORMAL;
        s_track_last  = (uint8_t)TRACK_NORMAL;
        s_track_t0    = HAL_GetTick();
      }
      s_key_prev = key;

      /* U9：停止 */
      if (HAL_GPIO_ReadPin(KEY_STOP_GPIO_Port, KEY_STOP_Pin) == GPIO_PIN_RESET)
      {
        LineFollow_Stop();
        s_oled_mode = 1U;              /* 停车 → OLED 自动切到复盘页 */
      }

      now = HAL_GetTick();
      if ((now - s_t_last) >= CTRL_MS)
      {
        s_t_last = now;
        LineFollow_Update();

        TrackState track = LineFollow_GetTrackState();

        if (track == TRACK_RING_MERGE ||
    track == TRACK_RING_SPLIT ||
    track == TRACK_RING_ENTER)
        {
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port,
                              LED_STATUS_Pin, GPIO_PIN_RESET);
        }
        else
        {
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port,
                              LED_STATUS_Pin, GPIO_PIN_SET);
        }

        if ((g_n < REC_N) && (g_started != 0U))
        {
          g_raw[g_n] = LineFollow_GetRaw();
          g_err[g_n] = LineFollow_GetError();
          g_dl[g_n]  = Speed_GetLeftDuty();
          g_dr[g_n]  = Speed_GetRightDuty();
          g_ml[g_n]  = Speed_GetLeft();
          g_mr[g_n]  = Speed_GetRight();
          g_track[g_n] = (uint8_t)LineFollow_GetTrackState();
          g_state[g_n] = (uint8_t)LineFollow_GetState();
          g_n++;
          if (g_n >= REC_N)
          {
            g_full = 1U;
          }
        }

        /* ---------- 状态切换记录：每 10ms 查一次 ---------- */
        {
          uint8_t ts = (uint8_t)LineFollow_GetTrackState();

          if (ts != s_track_now)
          {
            uint32_t dur = now - s_track_t0;
            if (dur > 0xFFFFU) dur = 0xFFFFU;

            s_hist_state[s_hist_pos] = s_track_now;
            s_hist_ms[s_hist_pos]    = (uint16_t)dur;
            s_hist_pos = (uint8_t)((s_hist_pos + 1U) % HIST_N);
            if (s_hist_cnt < HIST_N) s_hist_cnt++;

            s_track_last = s_track_now;
            s_track_now  = ts;
            s_track_t0   = now;
          }
        }

        /* ---------- OLED：每 100ms 重建画面，每 10ms 刷 1 页 ---------- */
        if (OLED_IsReady())
        {
          char line[30];

          s_oled_cnt++;
          if (s_oled_cnt >= 10U)
          {
            s_oled_cnt = 0U;
            OLED_Clear();

            if (s_oled_mode == 0U)                     /* ===== 运行实时页 ===== */
            {
              s_oled_subcnt++;
              if (s_oled_subcnt >= 20U)                /* 每 2 秒换一次子页 */
              {
                s_oled_subcnt = 0U;
                s_oled_sub ^= 1U;
              }

              if (s_oled_sub == 0U)
              {
                uint8_t raw = LineFollow_GetRaw();
                char bits[9];
                uint8_t bi;

                for (bi = 0; bi < 8; bi++)
                  bits[bi] = ((uint8_t)(~raw) & (uint8_t)(0x80U >> bi)) ? '1' : '0';
                bits[8] = '\0';

                snprintf(line, sizeof(line), "%-11s %s",
                         track_name(s_track_now),
                         lfstate_name((uint8_t)LineFollow_GetState()));
                OLED_ShowString16(0U, 0U, line);

                snprintf(line, sizeof(line), "%s E:%d N:%d", bits,
                         (int)LineFollow_GetError(),
                         (int)LineFollow_GetBlackCount());
                OLED_ShowString16(0U, 2U, line);

                snprintf(line, sizeof(line), "SPD:%4d %4d",
                         (int)Speed_GetLeft(), (int)Speed_GetRight());
                OLED_ShowString16(0U, 4U, line);

                snprintf(line, sizeof(line), "PWM:%4d %4d",
                         (int)Speed_GetLeftDuty(), (int)Speed_GetRightDuty());
                OLED_ShowString16(0U, 6U, line);
              }
              else
              {
                snprintf(line, sizeof(line), "LAST: %s", track_name(s_track_last));
                OLED_ShowString16(0U, 0U, line);

                snprintf(line, sizeof(line), "TIME: %lu ms",
                         (unsigned long)(now - s_track_t0));
                OLED_ShowString16(0U, 2U, line);

                snprintf(line, sizeof(line), "ERR:%d CNT:%d",
                         (int)LineFollow_GetError(),
                         (int)LineFollow_GetBlackCount());
                OLED_ShowString16(0U, 4U, line);

                snprintf(line, sizeof(line), "HIST:%u", (unsigned)s_hist_cnt);
                OLED_ShowString16(0U, 6U, line);
              }
            }
            else                                       /* ===== 停车复盘页 ===== */
            {
              uint8_t nshow = (s_hist_cnt < 4U) ? s_hist_cnt : 4U;
              uint8_t k;

              for (k = 0U; k < nshow; k++)
              {
                uint8_t idx = (uint8_t)((s_hist_pos + HIST_N - nshow + k) % HIST_N);
                snprintf(line, sizeof(line), "%-11s%5ums",
                         track_name(s_hist_state[idx]), (unsigned)s_hist_ms[idx]);
                OLED_ShowString16(0U, (uint8_t)(k * 2U), line);
              }
              if (nshow == 0U)
                OLED_ShowString16(0U, 0U, "NO HISTORY");
            }
          }

          OLED_FlushPage(s_oled_page);
          s_oled_page = (uint8_t)((s_oled_page + 1U) & 7U);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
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
  * @brief I2C2 Initialization Function —— OLED（SSD1306），PB10=SCL PB11=SDA，400kHz
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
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
  htim1.Init.Prescaler = 8;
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
  __HAL_RCC_GPIOD_CLK_ENABLE();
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
