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
#include "car_panel.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 起步斜坡用时 400 ms。值越大，PWM 从零升到目标值越慢喵 */
#define CAR_TEST_RAMP_MS 400U
/* 单轮占空比上限，直行补偿和循迹差速计算后也受此限制喵 */
#define CAR_TEST_DUTY_MAX 35U
/* 循迹丢线先令 PWM 归零，持续 120 ms 仍无有效轨迹就退回 STOP 喵 */
#define CAR_TRACK_LOST_MS 120U
/* 黑线输出高电平填 1，低电平填 0。当前芯路城模块填 1 喵 */
#define CAR_GRAY_BLACK_LEVEL 1U
/* 探头按车头向前时的左到右接 PC0～PC5、PC8、PC9。换脚时也要改 Car_ReadLine 的位映射喵 */
#define CAR_GRAY_PINS (GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 | \
                       GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_8 | GPIO_PIN_9)
/* 电机朝后转时改对应侧的 SET 或 RESET。当前左右值对应现有电机接线喵 */
#define CAR_LEFT_FORWARD_IN1 GPIO_PIN_RESET
#define CAR_RIGHT_FORWARD_IN1 GPIO_PIN_SET

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;

/* USER CODE BEGIN PV */
/* 在 Keil Watch 中写入 0 停车、1 直行、2 循迹。停车键优先喵 */
volatile uint8_t car_test_command = CAR_STOP;
/* 两种行驶模式共用的基础 PWM，25 表示 25% 占空比。改车速从这里下手喵 */
volatile uint8_t car_test_duty_percent = 25U;
/* 【直行跑偏先改这里】数值加到左轮 PWM，单位是百分点，仅影响直行喵
 * 基础 25 搭配 -2 时，斜坡结束后左轮 23%、右轮 25% 喵
 * 还向右偏试 -3，改后向左偏试 -1。每次只调 1，在同一段平地复测喵
 * Watch 临时可调，复位会恢复该初值。要保存调好的值，改这一行再编译烧录喵 */
volatile int8_t car_straight_left_trim = 1;
/* Watch 可查看实际档位、原始引脚位、见黑位和轨迹有效标志喵 */
volatile uint8_t car_test_active = CAR_STOP;
volatile uint8_t car_gray_raw;
volatile uint8_t car_gray_mask;
volatile uint8_t car_line_valid;
static uint32_t car_test_started_at;
static uint32_t car_line_last_seen_at;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 先拉低 STBY 使驱动进入待机，再清空两个 PWM 输出和方向信号喵 */
static void Car_TestStop(void)
{
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_10 | GPIO_PIN_11,
                    GPIO_PIN_RESET);
  car_test_active = 0U;
}

static void Car_SetForward(uint16_t in1_pin, uint16_t in2_pin,
                           GPIO_PinState forward_in1)
{
  const GPIO_PinState opposite = (forward_in1 == GPIO_PIN_SET)
                                 ? GPIO_PIN_RESET : GPIO_PIN_SET;
  HAL_GPIO_WritePin(GPIOB, in1_pin, forward_in1);
  HAL_GPIO_WritePin(GPIOB, in2_pin, opposite);
}

static int32_t Car_ReadLine(void)
{
  /* 左侧为负，右侧为正。对见黑探头的权重求平均，估计黑线相对车头的位置喵 */
  static const int8_t weights[] = {-7, -5, -3, -1, 1, 3, 5, 7};
  const uint32_t levels = GPIOC->IDR;
  /* PC0～PC5 保留为位 0～5，PC8、PC9 移到位 6、7 喵 */
  const uint8_t raw = (uint8_t)((levels & 0x3FU) | ((levels >> 2) & 0xC0U));
  const uint8_t mask = CAR_GRAY_BLACK_LEVEL ? raw : (uint8_t)~raw;
  int32_t sum = 0;
  int32_t count = 0;

  for (uint8_t index = 0U; index < 8U; ++index)
  {
    if ((mask & (1U << index)) != 0U)
    {
      sum += weights[index];
      ++count;
    }
  }
  car_gray_raw = raw;
  car_gray_mask = mask;
  /* 无探头见黑或至少六路同时见黑时，判定没有可用于转向的单条窄线喵 */
  car_line_valid = (count > 0 && count < 6) ? 1U : 0U;
  return car_line_valid ? 3 * sum / count : 0;
}

static void Car_WriteDuty(int32_t left, int32_t right, uint32_t elapsed)
{
  /* TIM3_CH1 控制左轮，CH2 控制右轮。限幅后按 ARR+1 换算比较值，并加起步斜坡喵 */
  const uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  const uint32_t ramp = elapsed < CAR_TEST_RAMP_MS ? elapsed : CAR_TEST_RAMP_MS;
  const int32_t maximum = (int32_t)CAR_TEST_DUTY_MAX;
  left = left < 0 ? 0 : (left > maximum ? maximum : left);
  right = right < 0 ? 0 : (right > maximum ? maximum : right);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,
                        period * (uint32_t)left * ramp / (100U * CAR_TEST_RAMP_MS));
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2,
                        period * (uint32_t)right * ramp / (100U * CAR_TEST_RAMP_MS));
}

static void Car_TestUpdate(void)
{
  /* 即使停车也采样灰度，方便架空车轮检查探头顺序与黑白极性喵 */
  const uint8_t command = car_test_command;
  const int32_t steering = Car_ReadLine();
  if (command == CAR_STOP || command > CAR_TRACK)
  {
    if (car_test_active != CAR_STOP)
    {
      Car_TestStop();
    }
    if (command != CAR_STOP)
    {
      car_test_command = CAR_STOP;
    }
    return;
  }

  const uint32_t now = HAL_GetTick();
  if (command == CAR_TRACK && !car_line_valid)
  {
    /* 入循迹时就无有效线则直接停车。运行中短暂丢线先清 PWM，重新见线后缓起步喵 */
    if (car_test_active != CAR_TRACK || now - car_line_last_seen_at >= CAR_TRACK_LOST_MS)
    {
      Car_TestStop();
      car_test_command = CAR_STOP;
    }
    else
    {
      Car_WriteDuty(0, 0, 0U);
      car_test_started_at = now;
    }
    return;
  }

  if (command == CAR_TRACK)
  {
    car_line_last_seen_at = now;
  }
  if (car_test_active == CAR_STOP)
  {
    Car_SetForward(GPIO_PIN_0, GPIO_PIN_1, CAR_LEFT_FORWARD_IN1);
    Car_SetForward(GPIO_PIN_10, GPIO_PIN_11, CAR_RIGHT_FORWARD_IN1);
    car_test_started_at = now;
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
  }
  car_test_active = command;

  const int32_t requested = car_test_duty_percent;
  const int32_t duty = requested > (int32_t)CAR_TEST_DUTY_MAX
                     ? (int32_t)CAR_TEST_DUTY_MAX : requested;
  /* 线在右侧时加快左轮并减慢右轮。式中的 25 越小，循迹纠偏越强喵 */
  const int32_t correction = command == CAR_TRACK ? steering * duty / 25 : 0;
  const int32_t left_trim = (command == CAR_STRAIGHT && duty > 0)
                            ? car_straight_left_trim : 0;
  Car_WriteDuty(duty + correction + left_trim, duty - correction,
                now - car_test_started_at);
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
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  GPIO_InitTypeDef gray_gpio = {0};
  __HAL_RCC_GPIOC_CLK_ENABLE();
  gray_gpio.Pin = CAR_GRAY_PINS;
  gray_gpio.Mode = GPIO_MODE_INPUT;
  gray_gpio.Pull = CAR_GRAY_BLACK_LEVEL ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOC, &gray_gpio);
  Car_TestStop();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  CarPanel_Init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* PC7 按住就停车。PC6 每次按下依次切换停车、直行、循迹，并立即执行喵 */
    const uint8_t keys = CarPanel_ReadKeys();
    if ((keys & CAR_PANEL_STOP) != 0U)
    {
      car_test_command = CAR_STOP;
    }
    else if ((keys & CAR_PANEL_SELECT) != 0U)
    {
      car_test_command = (car_test_active == CAR_TRACK)
                         ? CAR_STOP : car_test_active + 1U;
    }
    Car_TestUpdate();
    CarPanel_Show(car_test_active);
    HAL_Delay(5U);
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 799;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12, GPIO_PIN_RESET);

  /*Configure GPIO pins : PB0 PB1 PB10 PB11
                           PB12 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11
                          |GPIO_PIN_12;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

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
  if (__HAL_RCC_GPIOB_IS_CLK_ENABLED())
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
  }
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
