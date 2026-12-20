#include "main.h"
#include "race_encoder.h"
#include "car_profile.h"

/* 保持为 0 也能看原始计数。实测每轮转一圈的四倍频计数和滚动周长后再填值喵 */
volatile uint16_t race_left_cpr = CAR_PROFILE_LEFT_CPR, race_right_cpr = CAR_PROFILE_RIGHT_CPR;
volatile uint16_t race_left_circ_mm = CAR_PROFILE_LEFT_CIRC_MM, race_right_circ_mm = CAR_PROFILE_RIGHT_CIRC_MM;
/* 向前推车时两轮计数都应增加；某侧递减就在本车 car_profile.h 将该侧符号取反喵 */
volatile int8_t race_left_sign = CAR_PROFILE_LEFT_SIGN, race_right_sign = CAR_PROFILE_RIGHT_SIGN;
volatile int32_t race_left_counts, race_right_counts;
volatile int32_t race_left_mm_s, race_right_mm_s, race_distance_mm;

static TIM_HandleTypeDef left_timer, right_timer;
static uint16_t last_left, last_right;
static uint8_t encoder_ok;
static uint32_t last_sample_at;
static int32_t trip_left, trip_right;

static HAL_StatusTypeDef InitTimer(TIM_HandleTypeDef *timer, TIM_TypeDef *instance)
{
  TIM_Encoder_InitTypeDef config = {0};
  timer->Instance = instance;
  timer->Init.Period = 0xFFFFU;
  config.EncoderMode = TIM_ENCODERMODE_TI12;
  config.IC1Polarity = TIM_ICPOLARITY_RISING;
  config.IC2Polarity = TIM_ICPOLARITY_RISING;
  config.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  config.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  config.IC1Filter = 4U;
  config.IC2Filter = 4U;
  if (HAL_TIM_Encoder_Init(timer, &config) != HAL_OK) { return HAL_ERROR; }
  return HAL_TIM_Encoder_Start(timer, TIM_CHANNEL_ALL);
}

void RaceEncoder_Init(void)
{
  GPIO_InitTypeDef gpio = {0};
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_TIM2_CLK_ENABLE(); __HAL_RCC_TIM4_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &gpio);
  gpio.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Alternate = GPIO_AF2_TIM4;
  HAL_GPIO_Init(GPIOB, &gpio);
  encoder_ok = InitTimer(&left_timer, TIM2) == HAL_OK && InitTimer(&right_timer, TIM4) == HAL_OK;
  last_sample_at = HAL_GetTick();
}

uint8_t RaceEncoder_Ready(void)
{
  return encoder_ok && race_left_cpr && race_right_cpr && race_left_circ_mm && race_right_circ_mm;
}

void RaceEncoder_ZeroTrip(void)
{
  trip_left = race_left_counts;
  trip_right = race_right_counts;
  race_distance_mm = 0;
}

void RaceEncoder_Poll(uint32_t now)
{
  const uint32_t dt = now - last_sample_at;
  if (!encoder_ok || dt < 20U) { return; }
  last_sample_at = now;
  const uint16_t left = (uint16_t)TIM2->CNT;
  const uint16_t right = (uint16_t)TIM4->CNT;
  /* 两次采样之间不超过半个计数范围时，有符号差值能正确处理回卷喵 */
  const int32_t dl = (int16_t)(uint16_t)(left - last_left) * (race_left_sign < 0 ? -1 : 1);
  const int32_t dr = (int16_t)(uint16_t)(right - last_right) * (race_right_sign < 0 ? -1 : 1);
  last_left = left; last_right = right;
  race_left_counts += dl; race_right_counts += dr;
  if (!RaceEncoder_Ready()) { return; }
  const int32_t vl = (int32_t)((int64_t)dl * race_left_circ_mm * 1000 / race_left_cpr / dt);
  const int32_t vr = (int32_t)((int64_t)dr * race_right_circ_mm * 1000 / race_right_cpr / dt);
  race_left_mm_s = (race_left_mm_s * 2 + vl) / 3;
  race_right_mm_s = (race_right_mm_s * 2 + vr) / 3;
  race_distance_mm = (int32_t)(((int64_t)(race_left_counts - trip_left) * race_left_circ_mm / race_left_cpr +
                               (int64_t)(race_right_counts - trip_right) * race_right_circ_mm / race_right_cpr) / 2);
}
