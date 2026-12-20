#include "car_motor.h"
#include "main.h"
#include "car_profile.h"

/* 我复用 CubeMX 配置的 TIM3。PA6/CH1 接左轮 PWMA，PA7/CH2 接右轮 PWMB 喵 */
extern TIM_HandleTypeDef htim3;

/* 我把起步斜坡设为 400 ms。增大这个值时，PWM 从零升到目标的速度更慢喵 */
#define CAR_MOTOR_RAMP_MS 400U

void CarMotor_Disable(void)
{
  /* 我只清 STBY。时钟初始化失败时 TIM3 可能尚未就绪，所以这里不访问 TIM3 喵 */
  if (__HAL_RCC_GPIOB_IS_CLK_ENABLED())
  {
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
  }
}

void CarMotor_Stop(void)
{
  /* 我先让 TB6612 待机，再清 PWM 和方向引脚，下一次起步从零开始喵 */
  CarMotor_Disable();
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0U);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0U);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_10 | GPIO_PIN_11,
                    GPIO_PIN_RESET);
}

void CarMotor_Init(void)
{
  /* 我在 STBY 低电平时启动定时器，两个 PWM 通道此时都输出零占空比喵 */
  CarMotor_Stop();
  if (HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1) != HAL_OK ||
      HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void CarMotor_SetForwardPair(uint16_t in1, uint16_t in2, GPIO_PinState level)
{
  /* 我给同一侧的 IN1 和 IN2 写入相反电平，选定该侧的前进方向喵 */
  HAL_GPIO_WritePin(GPIOB, in1, level);
  HAL_GPIO_WritePin(GPIOB, in2, level == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

void CarMotor_EnableForward(void)
{
  /* 我先设方向再抬高 STBY。左路方向接 PB0/PB1，右路接 PB10/PB11，STBY 接 PB12 喵 */
  CarMotor_SetForwardPair(GPIO_PIN_0, GPIO_PIN_1, CAR_PROFILE_LEFT_IN1);
  CarMotor_SetForwardPair(GPIO_PIN_10, GPIO_PIN_11, CAR_PROFILE_RIGHT_IN1);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);
}

static uint8_t motor_duty_limit = CAR_MOTOR_DUTY_MAX;

void CarMotor_SetVariableLimit(uint8_t enabled)
{
  motor_duty_limit = enabled ? CAR_MOTOR_VARIABLE_DUTY_MAX : CAR_MOTOR_DUTY_MAX;
}

uint8_t CarMotor_GetDutyLimit(void)
{
  return motor_duty_limit;
}

/* 仅由迫近起步段调用，离开起步段后由调度器恢复常规限幅喵 */
void CarMotor_SetBoostLimit(void)
{
  motor_duty_limit = CAR_MOTOR_BOOST_DUTY_MAX;
}

void CarMotor_WriteDuty(int32_t left, int32_t right, uint32_t elapsed_ms)
{
  const uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1U;
  const uint32_t ramp = elapsed_ms < CAR_MOTOR_RAMP_MS ? elapsed_ms : CAR_MOTOR_RAMP_MS;
  const int32_t maximum = motor_duty_limit;

  /* 每侧先按当前任务限幅，再乘起步进度；负值只会让该轮 PWM 归零喵 */
  left = left < 0 ? 0 : (left > maximum ? maximum : left);
  right = right < 0 ? 0 : (right > maximum ? maximum : right);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1,
                        period * (uint32_t)left * ramp / (100U * CAR_MOTOR_RAMP_MS));
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2,
                        period * (uint32_t)right * ramp / (100U * CAR_MOTOR_RAMP_MS));
}
