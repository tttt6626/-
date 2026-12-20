#ifndef CAR_MOTOR_H
#define CAR_MOTOR_H

#include <stdint.h>

/* 常规任务与第三问分别限幅，45% 是 PWM 上限而不是实测车速喵 */
#define CAR_MOTOR_DUTY_MAX 35U
#define CAR_MOTOR_VARIABLE_DUTY_MAX 45U
#define CAR_MOTOR_BOOST_DUTY_MAX 50U

void CarMotor_Init(void);
void CarMotor_Disable(void);
void CarMotor_Stop(void);
void CarMotor_EnableForward(void);
void CarMotor_SetVariableLimit(uint8_t enabled);
void CarMotor_SetBoostLimit(void);
uint8_t CarMotor_GetDutyLimit(void);
void CarMotor_WriteDuty(int32_t left, int32_t right, uint32_t elapsed_ms);

#endif
