#ifndef CAR_MOTOR_H
#define CAR_MOTOR_H

#include <stdint.h>

/* 我让控制层和驱动层共用同一个单轮 PWM 上限喵 */
#define CAR_MOTOR_DUTY_MAX 35U

void CarMotor_Init(void);
void CarMotor_Disable(void);
void CarMotor_Stop(void);
void CarMotor_EnableForward(void);
void CarMotor_WriteDuty(int32_t left, int32_t right, uint32_t elapsed_ms);

#endif
