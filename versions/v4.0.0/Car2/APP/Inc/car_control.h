#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdint.h>

/* 我用这些值同时表示工作状态和 Keil Watch 里的命令喵 */
typedef enum
{
  CAR_STOP = 0,
  CAR_STRAIGHT,
  CAR_TRACK
} CarMode;

extern volatile uint8_t car_test_command;
extern volatile uint8_t car_test_active;

/* 我读取命令和灰度，计算这一轮的电机输出喵 */
void CarControl_Update(void);
void CarControl_SetIntercept(uint8_t enabled);
void CarControl_SetEarlyMarkPass(uint8_t enabled);
void CarControl_SetOuterTest(uint8_t enabled);

#endif
