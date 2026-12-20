#ifndef CAR_CONTROL_H
#define CAR_CONTROL_H

#include <stdint.h>

/* 普通循迹、变速和迫近的撤驱动目标统一为 5497 mm；超领和逼近另有结束条件喵 */
#define CAR_CONTROL_BASE_STOP_MM 5497
#define CAR_CONTROL_CLOSE_STOP_MM 5497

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
void CarControl_SetCloseIn(uint8_t enabled);
void CarControl_SetIntercept(uint8_t enabled);
void CarControl_SetVariableTrack(uint8_t enabled);
void CarControl_SetInnerTest(uint8_t enabled);
extern volatile uint8_t car_inner_test_done;

#endif
