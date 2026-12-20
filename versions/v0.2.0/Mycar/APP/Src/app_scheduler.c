#include "app_scheduler.h"
#include "main.h"
#include "car_control.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_panel.h"

/* 我沿用原来每轮结束后等待 5 ms 的节奏。OLED 有传输耗时，所以这不是固定 200 Hz 喵 */
#define APP_LOOP_DELAY_MS 5U

void AppScheduler_Init(void)
{
  /* 我先准备灰度采样，把电机置于待机后启动 PWM，再配置按键和 OLED 喵 */
  CarGray_Init();
  CarMotor_Init();
  CarPanel_Init();
}

void AppScheduler_Run(void)
{
  /* 我先读停车键。两个键同时按下时，PC7 优先，按住期间持续请求停车喵 */
  const uint8_t keys = CarPanel_ReadKeys();
  if ((keys & CAR_PANEL_STOP) != 0U)
  {
    car_test_command = CAR_STOP;
  }
  else if ((keys & CAR_PANEL_SELECT) != 0U)
  {
    /* 我按实际状态循环切档。停车 → 直行 → 循迹 → 停车，切档后这一轮就执行喵 */
    car_test_command = (car_test_active == CAR_TRACK) ? CAR_STOP : car_test_active + 1U;
  }

  /* 我先更新电机，再把实际状态交给屏幕。循迹因丢线退回停车时，屏幕也显示 STOP 喵 */
  CarControl_Update();
  CarPanel_Show(car_test_active);
  HAL_Delay(APP_LOOP_DELAY_MS);
}
