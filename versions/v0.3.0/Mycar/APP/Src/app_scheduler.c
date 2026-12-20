#include "app_scheduler.h"
#include "main.h"
#include "car_control.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_panel.h"
#include "car_race.h"
#include "race_encoder.h"
#include "race_io.h"

/* 每轮结束后等待 5 ms。OLED 有传输耗时，因此轮速和里程任务按实际毫秒数计算喵 */
#define APP_LOOP_DELAY_MS 5U

void AppScheduler_Init(void)
{
  /* 先准备灰度采样，把电机置于待机后启动 PWM，再配置按键和 OLED 喵 */
  CarGray_Init();
  CarMotor_Init();
  CarPanel_Init();
  CarRace_Init();
}

void AppScheduler_Run(void)
{
  /* 两个键同时按下时 PC7 优先，按住期间持续请求停车喵 */
  const uint8_t keys = CarPanel_ReadKeys();
  const uint32_t now = HAL_GetTick();
  RaceEncoder_Poll(now);
  RaceIO_Poll(now);
  static uint8_t race_screen;
  if (CarRace_Busy() || (car_test_command == CAR_STOP &&
      (car_test_active == CAR_STOP || race_screen) && race_mission != 0U)) {
    race_screen = 1U;
    CarRace_Run(now, keys);
    CarPanel_Show(car_test_active);
    CarPanel_ShowRace(race_elapsed_ms, (race_left_mm_s + race_right_mm_s) / 2,
                      race_state, race_fault, now);
    HAL_Delay(APP_LOOP_DELAY_MS);
    return;
  }
  if (race_screen) {
    race_screen = 0U;
    CarPanel_ClearRace();
  }
  if ((keys & CAR_PANEL_STOP) != 0U)
  {
    car_test_command = CAR_STOP;
  }
  else if ((keys & CAR_PANEL_SELECT) != 0U)
  {
    /* 试车模式沿用停车 → 直行 → 循迹 → 停车，切档后这一轮就执行喵 */
    car_test_command = (car_test_active == CAR_TRACK) ? CAR_STOP : car_test_active + 1U;
  }

  /* 先更新电机，再显示实际状态。循迹丢线退回停车时，屏幕也显示 STOP 喵 */
  CarControl_Update();
  CarPanel_Show(car_test_active);
  HAL_Delay(APP_LOOP_DELAY_MS);
}
