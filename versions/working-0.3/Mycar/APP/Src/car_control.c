#include "car_control.h"
#include "main.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_profile.h"
#include "race_encoder.h"

/* 单车试验终点减速：从本次进入循迹时起算，里程 4900 mm 开始降速喵 */
#define BENCH_SLOW_START_MM 4900
#define BENCH_STOP_MM 5447
#define BENCH_FINAL_DUTY 18
static int32_t bench_start_mm;

/* 我在循迹丢线时立即清零 PWM，并等待最多 120 ms。持续丢线时我切回停车喵 */
#define CAR_TRACK_LOST_MS 120U
/* 我用这个分母调循迹纠偏幅度。分母越小，左右轮的占空比差越大喵 */
#define CAR_TRACK_STEERING_DIVISOR 25

/* 我在 Watch 写入 0、1、2 分别请求停车、直行、循迹。实际状态由控制逻辑写入 active 喵 */
volatile uint8_t car_test_command = CAR_STOP;
volatile uint8_t car_test_active = CAR_STOP;
/* 我从这里调整直行和循迹共用的基础 PWM。25 表示 25% 占空比喵 */
volatile uint8_t car_test_duty_percent = 33U;
/* 左轮补偿以百分点计。向右偏时每次减 1，向左偏时每次加 1 喵
 * Watch 可临时调试，确认后的数值写回本车 car_profile.h 再烧录喵 */
volatile int8_t car_straight_left_trim = CAR_PROFILE_STRAIGHT_TRIM;

static uint32_t drive_started_at;
static uint32_t line_last_seen_at;

static void CarControl_Stop(void)
{
  /* 我同时更新输出、实际状态和命令，停车后需要新的切档操作才会起步喵 */
  CarMotor_Stop();
  car_test_active = CAR_STOP;
  car_test_command = CAR_STOP;
}

void CarControl_Update(void)
{
  const uint8_t command = car_test_command;
  /* 我在停车时也更新灰度，方便用 Watch 对照探头顺序和极性喵 */
  const int32_t steering = CarGray_ReadSteering();
  if (command == CAR_STOP || command > CAR_TRACK)
  {
    if (car_test_active != CAR_STOP)
    {
      CarControl_Stop();
    }
    else if (command != CAR_STOP)
    {
      car_test_command = CAR_STOP;
    }
    return;
  }

  const uint32_t now = HAL_GetTick();
  if (command == CAR_TRACK && car_test_active != CAR_TRACK) {
    bench_start_mm = race_distance_mm;
  }
  const int32_t bench_distance = race_distance_mm - bench_start_mm;
  if (command == CAR_TRACK && RaceEncoder_Ready() && bench_distance >= BENCH_STOP_MM) {
    CarControl_Stop();
    return;
  }
  if (command == CAR_TRACK && !car_line_valid)
  {
    /* 我进入循迹前先检查黑线。已经在循迹时，短暂丢线先清 PWM，并重置起步斜坡喵 */
    if (car_test_active != CAR_TRACK || now - line_last_seen_at >= CAR_TRACK_LOST_MS)
    {
      CarControl_Stop();
    }
    else
    {
      CarMotor_WriteDuty(0, 0, 0U);
      drive_started_at = now;
    }
    return;
  }

  if (command == CAR_TRACK)
  {
    line_last_seen_at = now;
  }
  if (car_test_active == CAR_STOP)
  {
    drive_started_at = now;
    CarMotor_EnableForward();
  }
  car_test_active = command;

  /* 我在线偏右时给左轮加 PWM、给右轮减 PWM。直行时我只使用左轮补偿喵 */
  const int32_t requested_duty = car_test_duty_percent;
  const int32_t max_duty = (int32_t)CAR_MOTOR_DUTY_MAX;
  int32_t duty = requested_duty > max_duty ? max_duty : requested_duty;
  if (command == CAR_TRACK && RaceEncoder_Ready() && bench_distance >= BENCH_SLOW_START_MM && duty > BENCH_FINAL_DUTY) {
    duty = BENCH_FINAL_DUTY + (duty - BENCH_FINAL_DUTY) * (BENCH_STOP_MM - bench_distance) / (BENCH_STOP_MM - BENCH_SLOW_START_MM);
  }
  const int32_t correction = command == CAR_TRACK ? steering * duty / CAR_TRACK_STEERING_DIVISOR : 0;
  const int32_t left_trim = command == CAR_STRAIGHT && duty > 0 ? car_straight_left_trim : 0;
  CarMotor_WriteDuty(duty + correction + left_trim, duty - correction, now - drive_started_at);
}
