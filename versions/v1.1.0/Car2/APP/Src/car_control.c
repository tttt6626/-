#include "car_control.h"
#include "main.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_profile.h"
#include "race_encoder.h"

/* 分岔窗口仍以 A 点为基准，启动时的总里程由任务调度器清零喵 */
#define BENCH_FORK_IN_MM 180
#define BENCH_FORK_OUT_MM 350
/* 单车超领测试第二次分岔起点实测约 6410 mm，暂设宽一点的观察窗口喵 */
#define SECOND_FORK_IN_MM 6350
#define SECOND_FORK_OUT_MM 6750
#define FINISH_MARK_ARM_MM 4000
#define START_MARK_PASS_MS 300U
#define START_MARK_PASS_MM 80
#define START_MARK_DUTY_MAX 25
/* 第一圈 A 点重新实测在 6123 mm；仅独立测试允许在此窗口增加跨线余量喵 */
#define FIRST_A_IN_MM 5950
#define FIRST_A_OUT_MM 6300
#define FIRST_A_PASS_MS 600U
#define FIRST_A_PASS_MM 140
/* 单车第二圈终点实测约 11100 mm，提前降速，漏读标记时按里程兜底停车喵 */
#define TEST_FINISH_SLOW_MM 10500
#define TEST_FINISH_LIMIT_MM 11100
#define TEST_FINISH_DUTY 18
/* 跟随时从 A 点后方发车；将实测的起跑参考点到 A 点距离写在这里喵 */
volatile int32_t race_v1_car2_a_offset_mm = 400;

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
static uint32_t mark_started_at;
static int32_t mark_started_mm;
static uint8_t passing_mark;
volatile uint8_t car2_finish_mark;
static uint8_t outer_test;

/* 独立外圈测试从 A 点起算，原跟车起点偏移与停车条件保持不变喵 */
void CarControl_SetOuterTest(uint8_t enabled)
{
  outer_test = enabled;
  passing_mark = 0U;
  car2_finish_mark = 0U;
}

static void CarControl_Stop(void)
{
  /* 我同时更新输出、实际状态和命令，停车后需要新的切档操作才会起步喵 */
  CarMotor_Stop();
  passing_mark = 0U;
  car_test_active = CAR_STOP;
  car_test_command = CAR_STOP;
}

void CarControl_Update(void)
{
  const uint8_t command = car_test_command;
  car2_finish_mark = 0U;
  /* 我在停车时也更新灰度，方便用 Watch 对照探头顺序和极性喵 */
  /* 用任务里程而非最近一次电机起步里程，短暂停车不会把 B 点窗口重新归零喵 */
  const int32_t track_mm = race_distance_mm - (outer_test ? 0 : race_v1_car2_a_offset_mm);
  /* 分岔窗口内优先选实际右侧连续黑线，离开窗口后恢复普通循迹喵 */
  int8_t branch = 0;
  if (command == CAR_TRACK && RaceEncoder_Ready()) {
    if (track_mm >= BENCH_FORK_IN_MM && track_mm <= (outer_test ? 500 : BENCH_FORK_OUT_MM)) {
      branch = 1;
    } else if (outer_test && track_mm >= SECOND_FORK_IN_MM && track_mm <= SECOND_FORK_OUT_MM) {
      branch = -1;
    }
  }
  int32_t steering = CarGray_ReadBranch(branch);
  /* 独立测试的外圈窗口只对已有右侧黑线加强纠偏，不在全白时盲转喵 */
  const uint8_t prefer_right = outer_test && branch > 0 && car_line_valid && (car_gray_mask & 0xE0U);
  const uint8_t prefer_left = outer_test && branch < 0 && car_line_valid && (car_gray_mask & 0x07U);
  if (prefer_right && steering < 10) { steering = 10; }
  if (prefer_left && steering > -10) { steering = -10; }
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
  if (outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      race_distance_mm >= TEST_FINISH_LIMIT_MM) {
    /* 漏读全黑时仍停止，但不报告为成功识别终点喵 */
    CarControl_Stop();
    return;
  }
  if (command == CAR_TRACK && car_gray_mask == 0xFFU && RaceEncoder_Ready())
  {
    if (race_distance_mm >= (outer_test ? 8000 : FINISH_MARK_ARM_MM))
    {
      /* 只在本次任务走够里程后，把八路全黑作为正常到点停车喵 */
      car2_finish_mark = 1U;
      CarControl_Stop();
      return;
    }
    if (car_test_active == CAR_TRACK || outer_test)
    {
      if (!passing_mark)
      {
        passing_mark = 1U;
        mark_started_at = now;
        mark_started_mm = race_distance_mm;
      }
      /* 全黑无方向信息，以不超过跟车请求的低占空比直过；一直全黑仍停车喵 */
      const uint8_t first_a = outer_test && mark_started_mm >= FIRST_A_IN_MM &&
          mark_started_mm <= FIRST_A_OUT_MM && race_distance_mm <= FIRST_A_OUT_MM;
      const uint32_t pass_ms = first_a ? FIRST_A_PASS_MS : START_MARK_PASS_MS;
      const int32_t pass_mm = first_a ? FIRST_A_PASS_MM : START_MARK_PASS_MM;
      if (now - mark_started_at < pass_ms &&
          race_distance_mm - mark_started_mm < pass_mm)
      {
        const int32_t request = car_test_duty_percent;
        const int32_t duty = request < START_MARK_DUTY_MAX ? request : START_MARK_DUTY_MAX;
        if (car_test_active == CAR_STOP) {
          drive_started_at = now;
          CarMotor_EnableForward();
          car_test_active = CAR_TRACK;
        }
        line_last_seen_at = now;
        CarMotor_WriteDuty(duty, duty, now - drive_started_at);
        return;
      }
    }
    CarControl_Stop();
    return;
  }
  passing_mark = 0U;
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
  const int32_t max_duty = CarMotor_GetDutyLimit();
  int32_t duty = requested_duty > max_duty ? max_duty : requested_duty;
  if (outer_test && branch != 0 && duty > 24) { duty = 24; }
  if (outer_test && race_distance_mm >= TEST_FINISH_SLOW_MM && duty > TEST_FINISH_DUTY) {
    duty = TEST_FINISH_DUTY + (duty - TEST_FINISH_DUTY) *
        (TEST_FINISH_LIMIT_MM - race_distance_mm) / (TEST_FINISH_LIMIT_MM - TEST_FINISH_SLOW_MM);
  }
  const int32_t correction = command == CAR_TRACK ? steering * duty / ((prefer_right || prefer_left) ? 18 : CAR_TRACK_STEERING_DIVISOR) : 0;
  const int32_t left_trim = command == CAR_STRAIGHT && duty > 0 ? car_straight_left_trim : 0;
  CarMotor_WriteDuty(duty + correction + left_trim, duty - correction, now - drive_started_at);
}
