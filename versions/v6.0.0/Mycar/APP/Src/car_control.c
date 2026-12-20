#include "car_control.h"
#include "main.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_profile.h"
#include "race_encoder.h"
#include "overtake_v4.h"

/* 单车试验终点减速：从本次进入循迹时起算，里程 4900 mm 开始降速喵 */
#define BENCH_SLOW_START_MM 4900
#define BENCH_FINAL_DUTY 18
static int32_t bench_start_mm;
static uint8_t close_in_mode;

void CarControl_SetCloseIn(uint8_t enabled)
{
  close_in_mode = enabled;
}

#define INNER_FORK_MIN_LEFT_STEERING (-10)
#define INNER_FORK_STEERING_DIVISOR 18
/* 超领指定区间使用 40% 基础 PWM，找线和停车分支仍优先喵 */
#define PASS_BOOST_IN_MM 2000
#define PASS_BOOST_OUT_MM 2999
#define PASS_LATE_BOOST_IN_MM 5500
#define PASS_LATE_BOOST_OUT_MM 7000
#define PASS_BOOST_DUTY 40
#define INNER_FINISH_MM 8000
/* 起步标记区按本次任务里程判断，至少五路见黑就按当前基础 PWM 直行通过喵 */
#define START_BLACK_PASS_OUT_MM 500
#define START_BLACK_PASS_MIN_CHANNELS 5U

static uint8_t StartBlackMarker(uint8_t mask)
{
  /* 统计八路原始见黑位，不受分岔选中的探头组影响喵 */
  for (uint8_t count = 0U; mask != 0U; ++count) {
    mask &= (uint8_t)(mask - 1U);
    if (count + 1U == START_BLACK_PASS_MIN_CHANNELS) { return 1U; }
  }
  return 0U;
}
#define INNER_MARK_MAX_MS 300U
#define INNER_MARK_MAX_MM 80
/* D 点在约 1578 mm 出现全黑，仅在合流窗口内增加低速跨线余量喵 */
#define INNER_MERGE_IN_MM 1450
#define INNER_MERGE_OUT_MM 1900
#define INNER_MERGE_DUTY 22
#define INNER_MERGE_PASS_MS 600U
#define INNER_MERGE_PASS_MM 140
static uint8_t inner_test, passing_mark;
static uint32_t mark_started_at;
static int32_t mark_started_mm;
volatile uint8_t car_inner_test_done;

void CarControl_SetInnerTest(uint8_t enabled)
{
  inner_test = enabled;
  passing_mark = 0U;
  car_inner_test_done = 0U;
}

/* 所有循迹任务行驶中遇八路全白时，用单轮向左找线；其他无效图样沿用原保护喵 */
#define CAR_TRACK_LOST_MS 120U
#define CAR_WHITE_SEARCH_RIGHT_DUTY 32
#define INTERCEPT_SEARCH_RIGHT_DUTY 28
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
static uint8_t intercept_mode, intercept_had_track, variable_track;

void CarControl_SetVariableTrack(uint8_t enabled)
{
  variable_track = enabled;
}

void CarControl_SetIntercept(uint8_t enabled)
{
  intercept_mode = enabled;
  intercept_had_track = 0U;
}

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
  if (intercept_mode && car_test_active == CAR_TRACK) { intercept_had_track = 1U; }
  /* 我在停车时也更新灰度，方便用 Watch 对照探头顺序和极性喵 */
  int8_t branch = 0;
  if (command == CAR_TRACK && RaceEncoder_Ready()) {
    if (inner_test) {
      branch = Pass_Branch(CAR_PROFILE_ROLE, race_distance_mm);
      if (branch == 1) { branch = CAR_GRAY_PREFER_CENTER; }
    /* 这些任务经过起步分岔时优先跟车头中央的线，不加左右偏置喵 */
    } else if ((close_in_mode || intercept_mode || variable_track) &&
               race_distance_mm >= PASS_CAR1_B1_IN_MM &&
               race_distance_mm <= PASS_CAR1_B1_OUT_MM) {
      branch = CAR_GRAY_PREFER_CENTER;
    }
  }
  int32_t steering = CarGray_ReadBranch(branch);
  /* 只有确实看到左侧探头的黑线才加强左转，不能把全白误认为分岔喵 */
  const uint8_t prefer_left = branch < 0 && car_line_valid && (car_gray_mask & 0x07U);
  if (prefer_left && steering > INNER_FORK_MIN_LEFT_STEERING) {
    steering = INNER_FORK_MIN_LEFT_STEERING;
  }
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
  const int32_t stop_mm = close_in_mode ? CAR_CONTROL_CLOSE_STOP_MM : CAR_CONTROL_BASE_STOP_MM;
  const uint8_t boost_zone = inner_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      ((race_distance_mm >= PASS_BOOST_IN_MM && race_distance_mm <= PASS_BOOST_OUT_MM) ||
       (race_distance_mm >= PASS_LATE_BOOST_IN_MM && race_distance_mm <= PASS_LATE_BOOST_OUT_MM));
  /* 常规上限为 35%，仅在提速段放宽，保留循迹差速的输出余量喵 */
  if (inner_test) { CarMotor_SetVariableLimit(boost_zone); }
  const uint8_t merge_wide = inner_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      race_distance_mm >= INNER_MERGE_IN_MM && race_distance_mm <= INNER_MERGE_OUT_MM &&
      car_gray_mask != 0U && !car_line_valid && car_test_active == CAR_TRACK;
  if (!inner_test && command == CAR_TRACK && RaceEncoder_Ready() && bench_distance >= stop_mm) {
    CarControl_Stop();
    return;
  }
  if (command == CAR_TRACK && RaceEncoder_Ready() && race_distance_mm >= 0 &&
      race_distance_mm <= START_BLACK_PASS_OUT_MM && StartBlackMarker(car_gray_mask)) {
    /* 宽黑标记按相同基础 PWM 直过；保留原起步斜坡和上层停车指令喵 */
    if (car_test_active == CAR_STOP) {
      drive_started_at = now;
      CarMotor_EnableForward();
    }
    car_test_active = CAR_TRACK;
    line_last_seen_at = now;
    passing_mark = 0U;
    const int32_t limit = CarMotor_GetDutyLimit();
    const int32_t requested = car_test_duty_percent;
    const int32_t duty = inner_test ? Pass_Duty(race_left_mm_s, race_right_mm_s, limit) :
        (requested < limit ? requested : limit);
    CarMotor_WriteDuty(duty, duty, now - drive_started_at);
    return;
  }
  if (inner_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      (car_gray_mask == 0xFFU || merge_wide)) {
    if (race_distance_mm >= INNER_FINISH_MM) {
      car_inner_test_done = 1U;
      CarControl_Stop();
      return;
    }
    /* 前段全黑允许短距离通过，持续全黑仍撤驱动，不放宽全白丢线保护喵 */
    if (!passing_mark) {
      passing_mark = 1U;
      mark_started_at = now;
      mark_started_mm = race_distance_mm;
    }
    const uint8_t merge_pass = mark_started_mm >= INNER_MERGE_IN_MM &&
        mark_started_mm <= INNER_MERGE_OUT_MM && race_distance_mm <= INNER_MERGE_OUT_MM;
    const uint32_t pass_ms = merge_pass ? INNER_MERGE_PASS_MS : INNER_MARK_MAX_MS;
    const int32_t pass_mm = merge_pass ? INNER_MERGE_PASS_MM : INNER_MARK_MAX_MM;
    if (now - mark_started_at >= pass_ms || race_distance_mm - mark_started_mm >= pass_mm) {
      CarControl_Stop();
      return;
    }
    if (car_test_active == CAR_STOP) {
      drive_started_at = now;
      CarMotor_EnableForward();
    }
    car_test_active = CAR_TRACK;
    line_last_seen_at = now;
    const int32_t mark_duty = Pass_Duty(race_left_mm_s, race_right_mm_s, INNER_MERGE_DUTY);
    CarMotor_WriteDuty(mark_duty, mark_duty, now - drive_started_at);
    return;
  }
  passing_mark = 0U;
  if (command == CAR_TRACK && car_gray_mask == 0U &&
      (car_test_active == CAR_TRACK || intercept_had_track)) {
    /* 逼近已循过线才允许恢复搜索，避免起步全白时盲走喵 */
    if (car_test_active == CAR_STOP) {
      drive_started_at = now;
      CarMotor_EnableForward();
      car_test_active = CAR_TRACK;
    }
    int32_t right = intercept_mode ? INTERCEPT_SEARCH_RIGHT_DUTY : car_test_duty_percent;
    if (right > CAR_WHITE_SEARCH_RIGHT_DUTY) { right = CAR_WHITE_SEARCH_RIGHT_DUTY; }
    if (!inner_test && bench_distance >= BENCH_SLOW_START_MM && right > BENCH_FINAL_DUTY) {
      right = BENCH_FINAL_DUTY;
    }
    CarMotor_WriteDuty(0, right, now - drive_started_at);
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
  const int32_t max_duty = CarMotor_GetDutyLimit();
  int32_t duty = requested_duty > max_duty ? max_duty : requested_duty;
  if (inner_test) {
    duty = boost_zone ? PASS_BOOST_DUTY : Pass_Duty(race_left_mm_s, race_right_mm_s, max_duty);
  }
  if (!inner_test && command == CAR_TRACK && RaceEncoder_Ready() && bench_distance >= BENCH_SLOW_START_MM && duty > BENCH_FINAL_DUTY) {
    duty = BENCH_FINAL_DUTY + (duty - BENCH_FINAL_DUTY) * (stop_mm - bench_distance) / (stop_mm - BENCH_SLOW_START_MM);
  }
  const int32_t divisor = prefer_left ? INNER_FORK_STEERING_DIVISOR : CAR_TRACK_STEERING_DIVISOR;
  const int32_t correction = command == CAR_TRACK ? steering * duty / divisor : 0;
  const int32_t left_trim = command == CAR_STRAIGHT && duty > 0 ? car_straight_left_trim : 0;
  CarMotor_WriteDuty(duty + correction + left_trim, duty - correction, now - drive_started_at);
}
