#include "car_control.h"
#include "main.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_profile.h"
#include "race_encoder.h"
#include "overtake_v4.h"

/* 分岔窗口仍以 A 点为基准，启动时的总里程由任务调度器清零喵 */
#define BENCH_FORK_IN_MM 180
#define BENCH_FORK_OUT_MM 350
/* 逼停的起步直行窗按本次任务里程判断，不用跟车起点偏移喵 */
#define INTERCEPT_STRAIGHT_OUT_MM 700
/* 车二首圈选内圈时加强左侧跟踪，不改变第二圈的外圈选线喵 */
#define PASS_B1_MIN_LEFT_STEERING (-18)
#define PASS_B1_LEFT_STEERING_DIVISOR 13
/* 超领首处分岔附近用固定基础占空比，找线和宽黑放行仍走原来的低速分支喵 */
#define PASS_B1_PWM_IN_MM 500
#define PASS_B1_PWM_OUT_MM 1000
#define PASS_B1_PWM_DUTY 37
/* 从 1000 mm 起接续提速，仍保留循迹差速和原有保护喵 */
#define PASS_B1_FAST_OUT_MM 2500
#define PASS_B1_FAST_DUTY 40
#define FINISH_MARK_ARM_MM 4000
/* 起步放行至少五路见黑的标记，按本车累计里程判断，不使用到 A 点的偏移喵 */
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
#define START_MARK_PASS_MS 300U
#define START_MARK_PASS_MM 80
#define START_MARK_DUTY_MAX 25
/* 匀速和变速档共享前段宽黑标记窗口；仅在此区放宽通过时限和距离喵 */
#define VARIABLE_MARK_IN_MM 350
#define VARIABLE_MARK_OUT_MM 700
#define VARIABLE_MARK_PASS_MS 850U
#define VARIABLE_MARK_PASS_MM 140
/* 首圈改走内圈，第二圈入口 A 点的宽黑窗口按已有圈长差提前，待实车复测喵 */
#define FIRST_A_IN_MM 5100
#define FIRST_A_OUT_MM 5550
#define FIRST_A_PASS_MS 850U
#define FIRST_A_PASS_MM 180
/* 第二圈在 7496 和 7655 mm 均遇到宽黑，提前覆盖标记前缘且不越过终点识别门槛喵 */
#define SECOND_WIDE_IN_MM 7300
#define SECOND_WIDE_OUT_MM 7950
#define SECOND_WIDE_PASS_MS 1200U
#define SECOND_WIDE_PASS_MM 220
/* 漏读终点时按累计里程兜底，退出前不按里程改变巡航速度喵 */
#define TEST_FINISH_LIMIT_MM 11100
/* 跟随时从 A 点后方发车；将实测的起跑参考点到 A 点距离写在这里喵 */
volatile int32_t race_v1_car2_a_offset_mm = 400;

/* 八路全白时先左扫再右扫；其他无效图样沿用原有丢线保护喵 */
#define CAR_TRACK_LOST_MS 120U
/* 丢线时沿用原来的找线限幅，避免按巡航占空比盲扫喵 */
#define CAR_WHITE_SEARCH_DUTY 32
#define CAR_WHITE_SEARCH_MS 500U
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
static uint32_t white_search_started_at;
static uint8_t white_search_active;
static uint32_t mark_started_at;
static int32_t mark_started_mm;
static uint8_t passing_mark;
volatile uint8_t car2_finish_mark;
static uint8_t outer_test;
static uint8_t early_mark_pass;

void CarControl_SetEarlyMarkPass(uint8_t enabled)
{
  early_mark_pass = enabled;
  passing_mark = 0U;
}
static uint8_t intercept_mode, intercept_had_track;

void CarControl_SetIntercept(uint8_t enabled)
{
  intercept_mode = enabled;
  intercept_had_track = 0U;
  white_search_active = 0U;
}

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
  white_search_active = 0U;
  passing_mark = 0U;
  car_test_active = CAR_STOP;
  car_test_command = CAR_STOP;
}

void CarControl_Update(void)
{
  const uint8_t command = car_test_command;
  if (intercept_mode && car_test_active == CAR_TRACK) { intercept_had_track = 1U; }
  car2_finish_mark = 0U;
  /* 我在停车时也更新灰度，方便用 Watch 对照探头顺序和极性喵 */
  /* 用任务里程而非最近一次电机起步里程，短暂停车不会把 B 点窗口重新归零喵 */
  const int32_t track_mm = race_distance_mm - (outer_test ? 0 : race_v1_car2_a_offset_mm);
  const uint8_t intercept_straight = intercept_mode && command == CAR_TRACK &&
      RaceEncoder_Ready() && race_distance_mm >= 0 && race_distance_mm <= INTERCEPT_STRAIGHT_OUT_MM;
  const uint8_t b1_pwm_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= PASS_B1_PWM_IN_MM && track_mm < PASS_B1_PWM_OUT_MM;
  const uint8_t b1_fast_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= PASS_B1_PWM_OUT_MM && track_mm <= PASS_B1_FAST_OUT_MM;
  if (outer_test) { CarMotor_SetVariableLimit(b1_pwm_zone || b1_fast_zone); }
  int8_t branch = 0;
  if (command == CAR_TRACK && RaceEncoder_Ready()) {
    if (outer_test) {
      branch = Pass_Branch(CAR_PROFILE_ROLE, track_mm);
    } else if (intercept_straight) {
      branch = CAR_GRAY_PREFER_CENTER;
    } else if (!intercept_mode && track_mm >= BENCH_FORK_IN_MM && track_mm <= BENCH_FORK_OUT_MM) {
      branch = 1;
    }
  }
  int32_t steering = CarGray_ReadBranch(branch);
  /* 独立测试的外圈窗口只对已有右侧黑线加强纠偏，不在全白时盲转喵 */
  const uint8_t prefer_right = outer_test && branch > 0 && car_line_valid && (car_gray_mask & 0xE0U);
  const uint8_t prefer_left = outer_test && branch < 0 && car_line_valid && (car_gray_mask & 0x0FU);
  if (prefer_right && steering < 10) { steering = 10; }
  if (prefer_left && steering > PASS_B1_MIN_LEFT_STEERING) { steering = PASS_B1_MIN_LEFT_STEERING; }
  if (command == CAR_STOP || command > CAR_TRACK)
  {
    white_search_active = 0U;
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
  /* 标记前缘可能只有多路见黑，和全黑连续处理，但不放行全白喵 */
  const uint8_t variable_wide = early_mark_pass && car_test_active == CAR_TRACK &&
      race_distance_mm >= VARIABLE_MARK_IN_MM && race_distance_mm <= VARIABLE_MARK_OUT_MM &&
      car_gray_mask != 0U && !car_line_valid;
  /* 过宽标记的边缘可能只有六七路见黑，窗口内与全黑连续处理；全白不放行喵 */
  const uint8_t first_a_wide = outer_test && car_test_active == CAR_TRACK &&
      race_distance_mm >= FIRST_A_IN_MM && race_distance_mm <= FIRST_A_OUT_MM &&
      car_gray_mask != 0U && !car_line_valid;
  const uint8_t second_wide = outer_test && car_test_active == CAR_TRACK &&
      race_distance_mm >= SECOND_WIDE_IN_MM && race_distance_mm <= SECOND_WIDE_OUT_MM &&
      car_gray_mask != 0U && !car_line_valid;
  if (outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      race_distance_mm >= TEST_FINISH_LIMIT_MM) {
    /* 漏读全黑时仍停止，但不报告为成功识别终点喵 */
    CarControl_Stop();
    return;
  }
  if (command == CAR_TRACK && RaceEncoder_Ready() && race_distance_mm >= 0 &&
      race_distance_mm <= START_BLACK_PASS_OUT_MM && StartBlackMarker(car_gray_mask)) {
    /* 宽黑标记按当前基础 PWM 直过，其他图样仍走原选路及纠偏逻辑喵 */
    if (car_test_active == CAR_STOP) {
      drive_started_at = now;
      CarMotor_EnableForward();
    }
    car_test_active = CAR_TRACK;
    line_last_seen_at = now;
    passing_mark = white_search_active = 0U;
    const int32_t limit = CarMotor_GetDutyLimit();
    const int32_t request = car_test_duty_percent;
    const int32_t duty = outer_test ? (b1_pwm_zone ? PASS_B1_PWM_DUTY :
        Pass_Duty(race_left_mm_s, race_right_mm_s, limit)) : (request < limit ? request : limit);
    CarMotor_WriteDuty(duty, duty, now - drive_started_at);
    return;
  }
  if (command == CAR_TRACK && (car_gray_mask == 0xFFU || first_a_wide || second_wide || variable_wide) && RaceEncoder_Ready())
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
      const uint8_t second_pass = second_wide && mark_started_mm >= SECOND_WIDE_IN_MM &&
          mark_started_mm <= SECOND_WIDE_OUT_MM;
      const uint8_t variable_pass = variable_wide && mark_started_mm >= VARIABLE_MARK_IN_MM &&
          mark_started_mm <= VARIABLE_MARK_OUT_MM;
      const uint32_t pass_ms = variable_pass ? VARIABLE_MARK_PASS_MS :
          (second_pass ? SECOND_WIDE_PASS_MS : (first_a ? FIRST_A_PASS_MS : START_MARK_PASS_MS));
      const int32_t pass_mm = variable_pass ? VARIABLE_MARK_PASS_MM :
          (second_pass ? SECOND_WIDE_PASS_MM : (first_a ? FIRST_A_PASS_MM : START_MARK_PASS_MM));
      if (now - mark_started_at < pass_ms &&
          race_distance_mm - mark_started_mm < pass_mm)
      {
        const int32_t request = car_test_duty_percent;
        const int32_t duty = outer_test ? Pass_Duty(race_left_mm_s, race_right_mm_s, START_MARK_DUTY_MAX) :
            (request < START_MARK_DUTY_MAX ? request : START_MARK_DUTY_MAX);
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
  if (intercept_straight && car_gray_mask == 0U) {
    /* 起步段全白时暂时撤掉驱动等待黑线，不执行默认右扫喵 */
    CarControl_Stop();
    return;
  }
  if (command == CAR_TRACK && car_gray_mask == 0U &&
      (car_test_active == CAR_TRACK || intercept_had_track)) {
    /* 逼近已循过线才允许从临时停轮恢复搜索，启动时全白仍不盲走喵 */
    if (car_test_active == CAR_STOP) {
      drive_started_at = now;
      CarMotor_EnableForward();
      car_test_active = CAR_TRACK;
    }
    if (!white_search_active) {
      white_search_active = 1U;
      white_search_started_at = now;
    }
    const uint32_t search_ms = CAR_WHITE_SEARCH_MS;
    const uint32_t search_elapsed = now - white_search_started_at;
    /* 找线限速独立于正常循迹速度喵 */
    int32_t outer_duty = car_test_duty_percent;
    if (outer_duty > CAR_WHITE_SEARCH_DUTY) { outer_duty = CAR_WHITE_SEARCH_DUTY; }
    /* 逼停档只向右找线，不切回左扫；保持原找线占空比和上层停车条件喵 */
    if (intercept_mode) {
      CarMotor_WriteDuty(outer_duty, 0, now - drive_started_at);
      return;
    }
    /* 其他档位继续交替找线，先长左扫再短右扫喵 */
    const uint32_t primary_ms = search_ms * 3U / 4U;
    const uint8_t primary_sweep = search_elapsed % search_ms < primary_ms;
    if (primary_sweep) {
      CarMotor_WriteDuty(0, outer_duty, now - drive_started_at);
    } else {
      CarMotor_WriteDuty(outer_duty, 0, now - drive_started_at);
    }
    return;
  }
  if (car_line_valid) { white_search_active = 0U; }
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
  if (outer_test) {
    duty = b1_fast_zone ? PASS_B1_FAST_DUTY :
        (b1_pwm_zone ? PASS_B1_PWM_DUTY : Pass_Duty(race_left_mm_s, race_right_mm_s, max_duty));
  }
  const int32_t divisor = prefer_left ? PASS_B1_LEFT_STEERING_DIVISOR :
                          (prefer_right ? 18 : CAR_TRACK_STEERING_DIVISOR);
  const int32_t correction = command == CAR_TRACK ? steering * duty / divisor : 0;
  const int32_t left_trim = command == CAR_STRAIGHT && duty > 0 ? car_straight_left_trim : 0;
  CarMotor_WriteDuty(duty + correction + left_trim, duty - correction, now - drive_started_at);
}
