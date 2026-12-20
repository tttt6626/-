#include "car_control.h"
#include "main.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_profile.h"
#include "race_encoder.h"

/* 分岔窗口仍以 A 点为基准，启动时的总里程由任务调度器清零喵 */
#define BENCH_FORK_IN_MM 180
#define BENCH_FORK_OUT_MM 350
#define OUTER_TEST_FIRST_FORK_OUT_MM 500
/* 第二次 B 点提前选左，并持续保持左支路优先，跨过实测约 6500 mm 的分岔喵 */
#define SECOND_FORK_IN_MM 6000
#define SECOND_FORK_OUT_MM 7000
#define SECOND_FORK_MIN_LEFT_STEERING (-15)
#define SECOND_FORK_STEERING_DIVISOR 15
/* PC10 超领用本次累计里程切换速度，第二处低速区提前覆盖分岔窗口喵 */
#define TEST_FIRST_FAST_OUT_MM 3000
#define TEST_FIRST_FAST_DUTY 40
/* 第一段提速区末端回落至 35%，仅调整基础占空比，保留差速纠偏喵 */
#define TEST_FIRST_TAPER_IN_MM 2500
#define TEST_FIRST_TAPER_DUTY 35
/* 5000 mm 开始提速，到 6000 mm 交给原分岔低速段喵 */
#define TEST_MID_FAST_IN_MM 5000
#define TEST_MID_FAST_DUTY 45
#define TEST_SECOND_SLOW_IN_MM 6000
#define TEST_SECOND_SLOW_SPLIT_MM 6500
#define TEST_SECOND_SLOW_OUT_MM 8250
#define TEST_SECOND_SLOW_EARLY_DUTY 25
#define TEST_SECOND_SLOW_LATE_DUTY 15
/* 第二圈有效循迹时提速；全黑停车和全白找线在提速前独立处理喵 */
#define TEST_SECOND_FAST_IN_MM 7500
#define TEST_SECOND_FAST_OUT_MM 9000
#define TEST_SECOND_FAST_DUTY 40
/* 第二段提速区从 8500 mm 起降为 38% 基础占空比，循迹差速照常喵 */
#define TEST_SECOND_TAPER_IN_MM 8500
#define TEST_SECOND_TAPER_DUTY 38
#define FINISH_MARK_ARM_MM 4000
#define START_MARK_PASS_MS 300U
#define START_MARK_PASS_MM 80
#define START_MARK_DUTY_MAX 25
/* 匀速和变速档共享前段宽黑标记窗口；仅在此区放宽通过时限和距离喵 */
#define VARIABLE_MARK_IN_MM 350
#define VARIABLE_MARK_OUT_MM 700
#define VARIABLE_MARK_PASS_MS 850U
#define VARIABLE_MARK_PASS_MM 140
/* 第二圈入口 A 点在 5963 mm 附近出现全黑；窗口提前覆盖标记前缘喵 */
#define FIRST_A_IN_MM 5750
#define FIRST_A_OUT_MM 6300
#define FIRST_A_PASS_MS 850U
#define FIRST_A_PASS_MM 180
/* 第二圈在 7496 和 7655 mm 均遇到宽黑，提前覆盖标记前缘且不越过终点识别门槛喵 */
#define SECOND_WIDE_IN_MM 7300
#define SECOND_WIDE_OUT_MM 7950
#define SECOND_WIDE_PASS_MS 1200U
#define SECOND_WIDE_PASS_MM 220
/* 单车第二圈终点实测约 11100 mm，提前降速，漏读标记时按里程兜底停车喵 */
#define TEST_FINISH_SLOW_MM 10500
#define TEST_FINISH_LIMIT_MM 11100
#define TEST_FINISH_DUTY 18
/* 跟随时从 A 点后方发车；将实测的起跑参考点到 A 点距离写在这里喵 */
volatile int32_t race_v1_car2_a_offset_mm = 400;

/* 八路全白时先左扫再右扫；其他无效图样沿用原有丢线保护喵 */
#define CAR_TRACK_LOST_MS 120U
/* 所有循迹任务沿用长左扫、短右扫，超领低速段仍保留原时长和限幅喵 */
#define CAR_WHITE_SEARCH_DUTY 32
#define CAR_WHITE_SEARCH_MS 500U
#define TEST_SLOW_SEARCH_MS 800U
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
static int32_t white_search_started_mm;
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
  const uint8_t fast_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= OUTER_TEST_FIRST_FORK_OUT_MM && track_mm <= TEST_FIRST_FAST_OUT_MM;
  const uint8_t mid_fast_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= TEST_MID_FAST_IN_MM && track_mm < TEST_SECOND_SLOW_IN_MM;
  const uint8_t second_fast_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= TEST_SECOND_FAST_IN_MM && track_mm <= TEST_SECOND_FAST_OUT_MM;
  const uint8_t slow_zone = outer_test && command == CAR_TRACK && RaceEncoder_Ready() &&
      track_mm >= TEST_SECOND_SLOW_IN_MM && track_mm <= TEST_SECOND_SLOW_OUT_MM;
  const int32_t slow_duty = track_mm < TEST_SECOND_SLOW_SPLIT_MM ?
      TEST_SECOND_SLOW_EARLY_DUTY : TEST_SECOND_SLOW_LATE_DUTY;
  /* 提速区使用 45% 单轮上限，避免 40% 基础 PWM 被常规限幅截断喵 */
  if (outer_test) { CarMotor_SetVariableLimit(fast_zone || mid_fast_zone || second_fast_zone); }
  /* 分岔窗口内优先选实际右侧连续黑线，离开窗口后恢复普通循迹喵 */
  int8_t branch = 0;
  if (command == CAR_TRACK && RaceEncoder_Ready()) {
    if (track_mm >= BENCH_FORK_IN_MM && track_mm <= (outer_test ? OUTER_TEST_FIRST_FORK_OUT_MM : BENCH_FORK_OUT_MM)) {
      branch = 1;
    } else if (outer_test && track_mm >= SECOND_FORK_IN_MM && track_mm <= SECOND_FORK_OUT_MM) {
      branch = -1;
    }
  }
  int32_t steering = CarGray_ReadBranch(branch);
  /* 独立测试的外圈窗口只对已有右侧黑线加强纠偏，不在全白时盲转喵 */
  const uint8_t prefer_right = outer_test && branch > 0 && car_line_valid && (car_gray_mask & 0xE0U);
  const uint8_t prefer_left = outer_test && branch < 0 && car_line_valid && (car_gray_mask & 0x0FU);
  if (prefer_right && steering < 10) { steering = 10; }
  if (prefer_left && steering > SECOND_FORK_MIN_LEFT_STEERING) { steering = SECOND_FORK_MIN_LEFT_STEERING; }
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
        const int32_t mark_limit = slow_zone ? slow_duty : START_MARK_DUTY_MAX;
        const int32_t duty = request < mark_limit ? request : mark_limit;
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
      white_search_started_mm = track_mm;
    }
    const uint8_t slow_search = slow_zone && white_search_started_mm >= TEST_SECOND_SLOW_IN_MM;
    const uint32_t search_ms = slow_search ? TEST_SLOW_SEARCH_MS : CAR_WHITE_SEARCH_MS;
    const uint32_t search_elapsed = now - white_search_started_at;
    /* 限制找线速度，并尊重当前低速区或跟车控制给出的占空比喵 */
    int32_t outer_duty = car_test_duty_percent;
    if (outer_duty > CAR_WHITE_SEARCH_DUTY) { outer_duty = CAR_WHITE_SEARCH_DUTY; }
    if (slow_zone && outer_duty > slow_duty) { outer_duty = slow_duty; }
    if (outer_test && race_distance_mm >= TEST_FINISH_SLOW_MM && outer_duty > TEST_FINISH_DUTY) {
      outer_duty = TEST_FINISH_DUTY;
    }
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
  /* 分岔处保留原有限速，若速度区给出更低的值则采用较低值喵 */
  if (fast_zone) {
    const int32_t zone_duty = track_mm >= TEST_FIRST_TAPER_IN_MM ? TEST_FIRST_TAPER_DUTY : TEST_FIRST_FAST_DUTY;
    duty = zone_duty < max_duty ? zone_duty : max_duty;
  } else if (mid_fast_zone) {
    duty = TEST_MID_FAST_DUTY < max_duty ? TEST_MID_FAST_DUTY : max_duty;
  } else if (second_fast_zone) {
    const int32_t zone_duty = track_mm >= TEST_SECOND_TAPER_IN_MM ? TEST_SECOND_TAPER_DUTY : TEST_SECOND_FAST_DUTY;
    duty = zone_duty < max_duty ? zone_duty : max_duty;
  } else if (slow_zone && duty > slow_duty) {
    duty = slow_duty;
  }
  /* 第二处分岔使用所在里程段的低速值，第一处分岔仍限 24% 喵 */
  if (outer_test && branch > 0 && duty > 24) { duty = 24; }
  if (outer_test && race_distance_mm >= TEST_FINISH_SLOW_MM && duty > TEST_FINISH_DUTY) {
    duty = TEST_FINISH_DUTY + (duty - TEST_FINISH_DUTY) *
        (TEST_FINISH_LIMIT_MM - race_distance_mm) / (TEST_FINISH_LIMIT_MM - TEST_FINISH_SLOW_MM);
  }
  const int32_t divisor = prefer_left ? SECOND_FORK_STEERING_DIVISOR :
                          (prefer_right ? 18 : CAR_TRACK_STEERING_DIVISOR);
  const int32_t correction = command == CAR_TRACK ? steering * duty / divisor : 0;
  const int32_t left_trim = command == CAR_STRAIGHT && duty > 0 ? car_straight_left_trim : 0;
  CarMotor_WriteDuty(duty + correction + left_trim, duty - correction, now - drive_started_at);
}
