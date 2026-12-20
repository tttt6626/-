#include "app_scheduler.h"
#include "main.h"
#include "car_control.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_panel.h"
#include "car_race.h"
#include "car_profile.h"
#include "race_encoder.h"
#include "race_io.h"
#include "race_cues.h"
#include "overtake_v4.h"

/* 赛题的一二问共用匀速任务；第三问用不同任务号，旧固件不会执行它们喵 */
enum { UNIFORM = 8, VARIABLE = 9, CLOSE_IN = 11, INTERCEPT_TEST = 12, OUTER_TEST = 13 };
enum { RUNNING = 2, FINISHED = 3, ABORTED = 4 };
enum { ERR_LINK = 2, ERR_RANGE = 3, ERR_GAP = 4, ERR_LINE = 5, ERR_LIMIT = 6,
       ERR_STOP = 7, ERR_PEER = 8, ERR_ENCODER = 9 };
#define RADIO_PERIOD_MS 50U
#define RADIO_TIMEOUT_MS 180U
#define JOIN_MAX_MM 80U
#define STOP_GAP_MM 160
#define LIMIT_GAP_MM 650
#define MAX_RUN_MS 40000U
#define PASS_RUN_MS 60000U
/* 迫近起步段使用 45% 基础占空比，终段限制基础占空比，停车判断仍优先喵 */
#define CLOSE_BOOST_END_MM 500
#define CLOSE_BOOST_DUTY 37U
/* 与车一迫近档使用同一份巡航和减速参数，里程以本车为准喵 */
#define CLOSE_CRUISE_DUTY 33U
#define CLOSE_SLOW_IN_MM 4900
#define CLOSE_SLOW_OUT_MM 5497
#define CLOSE_FINAL_DUTY 18U
/* 相向试跑的参数是初值，先用静态目标验证距离，再检查滑行余量喵 */
/* 逼停发车窗口与车一一致，只在窗口内接受新任务喵 */
#define INTERCEPT_START_WINDOW_MS 300U
#define INTERCEPT_CAR2_STOP_MM 6000
#define INTERCEPT_CAR1_LIMIT_MM 2500
#define INTERCEPT_STOP_MM 350U
#define INTERCEPT_CAR1_DUTY 22U
#define INTERCEPT_CAR2_DUTY 40U

/* 第三问以领车本次行程为准；调整里程时保持三个断点递增喵 */
#define VAR_ACCEL_IN_MM 2000
#define VAR_PEAK_MM 3400
#define VAR_DECEL_OUT_MM 4000
#define VAR_BASE_DUTY 26
#define VAR_PEAK_DUTY ((int32_t)CAR_MOTOR_VARIABLE_DUTY_MAX)

extern volatile uint8_t car_test_duty_percent;
#if CAR_PROFILE_ROLE == 1U
extern volatile uint8_t car2_finish_mark;
#endif
volatile int32_t race_v1_gap_mm, race_v1_target_mm_s;
/* 若试跑摆得更远，停车时按尺量车尾到车头的距离填写，不用把整车长度算进去喵 */
volatile uint16_t race_v1_initial_gap_mm = 200U;
static uint16_t initial_gap_mm;
static uint8_t next_mode = UNIFORM, status, peer_joined, serial;
static uint8_t next_pc10 = CLOSE_IN, intercept_echo_seen;
static uint16_t session;
static uint32_t started, sent;
static uint8_t announce, intercept_near_stop;

static int32_t Clamp(int32_t value, int32_t low, int32_t high)
{
  return value < low ? low : (value > high ? high : value);
}

static uint8_t LocalFinishDuty(uint8_t cruise, int32_t distance_mm)
{
  /* 普通循迹、变速和迫近共用与车一相同的终点减速公式喵 */
  if (distance_mm < CLOSE_SLOW_IN_MM || cruise <= CLOSE_FINAL_DUTY) { return cruise; }
  if (distance_mm >= CLOSE_SLOW_OUT_MM) { return CLOSE_FINAL_DUTY; }
  return (uint8_t)(CLOSE_FINAL_DUTY + (cruise - CLOSE_FINAL_DUTY) *
      (uint32_t)(CLOSE_SLOW_OUT_MM - distance_mm) / (CLOSE_SLOW_OUT_MM - CLOSE_SLOW_IN_MM));
}

static uint8_t CloseLocalDuty(int32_t distance_mm)
{
  if (distance_mm < CLOSE_BOOST_END_MM) { return CLOSE_BOOST_DUTY; }
  return LocalFinishDuty(CLOSE_CRUISE_DUTY, distance_mm);
}

static void Finish(uint8_t result, uint8_t fault)
{
  CarMotor_Stop();
  Cue_Post(result == FINISHED ? CUE_DONE : CUE_FAULT);
  CarMotor_SetVariableLimit(0U);
  car_test_active = car_test_command = CAR_STOP;
  status = race_state = result;
  race_fault = fault;
  race_v1_target_mm_s = 0;
  announce = 1U;
}

static void Begin(uint8_t mode, uint16_t id, uint32_t now)
{
  Cue_Reset();
  Cue_Post(CUE_START);
  race_mission = mode;
#if CAR_PROFILE_ROLE == 0U
  CarControl_SetInnerTest(mode == OUTER_TEST);
#else
  CarControl_SetOuterTest(mode == OUTER_TEST);
#endif
  CarControl_SetIntercept(mode == INTERCEPT_TEST);
#if CAR_PROFILE_ROLE == 1U
  CarControl_SetEarlyMarkPass(mode == UNIFORM || mode == VARIABLE);
#endif
  CarMotor_SetVariableLimit(mode == VARIABLE || (mode == INTERCEPT_TEST && CAR_PROFILE_ROLE == 1U));
  session = id;
  status = race_state = RUNNING;
  intercept_echo_seen = 0U;
  race_fault = 0U;
  race_elapsed_ms = 0U;
  initial_gap_mm = race_v1_initial_gap_mm;
  race_v1_gap_mm = mode == CLOSE_IN ? 0 : initial_gap_mm;
  started = now;
  peer_joined = 0U; intercept_near_stop = 0U;
  announce = 1U;
  RaceEncoder_ZeroTrip();
  car_test_command = CAR_TRACK;
}

static uint8_t LeadDuty(int32_t mm)
{
  if (race_mission == UNIFORM || race_mission == OUTER_TEST || race_mission == CLOSE_IN) { return 33U; }
  /* 先按里程线性加速，到峰值后线性减速；回 A 前的终点减速保持独立喵 */
  if (mm <= VAR_ACCEL_IN_MM || mm >= VAR_DECEL_OUT_MM) { return VAR_BASE_DUTY; }
  if (mm <= VAR_PEAK_MM) {
    return (uint8_t)(VAR_BASE_DUTY + (VAR_PEAK_DUTY - VAR_BASE_DUTY) *
                     (mm - VAR_ACCEL_IN_MM) / (VAR_PEAK_MM - VAR_ACCEL_IN_MM));
  }
  return (uint8_t)(VAR_BASE_DUTY + (VAR_PEAK_DUTY - VAR_BASE_DUTY) *
                   (VAR_DECEL_OUT_MM - mm) / (VAR_DECEL_OUT_MM - VAR_PEAK_MM));
}

void AppScheduler_Init(void)
{
  CarGray_Init();
  CarMotor_Init();
  CarPanel_Init();
  CarRace_Init();
}

void AppScheduler_Run(void)
{
  const uint32_t now = HAL_GetTick();
  const uint8_t keys = CarPanel_ReadKeys();
  RacePeer peer = {0};
  const uint8_t leader = CAR_PROFILE_ROLE == 0U;
  static uint16_t blocked_session;
  static uint8_t motor_requested;
  RaceEncoder_Poll(now);
  RaceIO_Poll(now);
  const uint8_t known = RaceIO_Peer(&peer, now) && peer.role == (leader ? 1U : 0U) &&
      (peer.mission == UNIFORM || peer.mission == VARIABLE || peer.mission == OUTER_TEST ||
       peer.mission == CLOSE_IN || peer.mission == INTERCEPT_TEST) && peer.session != 0U;
  const uint8_t fresh = known && now - peer.received_at <= RADIO_TIMEOUT_MS;
  const uint8_t same = fresh && peer.session == session && peer.mission == race_mission;

  if (keys & CAR_PANEL_STOP) {
    if (!leader && known) { blocked_session = peer.session; }
    if (status == RUNNING) { Finish(ABORTED, ERR_STOP); }
  } else if (status != RUNNING && RaceEncoder_Ready()) {
    if (leader && (keys & (CAR_PANEL_SELECT | CAR_PANEL_OVERTAKE | CAR_PANEL_INTERCEPT))) {
      uint16_t id = session == 0U ? (uint16_t)(now | 1U) : (uint16_t)(session + 1U);
      if (id == 0U) { id = 1U; }
      if (keys & CAR_PANEL_INTERCEPT) {
        Begin(INTERCEPT_TEST, id, now);
      } else if (keys & CAR_PANEL_OVERTAKE) {
        Begin(next_pc10, id, now);
        next_pc10 = next_pc10 == CLOSE_IN ? OUTER_TEST : CLOSE_IN;
      } else {
        Begin(next_mode, id, now);
        next_mode = next_mode == UNIFORM ? VARIABLE : UNIFORM;
      }
      motor_requested = 0U;
    } else if (!leader && fresh && peer.mission == INTERCEPT_TEST && peer.state == RUNNING &&
               peer.merge_bits == 1U &&
               peer.session != session && peer.session != blocked_session) {
      Begin(INTERCEPT_TEST, peer.session, now);
      motor_requested = 0U;
    } else if (!leader && (keys & CAR_PANEL_OVERTAKE) && !(fresh && peer.state == RUNNING)) {
      /* 车二本地按键仍可独立验证原超领路线，不广播自动发车喵 */
      Begin(OUTER_TEST, 0U, now);
      motor_requested = 0U;
    } else if (!leader && fresh && peer.mission != INTERCEPT_TEST && peer.state == RUNNING && peer.session != session &&
               peer.session != blocked_session && peer.distance_mm <= JOIN_MAX_MM &&
               (peer.mission == OUTER_TEST ? peer.merge_bits == 1U :
                (peer.mission == CLOSE_IN || (race_v1_initial_gap_mm > STOP_GAP_MM &&
                                              race_v1_initial_gap_mm < LIMIT_GAP_MM)))) {
      /* 只在领车刚出发时加入，避免车辆中途上电后突然起步喵 */
      Begin(peer.mission, peer.session, now);
      motor_requested = 0U;
    }
  }

  if (status == RUNNING) {
    race_elapsed_ms = now - started;
    if (race_elapsed_ms > (race_mission == OUTER_TEST ? PASS_RUN_MS : MAX_RUN_MS) || !RaceEncoder_Ready() || race_distance_mm < -20) {
      Finish(ABORTED, ERR_ENCODER);
    } else if (race_mission == INTERCEPT_TEST) {
      const uint8_t linked = fresh && peer.session == session && peer.mission == INTERCEPT_TEST;
      race_range_mm = RaceIO_Range(HAL_GetTick());
      if (leader && race_range_mm != 0U) { intercept_echo_seen = 1U; }
      if (linked) { peer_joined = 1U; }
      if (!linked && (!leader || peer_joined || race_elapsed_ms >= INTERCEPT_START_WINDOW_MS)) {
        Finish(ABORTED, ERR_LINK);
      }
      else if (linked && peer.state == ABORTED) { Finish(ABORTED, ERR_PEER); }
      else if (!leader && (race_distance_mm >= INTERCEPT_CAR2_STOP_MM || peer.state == FINISHED)) {
        Finish(FINISHED, 0U);
      } else if (leader && intercept_echo_seen && !race_range_mm) { Finish(ABORTED, ERR_RANGE); }
      else if ((race_range_mm != 0U && race_range_mm < INTERCEPT_STOP_MM) || (linked && peer.state == FINISHED && peer.merge_bits == 2U)) {
        intercept_near_stop = 1U;
        Finish(FINISHED, 0U);
      } else if (leader && race_distance_mm >= INTERCEPT_CAR1_LIMIT_MM) { Finish(ABORTED, ERR_LIMIT); }
      else if (linked && peer.state != RUNNING && !(leader && peer.state == FINISHED)) {
        Finish(ABORTED, ERR_PEER);
      } else { car_test_duty_percent = leader ? INTERCEPT_CAR1_DUTY : INTERCEPT_CAR2_DUTY; }
    } else if (!leader && race_mission == OUTER_TEST) {
      /* PC10 本地试跑不依赖无线；远端发车则只接受当前会话的新鲜心跳喵 */
      const uint8_t linked = fresh && peer.session == session && peer.mission == OUTER_TEST;
      if (session != 0U && !linked) { Finish(ABORTED, ERR_LINK); }
      else if (session != 0U && peer.state == FINISHED) { Finish(FINISHED, 0U); }
      else if (session != 0U && peer.state != RUNNING) { Finish(ABORTED, ERR_PEER); }
      else { car_test_duty_percent = 33U; }
    } else if (leader) {
      if (same && peer.state == RUNNING) { peer_joined = 1U; }
      if (peer_joined && (!same || peer.state != RUNNING)) {
        Finish(ABORTED, same ? ERR_PEER : ERR_LINK);
      } else {
        car_test_duty_percent = LeadDuty(race_distance_mm);
      }
    } else if (!same) {
      /* 加入当次调度尚未重新计算 same，第一轮直接验证当前收到的会话喵 */
      if (!(fresh && peer.session == session && peer.mission == race_mission)) { Finish(ABORTED, ERR_LINK); }
    }
    if (!leader && status == RUNNING && race_mission != OUTER_TEST && race_mission != INTERCEPT_TEST) {
      if (peer.state == FINISHED) { Finish(FINISHED, 0U); }
      else if (peer.state != RUNNING) { Finish(ABORTED, ERR_PEER); }
      else if (peer.distance_mm > 6000U) { Finish(ABORTED, ERR_ENCODER); }
      else if (race_mission == CLOSE_IN) {
        /* 迫近档只按本地里程表给出基础 PWM；无线只用于同步任务和停车喵 */
        const uint8_t boost_pwm = race_distance_mm < CLOSE_BOOST_END_MM;
        race_v1_target_mm_s = 0;
        CarMotor_SetVariableLimit(boost_pwm);
        car_test_duty_percent = CloseLocalDuty(race_distance_mm);
      }
      else {
        /* 估算间距只供诊断，不决定停车或调速；基础 PWM 仍按本车里程取值喵 */
        race_v1_gap_mm = (int32_t)initial_gap_mm + (int32_t)peer.distance_mm - race_distance_mm;
        race_v1_target_mm_s = 0;
        car_test_duty_percent = LocalFinishDuty(LeadDuty(race_distance_mm), race_distance_mm);
      }
    }
    if (status == RUNNING) {
      if (!leader && car_test_duty_percent == 0U) {
        car_test_command = CAR_STOP;
        motor_requested = 0U;
      } else if (!motor_requested) {
        car_test_command = CAR_TRACK;
        motor_requested = 1U;
      }
      CarControl_Update();
      if (motor_requested && car_test_active == CAR_STOP) {
        if (race_mission == INTERCEPT_TEST) {
          /* 逼停丢线时撤驱动但不报 E05，下轮重新检查轨迹；测距、无线和停车键仍先判断喵 */
          motor_requested = 0U;
        } else {
#if CAR_PROFILE_ROLE == 0U
          const uint8_t complete = race_mission == OUTER_TEST ? car_inner_test_done : race_distance_mm >= 5447;
#else
          const uint8_t complete = car2_finish_mark;
#endif
          Finish(complete ? FINISHED : ABORTED, complete ? 0U : ERR_LINE);
        }
      }
    }
  }

  /* 结束帧也继续广播；三个任务都不依赖 OLED 才能停车喵 */
  if (session != 0U && (announce || now - sent >= RADIO_PERIOD_MS)) {
    const int32_t speed = (race_left_mm_s + race_right_mm_s) / 2;
    const uint8_t join_open = leader && status == RUNNING &&
        ((race_mission == OUTER_TEST && now - started < 500U) ||
         (race_mission == INTERCEPT_TEST && now - started < INTERCEPT_START_WINDOW_MS));
    const RacePeer packet = {CAR_PROFILE_ROLE, race_mission, status, 0U, intercept_near_stop ? 2U : join_open,
                             (uint8_t)(serial + 1U), session, (uint16_t)Clamp(speed, 0, 1200),
                             0U, (uint32_t)Clamp(race_distance_mm, 0, 6001)};
    if (RaceIO_Send(&packet)) { ++serial; sent = now; announce = 0U; }
  }
  if (status == RUNNING) {
    /* 提示按本车累计里程触发，与本车的 PWM 阶段对齐喵 */
    if (race_mission == VARIABLE) {
      Cue_At(0U, race_distance_mm, VAR_ACCEL_IN_MM, CUE_STAGE);
      Cue_At(1U, race_distance_mm, VAR_PEAK_MM, CUE_STAGE);
      Cue_At(2U, race_distance_mm, VAR_DECEL_OUT_MM, CUE_STAGE);
    }
    if (race_mission == UNIFORM || race_mission == VARIABLE) {
      Cue_At(7U, race_distance_mm, CLOSE_SLOW_IN_MM, CUE_STAGE);
    }
    if (race_mission == OUTER_TEST) {
      Cue_At(3U, race_distance_mm, PASS_CAR2_B1_IN_MM, CUE_POINT);
      Cue_At(4U, race_distance_mm, 5100, CUE_POINT);
      Cue_At(5U, race_distance_mm, PASS_CAR2_B2_IN_MM, CUE_POINT);
      Cue_At(6U, race_distance_mm, 7300, CUE_POINT);
    } else if (race_mission == CLOSE_IN) {
      Cue_At(8U, race_distance_mm, CLOSE_BOOST_END_MM, CUE_STAGE);
    }
  }
  Cue_Update(HAL_GetTick());
  uint8_t title = car_test_active;
  if (status == RUNNING && race_mission == INTERCEPT_TEST) { title = CAR_PANEL_MODE_INTERCEPT; }
  else if (status == RUNNING && race_mission == CLOSE_IN) { title = CAR_PANEL_MODE_NEAR; }
  else if (status == RUNNING && race_mission == OUTER_TEST) { title = CAR_PANEL_MODE_OVERTAKE; }
  else if (status == RUNNING && race_mission == VARIABLE) { title = CAR_PANEL_MODE_VARIABLE; }
  CarPanel_Show(title);
  CarPanel_ShowRace(race_elapsed_ms, (race_left_mm_s + race_right_mm_s) / 2, race_state, race_fault, now);
  CarPanel_ShowCounts(race_left_counts, race_right_counts, race_distance_mm, now);
  HAL_Delay(5U);
}
