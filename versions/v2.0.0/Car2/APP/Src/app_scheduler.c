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

/* 赛题的一二问共用匀速任务；第三问用不同任务号，旧固件不会执行它们喵 */
enum { UNIFORM = 8, VARIABLE = 9, OUTER_TEST = 10, RUNNING = 2, FINISHED = 3, ABORTED = 4 };
enum { ERR_LINK = 2, ERR_GAP = 4, ERR_LINE = 5, ERR_STOP = 7, ERR_PEER = 8, ERR_ENCODER = 9 };
#define RADIO_PERIOD_MS 50U
#define RADIO_TIMEOUT_MS 180U
#define JOIN_MAX_MM 80U
#define TARGET_GAP_MM 200
#define STOP_GAP_MM 160
#define LIMIT_GAP_MM 650
#define CHASE_MAX_MM_S 330
#define MAX_RUN_MS 40000U

/* 第三问以领车本次行程为准；调整里程时保持三个断点递增喵 */
#define VAR_ACCEL_IN_MM 2000
#define VAR_PEAK_MM 3400
#define VAR_DECEL_OUT_MM 4000
#define VAR_BASE_DUTY 26
#define VAR_PEAK_DUTY ((int32_t)CAR_MOTOR_VARIABLE_DUTY_MAX)

extern volatile uint8_t car_test_duty_percent;
extern volatile uint8_t car2_finish_mark;
volatile int32_t race_v1_gap_mm, race_v1_target_mm_s;
/* 若试跑摆得更远，停车时按尺量车尾到车头的距离填写，不用把整车长度算进去喵 */
volatile uint16_t race_v1_initial_gap_mm = 200U;
static uint16_t initial_gap_mm;
static uint8_t next_mode = UNIFORM, status, peer_joined, serial;
static uint16_t session;
static uint32_t started, sent;
static uint8_t announce;

static int32_t Clamp(int32_t value, int32_t low, int32_t high)
{
  return value < low ? low : (value > high ? high : value);
}

static void Finish(uint8_t result, uint8_t fault)
{
  CarMotor_Stop();
  CarMotor_SetVariableLimit(0U);
  car_test_active = car_test_command = CAR_STOP;
  status = race_state = result;
  race_fault = fault;
  race_v1_target_mm_s = 0;
  announce = 1U;
}

static void Begin(uint8_t mode, uint16_t id, uint32_t now)
{
  race_mission = mode;
  CarControl_SetOuterTest(mode == OUTER_TEST);
  CarMotor_SetVariableLimit(mode == VARIABLE);
  session = id;
  status = race_state = RUNNING;
  race_fault = 0U;
  race_elapsed_ms = 0U;
  initial_gap_mm = race_v1_initial_gap_mm;
  race_v1_gap_mm = initial_gap_mm;
  started = now;
  peer_joined = 0U;
  announce = 1U;
  RaceEncoder_ZeroTrip();
  car_test_command = CAR_TRACK;
}

static uint8_t LeadDuty(int32_t mm)
{
  if (race_mission == UNIFORM) { return 33U; }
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
      (peer.mission == UNIFORM || peer.mission == VARIABLE || peer.mission == OUTER_TEST) && peer.session != 0U;
  const uint8_t fresh = known && now - peer.received_at <= RADIO_TIMEOUT_MS;
  const uint8_t same = fresh && peer.session == session && peer.mission == race_mission;

  if (keys & CAR_PANEL_STOP) {
    if (!leader && known) { blocked_session = peer.session; }
    if (status == RUNNING) { Finish(ABORTED, ERR_STOP); }
  } else if (status != RUNNING && RaceEncoder_Ready()) {
    if (keys & CAR_PANEL_OVERTAKE) {
      Begin(OUTER_TEST, 0U, now);
      motor_requested = 0U;
    } else if (leader && (keys & CAR_PANEL_SELECT)) {
      uint16_t id = session == 0U ? (uint16_t)(now | 1U) : (uint16_t)(session + 1U);
      if (id == 0U) { id = 1U; }
      Begin(next_mode, id, now);
      next_mode = next_mode == UNIFORM ? VARIABLE : UNIFORM;
      motor_requested = 0U;
    } else if (!leader && fresh && peer.state == RUNNING && peer.session != session &&
               peer.session != blocked_session && peer.distance_mm <= JOIN_MAX_MM &&
               (peer.mission == OUTER_TEST ? peer.merge_bits == 1U :
                (race_v1_initial_gap_mm > STOP_GAP_MM && race_v1_initial_gap_mm < LIMIT_GAP_MM))) {
      /* 只在领车刚出发时加入，避免中途上电后把已经跑过的里程算成车距喵 */
      Begin(peer.mission, peer.session, now);
      motor_requested = 0U;
    }
  }

  if (status == RUNNING) {
    race_elapsed_ms = now - started;
    if (race_elapsed_ms > MAX_RUN_MS || !RaceEncoder_Ready() || race_distance_mm < -20) {
      Finish(ABORTED, ERR_ENCODER);
    } else if (race_mission == OUTER_TEST) {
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
    if (!leader && status == RUNNING && race_mission != OUTER_TEST) {
      if (peer.state == FINISHED) { Finish(FINISHED, 0U); }
      else if (peer.state != RUNNING) { Finish(ABORTED, ERR_PEER); }
      else if (peer.distance_mm > 6000U) { Finish(ABORTED, ERR_ENCODER); }
      else {
        /* 沿线估算车距并非实际净空；接近、失联与越界时均撤掉驱动喵 */
        race_v1_gap_mm = (int32_t)initial_gap_mm + (int32_t)peer.distance_mm - race_distance_mm;
        if (race_v1_gap_mm <= STOP_GAP_MM || race_v1_gap_mm > LIMIT_GAP_MM) {
          Finish(ABORTED, ERR_GAP);
        } else {
          race_v1_target_mm_s = Clamp(peer.speed_mm_s + (race_v1_gap_mm - TARGET_GAP_MM) / 2,
                                      0, CHASE_MAX_MM_S);
          race_v1_target_mm_s = Clamp(race_v1_target_mm_s, 0, (race_v1_gap_mm - STOP_GAP_MM) * 8);
          const int32_t actual = (race_left_mm_s + race_right_mm_s) / 2;
          car_test_duty_percent = race_v1_target_mm_s == 0 ? 0U :
              (uint8_t)Clamp(12 + race_v1_target_mm_s / 15 + (race_v1_target_mm_s - actual) / 20,
                             0, CarMotor_GetDutyLimit());
        }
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
        const uint8_t complete = leader ? race_distance_mm >= 5447 : car2_finish_mark;
        Finish(complete ? FINISHED : ABORTED, complete ? 0U : ERR_LINE);
      }
    }
  }

  /* 结束帧也继续广播；三个任务都不依赖 OLED 才能停车喵 */
  if (session != 0U && (announce || now - sent >= RADIO_PERIOD_MS)) {
    const int32_t speed = (race_left_mm_s + race_right_mm_s) / 2;
    const RacePeer packet = {CAR_PROFILE_ROLE, race_mission, status, 0U, 0U,
                             (uint8_t)(serial + 1U), session, (uint16_t)Clamp(speed, 0, 1200),
                             0U, (uint32_t)Clamp(race_distance_mm, 0, 6001)};
    if (RaceIO_Send(&packet)) { ++serial; sent = now; announce = 0U; }
  }
  RaceIO_Signal(status == FINISHED && race_elapsed_ms + 450U > now - started);
  CarPanel_Show(status == RUNNING && race_mission == OUTER_TEST ? CAR_PANEL_MODE_OVERTAKE :
                (status == RUNNING && race_mission == VARIABLE ? CAR_PANEL_MODE_VARIABLE : car_test_active));
  CarPanel_ShowRace(race_elapsed_ms, (race_left_mm_s + race_right_mm_s) / 2, race_state, race_fault, now);
  CarPanel_ShowCounts(race_left_counts, race_right_counts, race_distance_mm, now);
  HAL_Delay(5U);
}
