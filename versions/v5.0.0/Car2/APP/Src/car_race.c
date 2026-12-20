                   #include "main.h"
#include "car_race.h"
#include "race_config.h"
#include "car_profile.h"
#include "race_encoder.h"
#include "race_io.h"
#include "car_control.h"
#include "car_gray.h"
#include "car_motor.h"
#include "car_panel.h"

enum { BENCH, SOLO, FOLLOW, VARIABLE, NEAR, PASS, INTERCEPT, ODOM_FOLLOW };
enum { IDLE, ARMED, RUN, DONE, FAULT };
enum { BAD_CONFIG = 1, LINK_LOST, RANGE_LOST, TOO_CLOSE, LINE_LOST,
       TIMEOUT, STOP_KEY, PEER_STOP, BAD_ENCODER, FINISH_MISSED, BAD_ODOMETRY };

typedef struct {
  uint32_t length_mm, fork_in_mm, fork_out_mm, yield_mm, merge_clear_mm;
  int8_t fork_side;
} Route;

/* 所有里程以本车当圈起点为零，单位毫米。B 点窗口用实际探头位置标定，不能按图比例推算喵 */
/* 分岔窗口来自四次停车手推测量；外圈总长仍需单独实测喵 */
volatile Route race_outer = {0U, 180U, 350U, 0U, 0U, 1};
volatile Route race_inner = {0U, 0U, 0U, 0U, 0U, -1};
/* 围堵从裁判指定的两个起点发车，各车有独立的外圈搜索窗口及最大允许行程喵 */
volatile Route race_intercept_lead = {0U, 0U, 0U, 0U, 0U, 1};
volatile Route race_intercept_chase = {0U, 0U, 0U, 0U, 0U, -1};
/* 追车从 A 后方起步。正值表示从追车起点到 A 的沿线距离，不等同于车壳净间距喵 */
volatile int32_t race_chase_offset_mm = 0;
/* 起点净间距是领车车尾到追车车头，不是追车到 A 点的里程偏移喵 */
volatile uint16_t race_odom_start_gap_mm = 200U;
volatile int32_t race_odom_gap_mm;
/* 停车存在滑行时填正值提前撤驱动；在比赛地面以同一车头基准反复确认喵 */
volatile uint16_t race_stop_advance_mm = 0U;
volatile uint16_t race_cruise_mm_s = 330U, race_fast_mm_s = 450U;
volatile uint16_t race_finish_gap_mm = RACE_FOLLOW_GAP_MM;
volatile uint8_t race_map_confirmed = 0U;
volatile uint8_t race_mission = BENCH, race_role = CAR_PROFILE_ROLE;
volatile uint8_t race_state, race_fault, race_lap;
volatile uint16_t race_range_mm;
volatile uint32_t race_elapsed_ms;
volatile int32_t race_lap_position_mm, race_target_mm_s;
volatile int32_t race_left_target_mm_s, race_right_target_mm_s;

static uint8_t mission, role, sequence, merge_bits, drive_on;
static uint16_t session;
static uint32_t armed_at, started_at, sent_at, result_at, last_line_at, drive_at, pi_at;
static uint32_t left_motion_at, right_motion_at;
static uint8_t near_acquired;
static int32_t lap_origin, left_integral, right_integral, left_duty, right_duty;

static int32_t Bound(int32_t value, int32_t low, int32_t high)
{
  return value < low ? low : (value > high ? high : value);
}

static uint8_t ValidRoute(Route route, uint8_t passing)
{
  return route.length_mm > 300U && route.length_mm < 100000U &&
         route.fork_in_mm < route.fork_out_mm && route.fork_out_mm < route.length_mm &&
         (route.fork_side == -1 || route.fork_side == 1) &&
         (!passing || (route.fork_out_mm < route.yield_mm && route.yield_mm < route.merge_clear_mm &&
                       route.merge_clear_mm < route.length_mm));
}

static void StopDrive(void)
{
  if (drive_on) { CarMotor_Stop(); }
  drive_on = 0U;
  car_test_active = CAR_STOP;
  race_target_mm_s = race_left_target_mm_s = race_right_target_mm_s = 0;
  left_integral = right_integral = left_duty = right_duty = 0;
}

static void End(uint8_t state, uint8_t fault, uint32_t now)
{
  StopDrive();
  race_state = state;
  race_fault = fault;
  result_at = now;
}

static uint8_t InnerRoute(void)
{
  return mission == PASS && ((race_lap == 0U && role == 1U) || (race_lap == 1U && role == 0U));
}

static Route CurrentRoute(void)
{
  if (mission == INTERCEPT) {
    return role == 0U ? race_intercept_lead : race_intercept_chase;
  }
  return InnerRoute() ? race_inner : race_outer;
}

static uint8_t NeedsFrontRange(void)
{
  /* 共线跟随时领车的前向模块看不到追车；超车和相向任务则两车都需要有效前距喵 */
  return mission == PASS || mission == INTERCEPT ||
         (role == 1U && (mission == FOLLOW || mission == VARIABLE || mission == NEAR));
}

static void Arm(uint32_t now)
{
  mission = race_mission;
  role = race_role;
  race_fault = 0U;
  race_lap = merge_bits = 0U;
  race_elapsed_ms = 0U;
  race_odom_gap_mm = 0;
  session = role == 0U ? (uint16_t)(now % 65535U + 1U) : 0U;
  if (!race_map_confirmed || !RaceEncoder_Ready() || mission > ODOM_FOLLOW || role > 1U ||
      (mission != INTERCEPT && !ValidRoute(race_outer, mission == PASS)) ||
      (mission == PASS && !ValidRoute(race_inner, 1U)) ||
      (mission == INTERCEPT && !ValidRoute(CurrentRoute(), 0U)) ||
      race_chase_offset_mm < 0 || race_chase_offset_mm > 2000 ||
      race_cruise_mm_s < 100U || race_cruise_mm_s > RACE_MAX_SPEED_MM_S ||
      race_fast_mm_s < race_cruise_mm_s || race_fast_mm_s > RACE_MAX_SPEED_MM_S ||
      race_finish_gap_mm <= RACE_SAFE_MIN_MM || race_finish_gap_mm > 1000U ||
      race_stop_advance_mm > 200U || (NeedsFrontRange() && !RACE_ENABLE_HCSR04) ||
      (mission == ODOM_FOLLOW && role == 1U &&
       (race_odom_start_gap_mm <= RACE_ODOM_MIN_MM || race_odom_start_gap_mm >= RACE_ODOM_MAX_GAP_MM ||
        race_chase_offset_mm == 0))) {
    End(FAULT, BAD_CONFIG, now);
    return;
  }
  armed_at = now;
  race_state = ARMED;
}

static void Start(uint32_t now)
{
  RaceEncoder_ZeroTrip();
  lap_origin = mission != INTERCEPT && mission != SOLO && role == 1U ? race_chase_offset_mm : 0;
  started_at = last_line_at = now;
  near_acquired = 0U;
  race_state = RUN;
}

static int32_t WheelPI(int32_t target, int32_t actual, int32_t *integral, uint32_t dt)
{
  const int32_t error = Bound(target - actual, -1500, 1500);
  if (target == 0) { *integral = 0; return 0; }
  /* 前馈随目标速度变化，比例项补即时误差；积分限幅，输出饱和时只允许积分向内恢复喵 */
  const int32_t ff_p = RACE_PI_FF_OFFSET + target / RACE_PI_FF_DIV + error / RACE_PI_KP_DIV;
  const int32_t proposed = Bound(*integral + error * (int32_t)dt, -120000, 120000);
  const int32_t estimate = ff_p + proposed / RACE_PI_KI_DIV;
  if ((estimate <= (int32_t)CAR_MOTOR_DUTY_MAX && estimate >= 0) ||
      (estimate > (int32_t)CAR_MOTOR_DUTY_MAX && error < 0) || (estimate < 0 && error > 0)) {
    *integral = proposed;
  }
  return Bound(ff_p + *integral / RACE_PI_KI_DIV, 0, CAR_MOTOR_DUTY_MAX);
}

static void Drive(int32_t speed, int32_t steering, uint32_t now)
{
  if (speed <= 0) { StopDrive(); return; }
  const int32_t diff = Bound(steering * speed / RACE_STEERING_DIV, -RACE_MAX_DIFF_MM_S, RACE_MAX_DIFF_MM_S);
  race_target_mm_s = speed;
  race_left_target_mm_s = Bound(speed + diff, 0, RACE_MAX_SPEED_MM_S);
  race_right_target_mm_s = Bound(speed - diff, 0, RACE_MAX_SPEED_MM_S);
  if (!drive_on) {
    CarMotor_EnableForward();
    drive_on = 1U;
    drive_at = pi_at = left_motion_at = right_motion_at = now;
  }
  if (now - pi_at >= 20U) {
    const uint32_t dt = now - pi_at > 100U ? 100U : now - pi_at;
    pi_at = now;
    left_duty = WheelPI(race_left_target_mm_s, race_left_mm_s, &left_integral, dt);
    right_duty = WheelPI(race_right_target_mm_s, race_right_mm_s, &right_integral, dt);
  }
  if (race_left_mm_s >= 15 || race_left_target_mm_s < 70 || left_duty < 17) { left_motion_at = now; }
  if (race_right_mm_s >= 15 || race_right_target_mm_s < 70 || right_duty < 17) { right_motion_at = now; }
  if (now - left_motion_at > 750U || now - right_motion_at > 750U) {
    End(FAULT, BAD_ENCODER, now);
    return;
  }
  car_test_active = CAR_TRACK;
  CarMotor_WriteDuty(left_duty, right_duty, now - drive_at);
}

static void RunRoute(uint32_t now, const RacePeer *peer)
{
  const Route route = CurrentRoute();
  const int32_t position = race_distance_mm - lap_origin;
  const int32_t remain = (int32_t)route.length_mm - position;
  const uint8_t fork = position >= (int32_t)route.fork_in_mm && position <= (int32_t)route.fork_out_mm;
  const uint8_t follow = role == 1U && (mission == FOLLOW || mission == VARIABLE || mission == NEAR);
  const uint8_t odom_chase = role == 1U && mission == ODOM_FOLLOW;
  const uint8_t lap_bit = (uint8_t)(1U << race_lap);
  race_lap_position_mm = position;

  if (mission == INTERCEPT && race_range_mm <= RACE_INTERCEPT_GAP_MM) {
    End(DONE, 0U, now);
    return;
  }
  if (follow && peer->state == DONE && race_range_mm <= race_finish_gap_mm) {
    End(DONE, 0U, now);
    return;
  }
  if (mission == NEAR && follow) {
    if (race_range_mm >= 200U && race_range_mm <= 300U) { near_acquired = 1U; }
    if (!near_acquired && now - started_at > 10000U) { End(FAULT, TIMEOUT, now); return; }
  }
  if (remain <= race_stop_advance_mm) {
    if (mission == INTERCEPT || follow || odom_chase) { End(FAULT, FINISH_MISSED, now); return; }
    if (mission == PASS && race_lap == 0U) {
      lap_origin += route.length_mm;
      ++race_lap;
    } else {
      End(DONE, 0U, now);
    }
    return;
  }

  const int32_t steering = CarGray_ReadBranch(fork ? route.fork_side : 0);
  if (!car_line_valid) {
    StopDrive();
    if (now - last_line_at >= 120U) { End(FAULT, LINE_LOST, now); }
    return;
  }
  last_line_at = now;

  if (mission == PASS && position >= (int32_t)route.merge_clear_mm) { merge_bits |= lap_bit; }
  if (mission == PASS && !InnerRoute() && position >= (int32_t)route.yield_mm &&
      !(peer->merge_bits & lap_bit)) {
    StopDrive();
    return;
  }

  int32_t speed = race_cruise_mm_s;
  if (mission == VARIABLE && !follow) {
    /* 中段按里程线性升降速度，先匀速再加速、减速，最后回到巡航速度喵 */
    const int32_t percent = Bound(position * 100 / (int32_t)route.length_mm, 0, 100);
    const int32_t scale = percent < 50 ? Bound(percent - 20, 0, 30) : Bound(80 - percent, 0, 30);
    speed += (race_fast_mm_s - race_cruise_mm_s) * scale / 30;
  }
  if (follow) {
    const int32_t gap = peer->state == DONE ? race_finish_gap_mm : RACE_FOLLOW_GAP_MM;
    speed = Bound((peer->state == DONE ? 0 : peer->speed_mm_s) + ((int32_t)race_range_mm - gap), 0, race_fast_mm_s);
    if (peer->state == DONE && speed > RACE_CREEP_MM_S) { speed = RACE_CREEP_MM_S; }
  }
  if (mission == ODOM_FOLLOW) {
    /* 按沿线估算车距，误差正时加速、负时减速；接近最小间距前再压低速度喵 */
    if (odom_chase) {
      speed = peer->speed_mm_s + (race_odom_gap_mm - RACE_ODOM_TARGET_MM) / 2;
      speed = Bound(speed, 0, (race_odom_gap_mm - RACE_ODOM_MIN_MM) * 2);
    }
    speed = Bound(speed, 0, RACE_ODOM_MAX_MM_S);
  }
  if (mission == INTERCEPT && speed > RACE_FORK_MM_S) { speed = RACE_FORK_MM_S; }
  if (NeedsFrontRange()) {
    /* 接近硬停车阈值前先逐步降速。这个限制不能替代实测制动和测距盲区验证喵 */
    speed = Bound(speed, 0, ((int32_t)race_range_mm - RACE_SAFE_MIN_MM) * 2);
  }
  if (fork && speed > RACE_FORK_MM_S) { speed = RACE_FORK_MM_S; }
  if (mission == PASS && !InnerRoute() && !(peer->merge_bits & lap_bit) &&
      (int32_t)route.yield_mm - position < RACE_APPROACH_MM && speed > RACE_CREEP_MM_S) {
    speed = RACE_CREEP_MM_S;
  }
  if (!(mission == PASS && race_lap == 0U) && remain < RACE_APPROACH_MM) {
    if (speed > RACE_CREEP_MM_S) {
      speed = RACE_CREEP_MM_S + remain * (speed - RACE_CREEP_MM_S) / RACE_APPROACH_MM;
    }
  }
  Drive(speed, steering, now);
}

void CarRace_Init(void)
{
  RaceEncoder_Init();
  RaceIO_Init();
}

uint8_t CarRace_Busy(void)
{
  return race_state == ARMED || race_state == RUN;
}

static uint8_t CheckOdom(const RacePeer *peer, uint32_t now)
{
  if (now - peer->received_at > RACE_ODOM_LINK_MS) { End(FAULT, LINK_LOST, now); return 0U; }
  if (peer->distance_mm > 102000U || race_distance_mm < -20 || race_distance_mm > 102000) {
    End(FAULT, BAD_ODOMETRY, now);
    return 0U;
  }
  if (role == 1U) {
    race_odom_gap_mm = (int32_t)race_odom_start_gap_mm + (int32_t)peer->distance_mm - race_distance_mm;
    if (race_odom_gap_mm <= RACE_ODOM_MIN_MM) { End(FAULT, TOO_CLOSE, now); return 0U; }
    if (race_odom_gap_mm > RACE_ODOM_MAX_GAP_MM) { End(FAULT, BAD_ODOMETRY, now); return 0U; }
    /* 领车到点后不再爬行补距，避免在没有实测车距时继续接近静止车辆喵 */
    if (peer->state == DONE) { End(DONE, 0U, now); return 0U; }
  } else if (peer->state == DONE) {
    End(FAULT, PEER_STOP, now);
    return 0U;
  }
  return 1U;
}

void CarRace_Run(uint32_t now, uint8_t keys)
{
  RacePeer peer = {0};
  const uint8_t fresh = RaceIO_Peer(&peer, now);
  race_range_mm = RaceIO_Range(now);

  if (keys & CAR_PANEL_STOP) {
    if (race_state == ARMED || race_state == RUN) { End(FAULT, STOP_KEY, now); }
  } else if ((keys & CAR_PANEL_SELECT) && race_state != ARMED && race_state != RUN) {
    Arm(now);
  }
  const uint8_t match = fresh && peer.role == (role ^ 1U) && peer.mission == mission;
  if (race_state == ARMED) {
    if (now - armed_at > RACE_ARM_TIMEOUT_MS) { End(FAULT, TIMEOUT, now); }
    else if (mission == SOLO) { Start(now); }
    else if (match && (!NeedsFrontRange() || race_range_mm > RACE_SAFE_MIN_MM)) {
      if (role == 1U && peer.state == ARMED && peer.session != 0U) { session = peer.session; }
      if (peer.session == session && session != 0U &&
          ((role == 0U && peer.state == ARMED) || (role == 1U && peer.state == RUN))) { Start(now); }
    }
  }
  if (race_state == RUN) {
    race_elapsed_ms = now - armed_at;
    if (now - started_at > RACE_RUN_TIMEOUT_MS) { End(FAULT, TIMEOUT, now); }
    else if (!RaceEncoder_Ready()) { End(FAULT, BAD_ENCODER, now); }
    else if (mission != SOLO && (!match || peer.session != session)) { End(FAULT, LINK_LOST, now); }
    else if (mission != SOLO && peer.state == ARMED && race_elapsed_ms <= RACE_LINK_TIMEOUT_MS) { StopDrive(); }
    else if (mission != SOLO && peer.state != RUN && peer.state != DONE) { End(FAULT, PEER_STOP, now); }
    else if (NeedsFrontRange() && race_range_mm == 0U) { End(FAULT, RANGE_LOST, now); }
    else if (NeedsFrontRange() && race_range_mm <= RACE_SAFE_MIN_MM) { End(FAULT, TOO_CLOSE, now); }
    else if (mission == INTERCEPT && peer.state == DONE) { End(DONE, 0U, now); }
    else if (mission != ODOM_FOLLOW || CheckOdom(&peer, now)) { RunRoute(now, &peer); }
  }
  if (now - sent_at >= RACE_LINK_PERIOD_MS && mission > SOLO) {
    sent_at = now;
    const int32_t speed = (race_left_mm_s + race_right_mm_s) / 2;
    const uint32_t distance = race_distance_mm < -20 ? UINT32_MAX :
                              (uint32_t)(race_distance_mm < 0 ? 0 : race_distance_mm);
    const RacePeer sample = {role, mission, race_state, race_lap, merge_bits, ++sequence,
                             session, (uint16_t)Bound(speed, 0, RACE_MAX_SPEED_MM_S), 0U, distance};
    RaceIO_Send(&sample);
  }
  RaceIO_Signal(race_state == DONE && now - result_at < 450U);
}
