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
#define BENCH_STRAIGHT_RUN 3U
#define BENCH_STRAIGHT_STOP 4U
#define BENCH_STRAIGHT_PERIOD_MS 50U
#define BENCH_STRAIGHT_TIMEOUT_MS 200U

volatile uint32_t car_sync_tx_frames, car_sync_rx_frames;
volatile uint8_t car_sync_remote_active;

static uint8_t BenchReceiveStraight(uint8_t keys, uint32_t now)
{
  static uint16_t accepted_session, blocked_session;
  static uint8_t last_sequence;
  RacePeer peer = {0};
  const uint8_t is_command = RaceIO_Peer(&peer, now) && peer.role == 0U &&
      peer.mission == 0U && peer.session != 0U &&
      (peer.state == BENCH_STRAIGHT_RUN || peer.state == BENCH_STRAIGHT_STOP);
  const uint8_t run = is_command && peer.state == BENCH_STRAIGHT_RUN &&
      now - peer.received_at <= BENCH_STRAIGHT_TIMEOUT_MS && race_mission == 0U;

  /* 本地停车、远端取消或超时后锁住本次会话，恢复通信也不会自行起步喵 */
  if ((keys & CAR_PANEL_STOP) || (car_sync_remote_active && !run)) {
    if (is_command) { blocked_session = peer.session; }
    else if (car_sync_remote_active) { blocked_session = accepted_session; }
    car_sync_remote_active = 0U;
    car_test_command = CAR_STOP;
    return 1U;
  }
  if (is_command && peer.state == BENCH_STRAIGHT_STOP) { blocked_session = peer.session; }
  if (!run || peer.session == blocked_session) { return 0U; }
  if (!car_sync_remote_active && (car_test_active != CAR_STOP || car_test_command != CAR_STOP)) {
    blocked_session = peer.session;
    return 0U;
  }
  if (!car_sync_remote_active || peer.sequence != last_sequence) { ++car_sync_rx_frames; }
  accepted_session = peer.session;
  last_sequence = peer.sequence;
  car_sync_remote_active = 1U;
  car_test_command = CAR_STRAIGHT;
  return 1U;
}

static uint8_t BenchSendStraight(uint32_t now)
{
  static uint16_t session;
  static uint8_t was_straight, stop_pending, sequence;
  static uint32_t last_sent;
  const uint8_t straight = race_mission == 0U && car_test_active == CAR_STRAIGHT;
  const uint8_t changed = straight != was_straight;
  if (changed) {
    if (straight) {
      if (session == 0U) { session = (uint16_t)now; }
      if (++session == 0U) { ++session; }
    }
    stop_pending = !straight;
    was_straight = straight;
  }
  if (!straight && !stop_pending) { return 0U; }
  if (changed || stop_pending || now - last_sent >= BENCH_STRAIGHT_PERIOD_MS) {
    const RacePeer packet = {0U, 0U, straight ? BENCH_STRAIGHT_RUN : BENCH_STRAIGHT_STOP,
                             0U, 0U, (uint8_t)(sequence + 1U), session, 0U, 0U, 0U};
    if (RaceIO_Send(&packet)) {
      ++sequence;
      ++car_sync_tx_frames;
      last_sent = now;
      stop_pending = 0U;
    }
  }
  return 1U;
}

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
    CarPanel_ShowCounts(race_left_counts, race_right_counts, race_distance_mm, now);
    HAL_Delay(APP_LOOP_DELAY_MS);
    return;
  }
  if (race_screen) {
    race_screen = 0U;
    CarPanel_ClearRace();
  }
  const uint8_t remote_handled = race_role == 1U && BenchReceiveStraight(keys, now);
  if ((keys & CAR_PANEL_STOP) != 0U)
  {
    car_test_command = CAR_STOP;
  }
  else if (!remote_handled && (keys & CAR_PANEL_SELECT) != 0U)
  {
    /* 试车模式沿用停车 → 直行 → 循迹 → 停车，切档后这一轮就执行喵 */
    car_test_command = (car_test_active == CAR_TRACK) ? CAR_STOP : car_test_active + 1U;
  }

  /* 先更新电机，再显示实际状态。循迹丢线退回停车时，屏幕也显示 STOP 喵 */
  CarControl_Update();
  const uint8_t sync_sending = race_role == 0U && BenchSendStraight(now);
  if (!sync_sending && race_mission == 0U && car_test_active == CAR_STOP) {
    RaceIO_BenchLink(race_role, now);
  }
  CarPanel_Show(car_test_active);
  CarPanel_ShowCounts(race_left_counts, race_right_counts, race_distance_mm, now);
  HAL_Delay(APP_LOOP_DELAY_MS);
}
