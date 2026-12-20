#include <assert.h>
#include <stdio.h>
#include "../APP/Src/car_race.c"

volatile uint8_t car_test_active, car_line_valid = 1U;
volatile int32_t race_distance_mm, race_left_mm_s = 330, race_right_mm_s = 330;
static RacePeer incoming;
static RacePeer outgoing;
static uint8_t link_ok = 1U, motor_enabled;
static uint16_t gap = 250U;
static int8_t selected_side;

void RaceEncoder_Init(void) { }
void RaceIO_Init(void) { }
void RaceEncoder_ZeroTrip(void) { race_distance_mm = 0; }
uint8_t RaceEncoder_Ready(void) { return 1U; }
uint8_t RaceIO_Peer(RacePeer *sample, uint32_t now) { (void)now; *sample = incoming; return link_ok; }
uint16_t RaceIO_Range(uint32_t now) { (void)now; return gap; }
uint8_t RaceIO_Send(const RacePeer *sample) { outgoing = *sample; return 1U; }
void RaceIO_Signal(uint8_t enabled) { (void)enabled; }
int32_t CarGray_ReadBranch(int8_t side) { selected_side = side; return 0; }
void CarMotor_EnableForward(void) { motor_enabled = 1U; }
void CarMotor_Stop(void) { motor_enabled = 0U; }
void CarMotor_WriteDuty(int32_t left, int32_t right, uint32_t elapsed)
{ (void)elapsed; assert(motor_enabled && left >= 0 && right >= 0); }

int main(void)
{
  /* 未标定不能启动，标定后跑通外圈选路和提前停车喵 */
  race_mission = SOLO;
  CarRace_Run(1, CAR_PANEL_SELECT);
  assert(race_state == FAULT && race_fault == BAD_CONFIG && !motor_enabled);
  race_outer = (Route){5000, 800, 1000, 2100, 2500, 1};
  race_inner = (Route){4500, 800, 1000, 1600, 2000, -1};
  race_stop_advance_mm = 30;
  race_map_confirmed = 1;
  CarRace_Run(20, CAR_PANEL_SELECT);
  assert(race_state == RUN && motor_enabled);
  race_distance_mm = 900;
  CarRace_Run(80, 0);
  assert(selected_side == 1);
  race_distance_mm = 4970;
  CarRace_Run(100, 0);
  assert(race_state == DONE && !motor_enabled);

#if RACE_ENABLE_HCSR04
  /* 追车只有收到同会话的开始帧后才跑，失联会停车喵 */
  race_mission = FOLLOW;
  race_role = 1;
  incoming = (RacePeer){0, FOLLOW, ARMED, 0, 0, 0, 41, 0, 0, 0};
  CarRace_Run(200, CAR_PANEL_SELECT);
  assert(race_state == ARMED && !motor_enabled && outgoing.session == 41);
  incoming.state = RUN;
  incoming.speed_mm_s = 330;
  CarRace_Run(260, 0);
  assert(race_state == RUN && motor_enabled);
  link_ok = 0;
  CarRace_Run(270, 0);
  assert(race_state == FAULT && race_fault == LINK_LOST && !motor_enabled);
  link_ok = 1;

  /* 外圈合流前停车，收到内圈已清空的标志才继续喵 */
  race_role = 0;
  race_mission = PASS;
  incoming = (RacePeer){1, PASS, ARMED, 0, 0, 0, 0, 0, 0, 0};
  CarRace_Run(400, CAR_PANEL_SELECT);
  assert(race_state == ARMED);
  incoming.session = outgoing.session;
  CarRace_Run(460, 0);
  incoming.state = RUN;
  race_distance_mm = 2150;
  CarRace_Run(520, 0);
  assert(race_state == RUN && !motor_enabled);
  incoming.merge_bits = 1;
  CarRace_Run(580, 0);
  assert(motor_enabled);
  CarRace_Run(600, CAR_PANEL_STOP);
  assert(race_state == FAULT && race_fault == STOP_KEY && !motor_enabled);
#endif

  /* 没有前向测距也能进入独立的里程测试档；估算间距过小必须停车喵 */
  race_role = 1;
  race_mission = ODOM_FOLLOW;
  race_chase_offset_mm = 350;
  gap = 0;
  incoming = (RacePeer){0, ODOM_FOLLOW, ARMED, 0, 0, 0, 42, 0, 700, 0};
  CarRace_Run(700, CAR_PANEL_SELECT);
  assert(race_state == ARMED && !motor_enabled);
  incoming.state = RUN;
  incoming.speed_mm_s = 150;
  incoming.received_at = 760;
  incoming.distance_mm = 50;
  CarRace_Run(760, 0);
  assert(race_state == RUN && motor_enabled && race_odom_gap_mm == 250 && race_target_mm_s == 150);
  race_distance_mm = 95;
  CarRace_Run(780, 0);
  assert(race_state == FAULT && race_fault == TOO_CLOSE && !motor_enabled);
  incoming.state = ARMED;
  incoming.session = 43;
  CarRace_Run(900, CAR_PANEL_SELECT);
  incoming.state = RUN;
  incoming.received_at = 950;
  CarRace_Run(950, 0);
  assert(race_state == RUN && motor_enabled);
  CarRace_Run(950 + RACE_ODOM_LINK_MS + 1, 0);
  assert(race_state == FAULT && race_fault == LINK_LOST && !motor_enabled);
  puts("Race state checks passed");
  return 0;
}
