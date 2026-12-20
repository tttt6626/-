#include <assert.h>
#include <stdio.h>
#include "car_profile.h"
#include "car_control.h"
#include "car_motor.h"
#include "overtake_v4.h"

volatile int32_t race_distance_mm, race_left_mm_s = PASS_CRUISE_MM_S;
volatile int32_t race_right_mm_s = PASS_CRUISE_MM_S;
volatile uint8_t car_gray_mask = 0x18U, car_line_valid = 1U;
static int8_t selected_side;
static int32_t base_duty;

uint32_t HAL_GetTick(void) { return 0U; }
uint8_t RaceEncoder_Ready(void) { return 1U; }
int32_t CarGray_ReadBranch(int8_t side) { selected_side = side; return 0; }
void CarMotor_Stop(void) { base_duty = 0; }
void CarMotor_EnableForward(void) { }
uint8_t CarMotor_GetDutyLimit(void) { return CAR_MOTOR_DUTY_MAX; }
void CarMotor_WriteDuty(int32_t left, int32_t right, uint32_t elapsed)
{ (void)elapsed; base_duty = (left + right) / 2; }

static void Check(int32_t mm, int8_t side)
{
  race_distance_mm = mm;
  CarControl_Update();
  assert(car_test_active == CAR_TRACK && selected_side == side && base_duty == 25);
}

int main(void)
{
#if CAR_PROFILE_ROLE == 0U
  CarControl_SetInnerTest(1U);
  const int32_t b1 = PASS_CAR1_B1_IN_MM, b2 = PASS_CAR1_B2_IN_MM;
  const int32_t exit = PASS_CAR1_B2_OUT_MM;
  const int8_t first = -1;
#else
  CarControl_SetOuterTest(1U);
  const int32_t b1 = PASS_CAR2_B1_IN_MM, b2 = PASS_CAR2_B2_IN_MM;
  const int32_t exit = PASS_CAR2_B2_OUT_MM;
  const int8_t first = 1;
#endif
  car_test_command = CAR_TRACK;
  Check(0, 0);
  Check(b1 - 1, 0);
  Check(b1, first);
  Check(3000, 0);
  Check(b2 - 1, 0);
  Check(b2, -first);
  Check(exit, -first);
  Check(exit + 1, 0);
  Check(8000, 0);
  assert(Pass_Duty(100, 100, 35) > 25 && Pass_Duty(600, 600, 35) < 25);
  puts("V4 overtake: route and constant cruise checks passed");
  return 0;
}
