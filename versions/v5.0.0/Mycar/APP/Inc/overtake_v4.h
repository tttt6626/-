#ifndef OVERTAKE_V4_H
#define OVERTAKE_V4_H

#include <stdint.h>

#define PASS_CRUISE_MM_S 300

/* 第二次 B 点窗口随首圈路线变化，按已有实测圈长差估算，须按各车实际摆位复测喵 */
/* 首圈从起点到 700 mm 持续优先跟右侧外圈，未见右侧有效黑线时不强制右转喵 */
#define PASS_CAR1_B1_IN_MM 0
#define PASS_CAR1_B1_OUT_MM 700
#define PASS_CAR1_B2_IN_MM 5500
#define PASS_CAR1_B2_OUT_MM 6150
#define PASS_CAR2_B1_IN_MM 180
#define PASS_CAR2_B1_OUT_MM 500
#define PASS_CAR2_B2_IN_MM 5500
#define PASS_CAR2_B2_OUT_MM 6100

static inline int8_t Pass_Branch(uint8_t role, int32_t mm)
{
  if (role == 0U) {
    if (mm >= PASS_CAR1_B1_IN_MM && mm <= PASS_CAR1_B1_OUT_MM) { return 1; }
    if (mm >= PASS_CAR1_B2_IN_MM && mm <= PASS_CAR1_B2_OUT_MM) { return -1; }
  } else {
    if (mm >= PASS_CAR2_B1_IN_MM && mm <= PASS_CAR2_B1_OUT_MM) { return -1; }
    if (mm >= PASS_CAR2_B2_IN_MM && mm <= PASS_CAR2_B2_OUT_MM) { return 1; }
  }
  return 0;
}

/* 用两轮均速闭环稳住车身目标速度，左右差速仍交给循迹；不按里程切换速度喵 */
static inline int32_t Pass_Duty(int32_t left, int32_t right, int32_t limit)
{
  const int32_t error = PASS_CRUISE_MM_S - (left + right) / 2;
  const int32_t request = 25 + error / 18;
  return request < 0 ? 0 : (request > limit ? limit : request);
}

#endif
