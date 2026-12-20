#ifndef CAR_RACE_H
#define CAR_RACE_H
#include <stdint.h>

/* 任务 0 保留旧版试车；比赛模式只在停车时切换喵 */
extern volatile uint8_t race_mission, race_role, race_state, race_fault, race_lap;
extern volatile uint16_t race_range_mm;
extern volatile uint32_t race_elapsed_ms;

void CarRace_Init(void);
void CarRace_Run(uint32_t now, uint8_t keys);
uint8_t CarRace_Busy(void);

#endif
