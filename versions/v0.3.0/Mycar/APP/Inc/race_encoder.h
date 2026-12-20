#ifndef RACE_ENCODER_H
#define RACE_ENCODER_H
#include <stdint.h>

void RaceEncoder_Init(void);
void RaceEncoder_Poll(uint32_t now);
void RaceEncoder_ZeroTrip(void);
uint8_t RaceEncoder_Ready(void);

extern volatile int32_t race_left_counts, race_right_counts;
extern volatile int32_t race_left_mm_s, race_right_mm_s, race_distance_mm;

#endif
