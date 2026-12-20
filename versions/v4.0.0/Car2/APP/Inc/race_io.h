#ifndef RACE_IO_H
#define RACE_IO_H
#include <stdint.h>

typedef struct {
  uint8_t role, mission, state, lap, merge_bits, sequence;
  uint16_t session, speed_mm_s;
  uint32_t received_at;
  uint32_t distance_mm;
} RacePeer;

void RaceIO_Init(void);
void RaceIO_Poll(uint32_t now);
uint8_t RaceIO_Send(const RacePeer *sample);
void RaceIO_BenchLink(uint8_t role, uint32_t now);
uint8_t RaceIO_Peer(RacePeer *sample, uint32_t now);
uint16_t RaceIO_Range(uint32_t now);
void RaceIO_Signal(uint8_t enabled);
void RaceIO_SetIndicators(uint8_t light, uint8_t buzzer);

#endif
