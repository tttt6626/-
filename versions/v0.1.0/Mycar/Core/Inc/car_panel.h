#ifndef CAR_PANEL_H
#define CAR_PANEL_H

#include <stdint.h>

#define CAR_PANEL_SELECT 1U
#define CAR_PANEL_STOP   2U

typedef enum
{
  CAR_STOP = 0,
  CAR_STRAIGHT,
  CAR_TRACK
} CarMode;

void CarPanel_Init(void);
uint8_t CarPanel_ReadKeys(void);
void CarPanel_Show(uint8_t active);

#endif
