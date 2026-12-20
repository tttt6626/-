#ifndef CAR_GRAY_H
#define CAR_GRAY_H

#include <stdint.h>

extern volatile uint8_t car_line_valid;

void CarGray_Init(void);
/* 我把线偏左记为负、偏右记为正，用 car_line_valid 区分居中和无效喵 */
int32_t CarGray_ReadSteering(void);

#endif
