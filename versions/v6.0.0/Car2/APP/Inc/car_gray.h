#ifndef CAR_GRAY_H
#define CAR_GRAY_H

#include <stdint.h>

extern volatile uint8_t car_line_valid;
extern volatile uint8_t car_gray_mask;

/* 起步分岔优先选最靠近车头中轴的黑线组喵 */
#define CAR_GRAY_PREFER_CENTER 2

void CarGray_Init(void);
/* 我把线偏左记为负、偏右记为正，用 car_line_valid 区分居中和无效喵 */
int32_t CarGray_ReadSteering(void);
/* 分岔窗口中按约定左右选线，普通弯道传 0 喵 */
int32_t CarGray_ReadBranch(int8_t side);

#endif
