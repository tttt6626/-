#ifndef CAR_PANEL_H
#define CAR_PANEL_H

#include <stdint.h>

#define CAR_PANEL_SELECT 1U
#define CAR_PANEL_STOP   2U
/* 仅作屏幕标题，不改变循迹控制状态喵 */
#define CAR_PANEL_MODE_VARIABLE 3U
#define CAR_PANEL_OVERTAKE 4U
#define CAR_PANEL_MODE_OVERTAKE 4U
#define CAR_PANEL_INTERCEPT 8U
#define CAR_PANEL_MODE_NEAR 5U
#define CAR_PANEL_MODE_INTERCEPT 6U

/* 我先初始化按键和 I²C 引脚，屏幕初始化由显示任务在停车时完成喵 */
void CarPanel_Init(void);
uint8_t CarPanel_ReadKeys(void);
void CarPanel_Show(uint8_t active);
void CarPanel_ShowCounts(int32_t left, int32_t right, int32_t distance_mm, uint32_t now);
void CarPanel_ShowRace(uint32_t elapsed, int32_t speed, uint8_t state, uint8_t fault, uint32_t now);
void CarPanel_ClearRace(void);

#endif
