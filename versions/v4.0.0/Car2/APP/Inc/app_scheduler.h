#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H

/* 我在 CubeMX 初始化 GPIO 和 TIM3 之后调用一次喵 */
void AppScheduler_Init(void);

/* 我在 main 的 while 循环里反复调用这个入口，每次只推进一轮喵 */
void AppScheduler_Run(void);

#endif
