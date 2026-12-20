#ifndef RACE_CONFIG_H
#define RACE_CONFIG_H

/* 默认保留试车模式。准备比赛时先填写现场参数，再用 Watch 选择任务喵 */
#define RACE_UART_BAUD 115200U
#ifndef RACE_ENABLE_HCSR04
#define RACE_ENABLE_HCSR04 0U
#endif
/* 仅在实测模块用长回波表示超量程、且两车防撞实测通过后才启用喵 */
#define RACE_HCSR04_LONG_ECHO_CLEAR 0U
#define RACE_LINK_PERIOD_MS 60U
#define RACE_LINK_TIMEOUT_MS 350U
#define RACE_RANGE_TIMEOUT_MS 220U
#define RACE_ARM_TIMEOUT_MS 10000U
#define RACE_RUN_TIMEOUT_MS 90000U

/* 以下仅为起步调参值，不代表实车能在该距离内刹停，正式测试前应测量余量喵 */
#define RACE_SAFE_MIN_MM 160
#define RACE_FOLLOW_GAP_MM 250
#define RACE_INTERCEPT_GAP_MM 350
#define RACE_APPROACH_MM 450
#define RACE_CREEP_MM_S 110
#define RACE_FORK_MM_S 180
#define RACE_MAX_SPEED_MM_S 1200
#define RACE_MAX_DIFF_MM_S 130
#define RACE_STEERING_DIV 28

/* 仅供同外圈低速测试；制动距离与累计打滑误差需要在实车上另行核对喵 */
#define RACE_ODOM_MAX_MM_S 180
#define RACE_ODOM_TARGET_MM 250
#define RACE_ODOM_MIN_MM 160
#define RACE_ODOM_MAX_GAP_MM 650
#define RACE_ODOM_LINK_MS 160U
/* 轮速环整数系数：分母越小，对应项的作用越大。先只调比例，再调积分喵 */
#define RACE_PI_FF_OFFSET 12
#define RACE_PI_FF_DIV 45
#define RACE_PI_KP_DIV 35
#define RACE_PI_KI_DIV 12000

#endif
