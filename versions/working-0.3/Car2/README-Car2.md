# Car2 追逐车工程

本目录是从第一辆车 `Mycar v0.3.0`（`89d5d71`）复制的独立工程。包括应用源码、STM32F4 HAL/CMSIS、CubeMX 配置、Keil 工程及模拟测试。第一辆车继续用自己的 `Mycar` 工程，默认无线角色为 `0`。Car2 默认角色为 `1`，并且上电进入原有试车档 `race_mission=0`，电机保持停车。不要直接把 Car2 固件刷到领跑车上。

## 构建和下载

- Keil 打开 `MDK-ARM/Car2.uvprojx`，按 F7 构建。输出 `MDK-ARM/Car2/Car2.axf` 和 `Car2.hex`。
- 按实际下载器选择 CMSIS-DAP 或 ST-Link，使用 SWD。首次给 Car2 下载及试转时架空车轮，按 F8 下载。PC6 切换试车档，PC7 停车。
- CubeMX 的 `Car2.ioc` 只保留基础生成配置。应用层自行初始化新增引脚，直接重新生成 Keil 文件可能丢失 APP 和 UART 文件引用。日常调参不需要重新生成。

## 接线总表

按与 Car1 同款 STM32F407VET6、D153C、MG310 和芯路城八路灰度编写。若硬件不同，先核对模块电压、端子和输出电平再接线。每车各用一组电池，同一车内共地，两车之间不牵线。

| 项目 | Car2 接法 |
|---|---|
| 2S 电池 | 正极经保险丝接 D153C `J8-1 VIN_SW`，负极接 `J8-2 GND` |
| 主控、灰度电源 | D153C `J5 5V/GND` 分别接 STM32 `5V/GND` 和灰度模块 `5V/GND`；STM32 不并接第二路 5 V |
| 左轮电机、控制 | 电机 `AO1/AO2`；`PA6/PB0/PB1 → PWMA/AIN1/AIN2` |
| 右轮电机、控制 | 电机 `BO1/BO2`；`PA7/PB10/PB11 → PWMB/BIN1/BIN2` |
| 驱动使能 | `PB12 → STBY`；D153C 如使用 5 V 逻辑，七路控制信号按第一车方案用 5 V 供电的 `74AHCT245` 转换 |
| 左、右编码器 A/B | 左 `PA0/PA1`，右 `PB6/PB7`。核对实际编码器供电和输出电平，勿把电机驱动线当信号线 |
| 八路灰度输出 | 从车头前进方向的左到右：`PC0/PC1/PC2/PC3/PC4/PC5/PC8/PC9`。若模块 IO 高电平为 5 V，按第一车方案做 5 V → 3.3 V 转换 |
| OLED | `SCL/SDA → PB8/PB9`，支持 3.3 V 的 OLED 接 `3.3V/GND` |
| 按键 | `PC6` 模式／启动键、`PC7` 停车键，另一端均接地 |
| 无线串口 | 模块 `TXD → PA10`、`RXD → PA9`、`GND → GND`；固件为 `115200 8N1`，两车模块需同波特率并配对。电源和 IO 电平按实物型号确认 |
| 前向测距 | 若为 HC-SR04 类模块，`TRIG/ECHO → PB13/PB14`。常见 5 V Echo 转为 3.3 V 后进 STM32；确认模块后在 `APP/Inc/race_config.h` 开启 `RACE_ENABLE_HCSR04` |
| 声光提示 | `PD0` LED（串限流电阻）、`PD1` 蜂鸣器驱动（高电平有效），GPIO 不直接带大电流蜂鸣器 |
| SWD | `SWDIO → PA13`、`SWCLK → PA14`、`GND → GND`。若有专用 `VTref` 参考输入接 3.3 V，不并接下载器供电输出 |

## Car2 独立调试顺序

1. **确认轮向和灰度。** 在 `race_mission=0` 架空试转。轮向反了则改 `APP/Src/car_motor.c` 对应侧方向宏，或断电交换该侧两根电机线，二选一。灰度校准后看 `car_gray_mask`，确认左右探头顺序。
2. **重标编码器。** OLED 底部 `L`、`R` 两行是左右轮的有符号累计计数，上电从零开始，不填 CPR 也能显示。停车时用手分别向前转轮，正常情况下对应行增加。然后在 `APP/Src/race_encoder.c` 填 Car2 自己的 `race_left/right_cpr`、`race_left/right_circ_mm`、`race_left/right_sign`。手推 1 m，验证 `race_distance_mm` 的变化约为 1000 mm。不要照抄 Car1 的轮径、极性或直行补偿。
3. **接无线和前向测距。** 测距传感器对准领跑车尾部。停车时测已知距离，确认 Watch 的 `race_range_mm` 合理。正式双车任务需匹配任务号、配对无线并收到有效帧；控制器用前距防撞，无线不能代替测距。
4. **标定赛道与起跑位置。** 在 `APP/Src/car_race.c` 填 Car2 的 `race_outer`、需要时的 `race_inner`、`race_chase_offset_mm`。起点偏移是从 Car2 摆车基准到 A 点的沿线距离，不等于题目要求的车壳净间距。先低速验证停车和防撞距离，再提高速度。
5. **双车发车。** 验证完毕后两车设同一个任务号，例如 `race_mission=2`，各自确认 `race_map_confirmed=1`。领跑车 `race_role=0`、Car2 `race_role=1`。先按 Car2 的 PC6 备车，在 10 秒内按领跑车的 PC6。同任务、同会话且测距条件满足才会起步。任一车出现异常时使用停车键或断电。

两车应用代码已对齐。当前版本要永久保存角色、电机方向、直行补偿、编码器符号、CPR 或周长，请修改本车的 `APP/Inc/car_profile.h`。原来的 Watch 变量仍可临时调试。

详细任务编号、故障码及标定方法见同目录 `比赛调试-v0.3.0.md`。固件默认不启用测距、编码器和地图待填值，不应将编译通过当作实车验收。
