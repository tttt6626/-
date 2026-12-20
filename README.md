# 双车追逐行驶系统

STM32F407VET6 双车竞赛工程：Mycar（A 车）与 Car2（B 车）。

当前发行版为 [V6.01](https://github.com/tttt6626/-/releases/tag/v6.0.1)，Git 标签为 `v6.0.1`。本次发布归档当前两车最新版源码，工程仍位于 `versions/v6.0.0/`，不改变固件行为或旧版目录。

| 目录 | 内容 |
|---|---|
| `versions/v6.0.0/` | 最新版两车工程：A 车双超声波、B 车单超声波 |
| `versions/v1.0.0/` 至 `versions/v5.0.0/` | 两车历次独立发布源码（含 v1.1.0） |
| `versions/v0.1.0/` 至 `versions/v0.3.0/` | 原 Mycar Git 标签的源码快照 |
| `versions/working-0.3/` | 未带版本号的桌面 Mycar、Car2 工程各自当前源码 |

各车型目录独立构建。使用 Keil µVision 打开对应 `MDK-ARM/*.uvprojx`，安装工程要求的 STM32F4 Device Pack 和编译器后重新生成固件。CubeMX 配置用于参考：应用层另有外设初始化，重新生成前请先提交，生成后核对 APP 源文件和 HAL 配置是否保留。

仓库收录源码、工程配置、随附 HAL/CMSIS、测试源码和工程目录内的说明；不包含生成的烧录文件、Keil 本机调试缓存和桌面比赛报告。各车接线、角色与任务参数以对应版本代码为准。首次试车先架空，编译成功不等于实车验收。
