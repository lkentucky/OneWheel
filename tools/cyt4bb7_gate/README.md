# CYT4BB7 电磁门测试

上电显示 `GATE TEST / LEVEL`。1 ms 定时中断采集 SAR2 的四路电感信号并滤波，前台在水平姿态假设下估算方位，屏幕每 100 ms 更新。CM7_0 运行测试，CM7_1 待机。

| 行 | 安装方向 | CYT4BB7 |
| --- | --- | --- |
| UP | 垂直 | P18.1 |
| FWD | 前向 | P18.0 |
| +120 | 正 120° 斜向 | P18.3 |
| -120 | 负 120° 斜向 | P18.2 |

P18.0 和 P18.1 在引脚参考中也被分配给增益选择。本工程将两脚用作 ADC，测试期间增益须固定。默认屏幕为 SPI1 IPS200。用 IPS114 时，将 [onewheel_platform.h](project/code/onewheel_platform.h) 中的 `BOARD_GATE_LCD_IPS114` 改为 `1` 后重编。

## 构建和下载

1. 准备 [杭电 CYT4BB7 工程](https://github.com/ZhangStudyLife/HDUASC-SmartCar-21st-FlyOverMinefield/tree/a7c223eb743d9dcca9cb05e3fea95cca1b6f1866)，对应提交 `a7c223eb743d9dcca9cb05e3fea95cca1b6f1866`。从当前目录执行 `./prepare-sdk.ps1 -TemplateRoot "D:/path/HDUASC-SmartCar-21st-FlyOverMinefield"`。脚本从参考工程复制 SDK、链接脚本和 CM0+ 启动镜像，裁掉本地 SDK 汇总头末尾的杭电应用引用。这些依赖均在本地生成。
2. 在 IAR Embedded Workbench for Arm 9.40.1 打开 [cyt4bb7.eww](project/iar/cyt4bb7.eww)，用 **Project → Batch Build** 构建 `all`，包含两个核的 Debug 配置。
3. 用 DAPLink 连接主板 SWD。激活 `cyt4bb7_cm_7_0`，选择 **Project → Download → Download active application**。CM7_0 下载配置包含 CM0+ 启动镜像和 CM7_1 HEX。完成后复位。
4. 确认 `ADC 1111`，表示四路 ADC 都有新数据。让接收板保持水平，在同一位置比较电磁门开关前后的 `RAW`、`FILT`。有信号后再观察 `B` 方位角和 `F` 场强估计。

引脚依据为 `project-main-51165c7a2c90` 的 `code/HW_Drivers/Coil/Coil.h`。解算和滤波源于 OneWheel 的 `code/Estimation/Gate`。IAR 配置基于上述杭电模板。链接脚本及启动镜像来自上述杭电模板，第三方 SDK 保留其原始声明。
