# 来源与许可

本工程按 STM32 平衡小车资料包中的 HAL 版引脚、控制参数和蓝牙协议整理，覆盖 370 和 520 两种电机。CubeMX 配置标注的原始固件包为 STM32Cube FW_F1 V1.8.5。

| 范围 | 来源和说明 |
| --- | --- |
| `Drivers/CMSIS/Include` | Arm CMSIS 内核头文件，见 [Apache-2.0](Drivers/CMSIS/LICENSE.txt) |
| `Drivers/CMSIS/Device` | ST 的 STM32F1 设备头文件，见 [随附声明](Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt) |
| `Drivers/STM32F1xx_HAL_Driver` | ST HAL 源文件和头文件，见 [随附声明](Drivers/STM32F1xx_HAL_Driver/LICENSE.txt) 和 [BSD-3-Clause 条款](LICENSES/BSD-3-Clause.txt) |
| `Core/`、`MDK-ARM/`、`BalanceCar.ioc` | 基于原工程的 ST 初始化代码、启动文件、引脚和工程配置。保留文件内的原始声明。调整了主循环、中断、PWM 初始值、栈大小及工程依赖 |
| `App/`、`tests/` | 本版编写的应用和测试，沿用资料包的控制结构、参数与硬件约定 |

本目录未包含 InvenSense DMP 固件、原资料包字库、蓝牙 APK、课程、原理图或整包资料。各组件保留原权利人的声明及适用条款。

[MIT 许可证](LICENSE) 适用于 `App/` 和 `tests/` 中的原创实现。STM32CubeMX 和 Keil 的工程配置用于复现引脚、外设和编译设置。原始整车资料包不在本仓库的授权范围内。

## 集成改动

- `Core/Src/main.c` 接入 `Car_Start` 与 `Car_Poll`，`Core/Src/stm32f1xx_it.c` 在系统节拍中检查采样超时。
- `Core/Src/tim.c` 将 PWM 初始脉宽置零，`Core/Src/gpio.c` 配置传感器中断。
- `MDK-ARM/startup_stm32f103xb.s` 调整栈空间。Keil 工程使用本版的应用模块与相对路径。
- CMSIS 内核与设备文件参见 [Apache 2.0 许可全文](Drivers/CMSIS/LICENSE.txt)，ST HAL 参见 [BSD 三条款许可](LICENSES/BSD-3-Clause.txt)。
