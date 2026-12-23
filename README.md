# 天猛星 MSPM0G3507 循迹底盘

> **2026-12-23 待排查**　电源灯亮、OLED 黑屏、Q1 未起跑。已通过串口引导程序烧录并校验。台架出现 `FAULT/IMU`，场地 U2 未收到回包。请先看 [12 月 24 日联调交接单](HANDOFF-2026-12-23.md)。

| 入口 | 内容 |
| --- | --- |
| [循迹程序说明](循迹程序说明.md) | 接线、按键、停车诊断和起停协议 |
| [固件构建脚本](tools/build_board.py) | 使用 TI 工具链从源码生成 `build/empty.out` 和 `build/empty.hex` |
| [MaixCAM2 停车联调](https://github.com/Chemcrin/MaixCAM2-TargetCenter/blob/e4d3bb7756706004833fa8328f590e7c249e2a2f/docs/天猛星停车联调.md) | 上位机接线、独立测试脚本及双向收发判断 |

以下内容来自 TI 原始空工程模板。当前小车的接线与操作以本页上方两份中文文档为准。

## Example Summary

Empty project using DriverLib.
This example shows a basic empty project using DriverLib with just main file
and SysConfig initialization.

## Peripherals & Pin Assignments

| Peripheral | Pin | Function |
| --- | --- | --- |
| SYSCTL |  |  |
| DEBUGSS | PA20 | Debug Clock |
| DEBUGSS | PA19 | Debug Data In Out |

## BoosterPacks, Board Resources & Jumper Settings

Visit [LP_MSPM0G3507](https://www.ti.com/tool/LP-MSPM0G3507) for LaunchPad information, including user guide and hardware files.

| Pin | Peripheral | Function | LaunchPad Pin | LaunchPad Settings |
| --- | --- | --- | --- | --- |
| PA20 | DEBUGSS | SWCLK | N/A | <ul><li>PA20 is used by SWD during debugging<br><ul><li>`J101 15:16 ON` Connect to XDS-110 SWCLK while debugging<br><li>`J101 15:16 OFF` Disconnect from XDS-110 SWCLK if using pin in application</ul></ul> |
| PA19 | DEBUGSS | SWDIO | N/A | <ul><li>PA19 is used by SWD during debugging<br><ul><li>`J101 13:14 ON` Connect to XDS-110 SWDIO while debugging<br><li>`J101 13:14 OFF` Disconnect from XDS-110 SWDIO if using pin in application</ul></ul> |

### Device Migration Recommendations
This project was developed for a superset device included in the LP_MSPM0G3507 LaunchPad. Please
visit the [CCS User's Guide](https://software-dl.ti.com/msp430/esd/MSPM0-SDK/latest/docs/english/tools/ccs_ide_guide/doc_guide/doc_guide-srcs/ccs_ide_guide.html#sysconfig-project-migration)
for information about migrating to other MSPM0 devices.

### Low-Power Recommendations
TI recommends to terminate unused pins by setting the corresponding functions to
GPIO and configure the pins to output low or input with internal
pullup/pulldown resistor.

SysConfig allows developers to easily configure unused pins by selecting **Board**→**Configure Unused Pins**.

For more information about jumper configuration to achieve low-power using the
MSPM0 LaunchPad, please visit the [LP-MSPM0G3507 User's Guide](https://www.ti.com/lit/slau873).

## Example Usage

Compile, load and run the example.
