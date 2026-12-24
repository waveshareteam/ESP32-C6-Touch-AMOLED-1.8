<div align="center">
  <h1>ESP32-C6-Touch-AMOLED-1.8</h1>
  <p><strong>搭载 1.8 英寸 368 × 448 QSPI AMOLED 触摸屏的 ESP32-C6 开发板</strong></p>
  <p><a href="README.md">English</a> | <strong>简体中文</strong></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml"><img alt="构建" src="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/releases"><img alt="最新版本" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-C6-Touch-AMOLED-1.8"></a>
    <a href="LICENSE"><img alt="许可证" src="https://img.shields.io/github/license/waveshareteam/ESP32-C6-Touch-AMOLED-1.8"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-c6-touch-amoled-1.8.htm">🛒 产品</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml">📦 固件</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-1.8/">📖 文档</a>
  </p>
  <p><img src="docs/images/ESP32-C6-Touch-AMOLED-1.8.jpg" alt="ESP32-C6-Touch-AMOLED-1.8 开发板" width="500"></p>
</div>

---

## ✨ 概述

这块开发板可用于触摸界面、运动感应和音频应用。首次使用时，先运行 [00_board_check](examples/esp-idf/00_board_check/README_ZH.md)，在串口日志中查看硬件版本，再选择对应的 Arduino 草图。

| 功能 | 器件或接口 |
| --- | --- |
| 主控 | ESP32-C6，单核 RISC-V，最高 160 MHz |
| 无线通信 | 2.4 GHz Wi-Fi 6、低功耗蓝牙、IEEE 802.15.4 |
| 存储器 | 16 MB Flash，PSRAM 无 |
| 屏幕 | 1.8 英寸，368 × 448，QSPI AMOLED，I²C 电容触摸 |
| V1 显示与触摸 | SH8601，FT3168 或 FT6146 |
| V2 显示与触摸 | CO5300，CST820 |
| 电源与时钟 | AXP2101，PCF85063A |
| 运动传感器 | QMI8658 六轴 IMU |
| 音频与扩展存储 | ES8311、麦克风、扬声器接口、SPI microSD |
| 板级支持 | 托管组件 `waveshare/waveshare_boards@0.4.1` |

## 📦 快速开始

1. 在 [Build 运行记录](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml)中选择一次成功构建，下载对应示例的固件包。Arduino 包名中的 V1 或 V2 须与开发板匹配。
2. 解压下载文件及其中的 `*-combined.zip`，运行 `python -m pip install esptool`。
3. 用 USB 数据线连接开发板，进入含烧录脚本的目录。
4. 将 `PORT` 替换为开发板串口，在 Windows 下运行 `flash_combined.bat PORT`，在 Linux 下运行 `./flash_combined.sh PORT`。
5. 若未自动重启，按复位键。

恢复出厂演示时，在 [`firmware` 目录](firmware/)下载文件名带 `FactoryOnly` 的文件，按该目录的说明烧录。

## 🧪 示例

### ESP-IDF

V1 和 V2 使用[同一个板卡定义](https://github.com/waveshareteam/waveshare_boards/blob/v0.4.1/docs/BOARDS_ZH.md)。进入各工程后运行 `idf.py bmgr -b esp32_c6_touch_amoled_1_8` 选板。板包先探测 0x15（CO5300 和 CST820），再按需探测 0x38（SH8601 和 FT5x06）。只有三个图形示例使用 LVGL 9。

**microSD 与屏幕共用 SPI2。** 两版屏幕对应的 ESP-IDF 示例都只支持 GPIO0/1/2（依次为 SCK、MOSI、MISO），LCD 片选为 GPIO5，SD 片选为 GPIO6。旧卡槽接线 GPIO11/10/18 不兼容。触摸地址只能识别显示和触摸芯片，使用卡槽前请单独核对接线。

显示示例默认无卡启动。如需同时使用卡和屏幕，请在 `idf.py set-target esp32c6` 后运行 `idf.py menuconfig`，在 **AMOLED example** 中启用 `EXAMPLE_MOUNT_SD`，重新构建，并在上电前插卡。程序先将 `fs_sdcard` 挂载到 `/sdcard`，再初始化 `display_lcd`。挂载失败时停止启动，不会自动格式化。

| 示例 | 功能 |
| --- | --- |
| [00_board_check](examples/esp-idf/00_board_check/README_ZH.md) | 通过串口查看芯片版本、存储容量和开发板支持的外设。 |
| [00_bsp_quickstart](examples/esp-idf/00_bsp_quickstart/README_ZH.md) | 通过 ESP Board Manager 启动显示屏和触摸芯片。 |
| [01_AXP2101](examples/esp-idf/01_AXP2101/README_ZH.md) | 使用工程内的 [XPowersLib](https://github.com/lewisxhe/XPowersLib) 移植版设置 AXP2101 各路电源和充电参数。 |
| [02_PCF85063](examples/esp-idf/02_PCF85063/README_ZH.md) | 检查板载 PCF85063A 实时时钟，在日期时间无效时初始化。 |
| [03_esp-brookesia](examples/esp-idf/03_esp-brookesia/README_ZH.md) | 启动 ESP-Brookesia 手机界面并安装本地注册的应用。 |
| [04_QMI8658](examples/esp-idf/04_QMI8658/README_ZH.md) | 读取 QMI8658 惯性传感器的加速度、角速度和温度。 |
| [05_LVGL_WITH_RAM](examples/esp-idf/05_LVGL_WITH_RAM/README_ZH.md) | 使用片内 RAM 作为显示缓冲区，运行 LVGL 音乐演示。 |

### Arduino

V1 和 V2 草图共用[随附库](examples/arduino/libraries/)。V2 的 CST820 触摸芯片使用兼容的 `Arduino_CST816x` 驱动，触摸示例采用周期中断模式。

| 示例 | V1 | V2 | 功能 |
| --- | --- | --- | --- |
| 01_HelloWorld | [V1](examples/arduino/examples/V1_01_HelloWorld/README_ZH.md) | [V2](examples/arduino/examples/V2_01_HelloWorld/README_ZH.md) | 使用 Arduino GFX 绘制文字。 |
| 02_Drawing_board | [V1](examples/arduino/examples/V1_02_Drawing_board/README_ZH.md) | [V2](examples/arduino/examples/V2_02_Drawing_board/README_ZH.md) | 用手指在屏幕上绘图。 |
| 03_GFX_AsciiTable | [V1](examples/arduino/examples/V1_03_GFX_AsciiTable/README_ZH.md) | [V2](examples/arduino/examples/V2_03_GFX_AsciiTable/README_ZH.md) | 绘制带十六进制行列标记的字符表。 |
| 04_GFX_FT3168_Image | [V1](examples/arduino/examples/V1_04_GFX_FT3168_Image/README_ZH.md) | [V2](examples/arduino/examples/V2_04_GFX_FT3168_Image/README_ZH.md) | 通过触摸切换四幅内置 RGB565 图片。 |
| 05_GFX_PCF85063_simpleTime | [V1](examples/arduino/examples/V1_05_GFX_PCF85063_simpleTime/README_ZH.md) | [V2](examples/arduino/examples/V2_05_GFX_PCF85063_simpleTime/README_ZH.md) | 通过 Arduino GFX 显示 PCF85063A 的日期和时间。 |
| 06_GFX_ESPWiFiAnalyzer | [V1](examples/arduino/examples/V1_06_GFX_ESPWiFiAnalyzer/README_ZH.md) | — | 扫描附近的 2.4 GHz Wi-Fi 网络并按信道绘制信号强度图。 |
| 07_GFX_Clock | [V1](examples/arduino/examples/V1_07_GFX_Clock/README_ZH.md) | — | 使用 Arduino GFX 绘制模拟时钟。 |
| 08_LVGL_Animation | [V1](examples/arduino/examples/V1_08_LVGL_Animation/README_ZH.md) | — | 使用随附的 `ui_a` 库显示 LVGL 交互动画。 |
| 09_LVGL_change_background | [V1](examples/arduino/examples/V1_09_LVGL_change_background/README_ZH.md) | [V2](examples/arduino/examples/V2_09_LVGL_change_background/README_ZH.md) | 通过 `ui_b` 在浅色和深色 LVGL 界面之间切换。 |
| 10_LVGL_PCF85063_simpleTime | [V1](examples/arduino/examples/V1_10_LVGL_PCF85063_simpleTime/README_ZH.md) | — | 在 LVGL 标签中显示 PCF85063A 时钟。 |
| 11_LVGL_QMI8658_ui | [V1](examples/arduino/examples/V1_11_LVGL_QMI8658_ui/README_ZH.md) | [V2](examples/arduino/examples/V2_11_LVGL_QMI8658_ui/README_ZH.md) | 使用 LVGL 绘制 QMI8658 的三轴加速度曲线。 |
| 13_LVGL_Widgets | [V1](examples/arduino/examples/V1_13_LVGL_Widgets/README_ZH.md) | [V2](examples/arduino/examples/V2_13_LVGL_Widgets/README_ZH.md) | 在 AMOLED 屏上运行 LVGL 音乐播放器界面。 |
| 15_ES8311 | [V1](examples/arduino/examples/V1_15_ES8311/README_ZH.md) | [V2](examples/arduino/examples/V2_15_ES8311/README_ZH.md) | 通过 ES8311 播放内置 PCM 片段，随后将麦克风输入回放到扬声器。 |
| 16_LVGL_Sqprj | [V1](examples/arduino/examples/V1_16_LVGL_Sqprj/README_ZH.md) | — | 显示带亮度控制和网络时间的 LVGL 仪表盘。 |

## 🛠️ 开发环境

| 开发框架 | 版本 | 示例数 |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 7 |
| Arduino-ESP32 | `3.3.11` | 23（V1 共 14 个，V2 共 9 个） |

ESP-IDF 目标为 `esp32c6`。Arduino IDE 选择 **ESP32C6 Dev Module**，Flash 设为 **16MB**，分区方案选择 **16M Flash (3MB APP/9.9MB FATFS)**。

## 📚 资料

- [原理图（含 Rev1.1）](hardware/schematic/)
- [产品页](https://www.waveshare.com/esp32-c6-touch-amoled-1.8.htm)
- [产品文档](https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-1.8/)

## 🤝 支持

- [微雪技术支持](https://docs.waveshare.net/ESP32-C6-Touch-AMOLED-1.8/Technical-Support/)

提交问题时请附上硬件版本、示例路径、开发框架版本、固件来源、外设连接方式及复位后的串口日志。

## 📄 许可证

本仓库使用 [Apache License 2.0](LICENSE)，第三方代码的许可信息见[第三方软件说明](docs/THIRD_PARTY_ZH.md)。
