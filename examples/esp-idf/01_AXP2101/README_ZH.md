# 01_AXP2101

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用工程内的 [XPowersLib](https://github.com/lewisxhe/XPowersLib) 移植版设置 AXP2101 各路电源和充电参数。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 开发板和 USB 数据线。 运行前请断开外部负载。

## 怎么运行

激活 ESP-IDF v6.1.1 环境，在本示例目录中运行以下命令。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_c6_touch_amoled_1_8
idf.py set-target esp32c6
idf.py build flash monitor
```

## 预期现象

串口列出各路电源的开关状态与电压，随后输出电池和 USB 供电状态。

## 常见问题

本示例会改变输出电压。请在 `idf.py menuconfig` 的 **XPowersLib Configuration** 中保留 AXP2101 默认设置，包括禁用的中断引脚（`-1`）。
