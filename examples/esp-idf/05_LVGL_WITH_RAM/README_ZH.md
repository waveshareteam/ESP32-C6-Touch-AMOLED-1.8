# 05_LVGL_WITH_RAM

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用片内 RAM 作为显示缓冲区，运行 LVGL 音乐演示。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 开发板和 USB 数据线。默认无卡启动，同时使用卡和屏幕前请核对[共用 SPI2 的接线与启动顺序](../../../README_ZH.md#esp-idf)。

## 怎么运行

激活 ESP-IDF v6.1.1 环境，在本示例目录中运行以下命令。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_c6_touch_amoled_1_8
idf.py set-target esp32c6
idf.py build flash monitor
```

## 预期现象

屏幕显示音乐播放器界面，串口输出 `LVGL music demo is ready`。

## 常见问题

此示例只演示界面。测试音频播放请使用对应硬件版本的 Arduino ES8311 草图。
