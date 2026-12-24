# 00_bsp_quickstart

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 ESP Board Manager 启动显示屏和触摸芯片。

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

屏幕显示硬件版本和分辨率。轻点 **Touch**，屏幕和串口都会显示 `Touch input detected`。

## 常见问题

如果屏幕未启动，请运行[硬件检测示例](../00_board_check/README_ZH.md)检查触摸芯片识别结果。启用 microSD 后请先查看挂载日志。
