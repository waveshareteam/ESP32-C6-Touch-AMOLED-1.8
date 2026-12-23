# 00_bsp_quickstart

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过托管 BSP 启动显示屏和触摸芯片。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 开发板和 USB 数据线。

## 怎么运行

激活 ESP-IDF v6.1.1 环境，在本示例目录中运行以下命令。

```bash
idf.py set-target esp32c6 build flash monitor
```

## 预期现象

屏幕显示硬件版本和分辨率。轻点 **Touch**，屏幕和串口都会显示 `Touch input detected`。

## 常见问题

如果显示 `Touch is unavailable`，运行[硬件检测示例](../00_board_check/README_ZH.md)检查触摸芯片识别结果。
