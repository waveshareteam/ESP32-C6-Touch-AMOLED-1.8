# 00_board_check

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过串口读取芯片版本、存储容量和板级支持包（BSP）的功能信息。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 开发板和 USB 数据线。

## 怎么运行

激活 ESP-IDF v6.1.1 环境，在本示例目录中运行以下命令。

```bash
idf.py set-target esp32c6 build flash monitor
```

## 预期现象

日志列出识别到的硬件版本、368 × 448 分辨率、16 MB Flash 和 0 字节 PSRAM。

## 常见问题

硬件版本识别依赖触摸芯片。未检测到支持的芯片时，串口会提示识别失败。
