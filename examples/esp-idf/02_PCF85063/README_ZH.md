# 02_PCF85063

[English](README.md) | [简体中文](README_ZH.md)

## 功能

检查板载 PCF85063A 实时时钟，在日期时间无效时初始化。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 开发板和 USB 数据线。

## 怎么运行

激活 ESP-IDF v6.1.1 环境，在本示例目录中运行以下命令。

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_c6_touch_amoled_1_8
idf.py set-target esp32c6
idf.py build flash monitor
```

## 预期现象

串口每秒输出一次日期、时间和星期。

## 常见问题

已有有效时间会保留。时间超出检查范围时，程序写入 2026 年 1 月 1 日零时。
