# 03_esp-brookesia

[English](README.md) | [简体中文](README_ZH.md)

## 功能

启动 ESP-Brookesia 手机界面并安装本地注册的应用。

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

屏幕显示 368 × 448 的深色主界面，轻点图标即可打开应用。

## 常见问题

工程的 UART 控制台波特率为 2,000,000，使用外部串口终端时请设置相同的波特率。
