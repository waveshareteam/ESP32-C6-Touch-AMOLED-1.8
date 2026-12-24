# 04_QMI8658

[English](README.md) | [简体中文](README_ZH.md)

## 功能

读取 QMI8658 惯性传感器的加速度、角速度和温度。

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

倾斜、转动开发板，串口会显示三轴读数的变化，单位分别为 m/s² 和度每秒。

## 常见问题

程序会探测两个可能的 I²C 地址，数据就绪后才读取样本。
