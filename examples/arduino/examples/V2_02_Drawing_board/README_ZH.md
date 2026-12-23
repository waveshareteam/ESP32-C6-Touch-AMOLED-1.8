# V2_02_Drawing_board

[English](README.md) | [简体中文](README_ZH.md)

## 功能

用手指在屏幕上绘图。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_02_Drawing_board.ino](V2_02_Drawing_board.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

滑动手指会留下蓝色线条，串口同步输出触摸坐标。

## 常见问题

触摸初始化失败时，草图每两秒重试一次。
