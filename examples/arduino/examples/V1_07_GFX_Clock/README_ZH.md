# V1_07_GFX_Clock

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 Arduino GFX 绘制模拟时钟。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_07_GFX_Clock.ino](V1_07_GFX_Clock.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

表盘上的指针随时间转动。

## 常见问题

每次复位后，时钟都从草图的编译时间开始走时。
