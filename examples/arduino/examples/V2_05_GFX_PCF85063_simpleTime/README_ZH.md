# V2_05_GFX_PCF85063_simpleTime

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 Arduino GFX 显示 PCF85063A 的日期和时间。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_05_GFX_PCF85063_simpleTime.ino](V2_05_GFX_PCF85063_simpleTime.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

白色背景上的日期和时间每秒更新一次。

## 常见问题

每次启动都会向 RTC 写入预设日期和时间，日期为 2024 年 9 月 24 日。
