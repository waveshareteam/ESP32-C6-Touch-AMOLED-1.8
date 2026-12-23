# V1_16_LVGL_Sqprj

[English](README.md) | [简体中文](README_ZH.md)

## 功能

显示带亮度控制和网络时间的 LVGL 仪表盘。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_16_LVGL_Sqprj.ino](V1_16_LVGL_Sqprj.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

调节亮度控件可改变屏幕亮度，网络校时成功后时钟会更新。

## 常见问题

如需联网校时，请在上传前在本地设置 `SSID` 和 `PWD`，草图使用 UTC+8。
