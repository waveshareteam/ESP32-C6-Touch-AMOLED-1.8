# V2_15_ES8311

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 ES8311 播放内置 PCM 片段，随后将麦克风输入回放到扬声器。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。 请连接扬声器。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_15_ES8311.ino](V2_15_ES8311.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

片段播放结束后，串口显示 `[echo] Echo start`，扬声器开始回放麦克风采集的声音。

## 常见问题

请将 `canon.h` 和随附的 ES8311 驱动文件保留在草图目录内。
