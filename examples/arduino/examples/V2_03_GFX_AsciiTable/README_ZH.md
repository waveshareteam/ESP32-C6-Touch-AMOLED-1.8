# V2_03_GFX_AsciiTable

[English](README.md) | [简体中文](README_ZH.md)

## 功能

绘制带十六进制行列标记的字符表。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_03_GFX_AsciiTable.ino](V2_03_GFX_AsciiTable.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

屏幕显示黑底白字的字符表。

## 常见问题

字符表仅在启动时绘制一次，随后保持静止。
