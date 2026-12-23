# V2_04_GFX_FT3168_Image

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过触摸切换四幅内置 RGB565 图片。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_04_GFX_FT3168_Image.ino](V2_04_GFX_FT3168_Image.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

屏幕完成颜色测试后显示 Touch me，点击屏幕即可逐张切换图片。

## 常见问题

请将 `16Bit_368x448px.h` 保留在草图目录中，图片会直接编入程序。 本版使用 CST820 触摸芯片。
