# V2_01_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 Arduino GFX 绘制文字。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V2 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V2_01_HelloWorld.ino](V2_01_HelloWorld.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

先显示红色的 Hello World，五秒后不同颜色的文字会出现在随机位置。

## 常见问题

未找到 XCA9554 时程序会停在初始化阶段，不会绘制文字。
