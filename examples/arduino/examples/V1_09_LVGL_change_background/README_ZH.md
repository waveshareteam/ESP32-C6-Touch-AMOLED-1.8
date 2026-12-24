# V1_09_LVGL_change_background

[English](README.md) | [简体中文](README_ZH.md)

## 功能

通过 `ui_b` 在浅色和深色 LVGL 界面之间切换。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_09_LVGL_change_background.ino](V1_09_LVGL_change_background.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

点击屏幕按钮，背景会渐变切换，再次点击即可返回。

## 常见问题

请点击按钮切换画面，点击其他位置不会改变背景。
