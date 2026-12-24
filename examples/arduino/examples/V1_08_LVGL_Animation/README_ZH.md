# V1_08_LVGL_Animation

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用随附的 `ui_a` 库显示 LVGL 交互动画。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_08_LVGL_Animation.ino](V1_08_LVGL_Animation.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

触摸面板可更新 X、Y 坐标，拖动滑块可改变数值。

## 常见问题

请将随附的 `lv_conf.h` 保留在 LVGL 库目录旁。
