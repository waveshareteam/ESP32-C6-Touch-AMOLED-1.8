# V1_11_LVGL_QMI8658_ui

[English](README.md) | [简体中文](README_ZH.md)

## 功能

使用 LVGL 绘制 QMI8658 的三轴加速度曲线。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_11_LVGL_QMI8658_ui.ino](V1_11_LVGL_QMI8658_ui.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

倾斜开发板，观察红、绿、蓝三条曲线的变化。

## 常见问题

图表每轴保留 20 个点，纵轴范围固定为 −3 至 3。
