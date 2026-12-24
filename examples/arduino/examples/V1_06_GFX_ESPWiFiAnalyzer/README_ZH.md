# V1_06_GFX_ESPWiFiAnalyzer

[English](README.md) | [简体中文](README_ZH.md)

## 功能

扫描附近的 2.4 GHz Wi-Fi 网络并按信道绘制信号强度图。

## 硬件需求

ESP32-C6-Touch-AMOLED-1.8 V1 开发板和 USB 数据线。

## 怎么运行

在 Arduino IDE 中安装 Arduino-ESP32 3.3.11，将项目文件夹位置设为 `examples/arduino/`。按下表设置工具菜单，打开 [V1_06_GFX_ESPWiFiAnalyzer.ino](V1_06_GFX_ESPWiFiAnalyzer.ino) 并上传。

| 工具菜单 | 取值 |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## 预期现象

图表显示网络名称、信号强度和干扰较小的信道。

## 常见问题

两次扫描之间会暂停三秒，无需配置 Wi-Fi 密码。
