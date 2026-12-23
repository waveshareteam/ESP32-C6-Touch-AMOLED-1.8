# V1_16_LVGL_Sqprj

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Display an LVGL dashboard with brightness control and network time.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_16_LVGL_Sqprj.ino](V1_16_LVGL_Sqprj.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Adjust the brightness control to change screen brightness. The clock updates after network synchronization.

## Troubleshooting

Set `SSID` and `PWD` locally before uploading for Wi-Fi time sync. The sketch uses UTC+8.
