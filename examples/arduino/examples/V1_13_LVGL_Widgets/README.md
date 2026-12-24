# V1_13_LVGL_Widgets

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Run the LVGL music player interface on the AMOLED display.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_13_LVGL_Widgets.ino](V1_13_LVGL_Widgets.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The player screen opens with touch controls.

## Troubleshooting

The sketch calls `lv_demo_music()` by default. It does not play audio through the ES8311.
