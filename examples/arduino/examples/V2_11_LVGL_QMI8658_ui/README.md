# V2_11_LVGL_QMI8658_ui

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Plot three-axis acceleration from the QMI8658 in LVGL.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V2 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V2_11_LVGL_QMI8658_ui.ino](V2_11_LVGL_QMI8658_ui.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Tilt the board to change the red, green and blue traces.

## Troubleshooting

The chart keeps 20 points per axis and uses a fixed vertical scale from −3 to 3.
