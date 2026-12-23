# V1_08_LVGL_Animation

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Show an interactive LVGL animation with the bundled `ui_a` library.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_08_LVGL_Animation.ino](V1_08_LVGL_Animation.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Touch the panel to update the X and Y coordinates. Drag the slider to change its value.

## Troubleshooting

Keep the supplied `lv_conf.h` alongside the LVGL library.
