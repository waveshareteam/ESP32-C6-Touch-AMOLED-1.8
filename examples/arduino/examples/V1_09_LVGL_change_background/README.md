# V1_09_LVGL_change_background

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Switch between light and dark LVGL screens with `ui_b`.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_09_LVGL_change_background.ino](V1_09_LVGL_change_background.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

Tap the on-screen button to fade to the other background, then tap again to return.

## Troubleshooting

Only the button changes the screen. Tapping elsewhere leaves the background unchanged.
