# V1_10_LVGL_PCF85063_simpleTime

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Show the PCF85063A clock in an LVGL label.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_10_LVGL_PCF85063_simpleTime.ino](V1_10_LVGL_PCF85063_simpleTime.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The initial message changes to a two-line time and date display that updates every second.

## Troubleshooting

Each restart overwrites the RTC with a preset time on 24 September 2024.
