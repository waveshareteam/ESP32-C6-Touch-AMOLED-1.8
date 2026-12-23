# V2_05_GFX_PCF85063_simpleTime

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Display the PCF85063A date and time with Arduino GFX.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V2 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V2_05_GFX_PCF85063_simpleTime.ino](V2_05_GFX_PCF85063_simpleTime.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The date and time refresh once per second on a white background.

## Troubleshooting

Each restart writes the preset date and time to the RTC, starting on 24 September 2024.
