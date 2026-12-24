# V2_04_GFX_FT3168_Image

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Cycle through four embedded RGB565 images by touch.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V2 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V2_04_GFX_FT3168_Image.ino](V2_04_GFX_FT3168_Image.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

After a color test, tap the screen at the Touch me prompt to advance through the images.

## Troubleshooting

Keep `16Bit_368x448px.h` beside the sketch. The images are compiled into the program. This revision uses CST820 touch.
