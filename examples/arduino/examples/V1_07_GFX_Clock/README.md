# V1_07_GFX_Clock

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw an analog clock with Arduino GFX.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_07_GFX_Clock.ino](V1_07_GFX_Clock.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The hands advance on the clock face.

## Troubleshooting

The clock starts at the sketch compilation time on every reset.
