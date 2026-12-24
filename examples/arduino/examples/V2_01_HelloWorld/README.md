# V2_01_HelloWorld

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Draw text with Arduino GFX.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V2 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V2_01_HelloWorld.ino](V2_01_HelloWorld.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

A red Hello World message appears. After five seconds, more messages appear at random positions in different colors.

## Troubleshooting

If the XCA9554 cannot be found, setup stops before drawing any text.
