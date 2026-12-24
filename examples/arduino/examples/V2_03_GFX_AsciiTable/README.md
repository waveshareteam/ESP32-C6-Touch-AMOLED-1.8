# V2_03_GFX_AsciiTable

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Display a character table with hexadecimal row and column labels.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V2 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V2_03_GFX_AsciiTable.ino](V2_03_GFX_AsciiTable.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

A grid of white characters appears on a black background.

## Troubleshooting

The table is drawn once at startup and stays on screen.
