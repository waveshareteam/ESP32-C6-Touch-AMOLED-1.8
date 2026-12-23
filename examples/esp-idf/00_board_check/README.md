# 00_board_check

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Read the chip revision, memory sizes and BSP capabilities over USB serial.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable.

## How to Run

Activate ESP-IDF v6.1.1 and run the following command in this example directory.

```bash
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

The log lists the detected board variant, 368 × 448 display, 16 MB flash and zero PSRAM.

## Troubleshooting

The variant check uses the touch controller. If detection fails, the log reports that no supported controller was found.
