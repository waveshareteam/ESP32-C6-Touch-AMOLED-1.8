# 00_bsp_quickstart

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Start the display and touch controller through the managed BSP.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable.

## How to Run

Activate ESP-IDF v6.1.1 and run the following command in this example directory.

```bash
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

The screen shows the board variant and resolution. Tap **Touch** to see `Touch input detected` on screen and in the log.

## Troubleshooting

If the screen says `Touch is unavailable`, run [the board check](../00_board_check/) to check controller detection.
