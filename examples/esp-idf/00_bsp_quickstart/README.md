# 00_bsp_quickstart

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Start the display and touch controller using ESP Board Manager.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable. For optional microSD, check the [shared SPI2 wiring and startup order](../../../README.md#esp-idf) before power-on.

## How to Run

Activate ESP-IDF v6.1.1 and run these commands in this example directory.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_c6_touch_amoled_1_8
idf.py set-target esp32c6
idf.py build flash monitor
```

## Expected Result

The screen shows the board variant and resolution. Tap **Touch** to see `Touch input detected` on screen and in the log.

## Troubleshooting

If the display fails to start, run [the board check](../00_board_check/) to check touch detection. With optional microSD enabled, check the mount log first.
