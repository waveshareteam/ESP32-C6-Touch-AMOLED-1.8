# 05_LVGL_WITH_RAM

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Run the LVGL music demo using internal RAM for display buffers.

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

The music player interface appears and the log reports `LVGL music demo is ready`.

## Troubleshooting

This demo exercises the interface only. Use the Arduino ES8311 sketch for audio playback.
