# 01_AXP2101

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Configure the AXP2101 power rails and charging parameters with the bundled [XPowersLib](https://github.com/lewisxhe/XPowersLib) port.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable. Disconnect external loads before running.

## How to Run

Activate ESP-IDF v6.1.1 and run these commands in this example directory.

```bash
python -m pip install --upgrade esp-bmgr-assist
idf.py bmgr -b esp32_c6_touch_amoled_1_8
idf.py set-target esp32c6
idf.py build flash monitor
```

## Expected Result

The log shows the enable state and voltage of each rail, then reports battery and USB power status.

## Troubleshooting

The example changes output voltages. Keep the AXP2101 defaults under **XPowersLib Configuration** in `idf.py menuconfig`, including the disabled interrupt pin (`-1`).
