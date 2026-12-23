# 03_esp-brookesia

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Launch the ESP-Brookesia phone interface and install apps from the local registry.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable.

## How to Run

Activate ESP-IDF v6.1.1 and run the following command in this example directory.

```bash
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

The 368 × 448 dark home screen appears. Tap an app icon to open it.

## Troubleshooting

The project configures its UART console for 2,000,000 baud. Match this rate if you use an external terminal.
