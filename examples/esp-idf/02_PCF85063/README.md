# 02_PCF85063

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Check the onboard PCF85063A real-time clock and initialize invalid dates.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 / V2 board and a USB data cable.

## How to Run

Activate ESP-IDF v6.1.1 and run the following command in this example directory.

```bash
idf.py set-target esp32c6 build flash monitor
```

## Expected Result

The serial monitor prints the date, time and weekday every second.

## Troubleshooting

The example keeps a valid time. It uses 1 January 2026 at midnight if the time fails its range checks.
