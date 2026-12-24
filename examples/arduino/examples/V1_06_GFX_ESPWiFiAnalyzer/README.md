# V1_06_GFX_ESPWiFiAnalyzer

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Scan nearby 2.4 GHz Wi-Fi networks and graph signal strength by channel.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_06_GFX_ESPWiFiAnalyzer.ino](V1_06_GFX_ESPWiFiAnalyzer.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

The chart shows network names, signal levels, and quieter channels.

## Troubleshooting

The sketch pauses for three seconds between scans and needs no Wi-Fi credentials.
