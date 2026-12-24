# V1_15_ES8311

[English](README.md) | [简体中文](README_ZH.md)

## What It Does

Play an embedded PCM clip through the ES8311, then loop microphone input back to the speaker.

## Hardware Required

ESP32-C6-Touch-AMOLED-1.8 V1 board and a USB data cable. Connect a speaker.

## How to Run

Install Arduino-ESP32 3.3.11 in Arduino IDE and set the sketchbook location to `examples/arduino/`. Apply these Tools settings, open [V1_15_ES8311.ino](V1_15_ES8311.ino) and upload.

| Tools menu | Value |
| --- | --- |
| Board | ESP32C6 Dev Module |
| Flash Size | 16MB (128Mb) |
| Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS) |

## Expected Result

After the clip, the serial log shows `[echo] Echo start` and the speaker reproduces microphone input.

## Troubleshooting

Keep `canon.h` and the bundled ES8311 driver files in the sketch folder.
