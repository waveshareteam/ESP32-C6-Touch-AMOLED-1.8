# Firmware

[English](README.md) | [简体中文](README_ZH.md)

Ready-to-flash firmware tested on the ESP32-C6-Touch-AMOLED-1.8 board. Each file is a merged image flashed at `0x0`; the date (or upstream version) in the file name is its version. Older versions are kept; the newest is listed first.

| File | Purpose |
| --- | --- |
| `ESP32-C6-Touch-AMOLED-1.8_FactoryOnly_20251222.bin` | Factory firmware, restores the out-of-box demo |

Back up any data you need before erasing the entire flash. In the firmware folder, replace `PORT` with the board’s serial port.

```bash
python -m pip install esptool
python -m esptool --chip esp32c6 --port PORT erase-flash
python -m esptool --chip esp32c6 --port PORT write-flash 0x0 ESP32-C6-Touch-AMOLED-1.8_FactoryOnly_20251222.bin
```

Factory firmware source is currently not included in this repository.
