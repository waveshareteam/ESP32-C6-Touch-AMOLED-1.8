# 固件

[English](README.md) | [简体中文](README_ZH.md)

在 ESP32-C6-Touch-AMOLED-1.8 开发板上实测过、可直接烧录的固件。每个文件都是从 `0x0` 烧录的合并镜像，文件名中的日期（或上游版本号）即版本。旧版本保留在这里，新版本排在前面。

| 文件 | 用途 |
| --- | --- |
| `ESP32-C6-Touch-AMOLED-1.8_FactoryOnly_20251222.bin` | 出厂固件，恢复开箱演示 |

擦除会清空整片 Flash，请先备份数据。在固件目录中运行以下命令，将 `PORT` 换成开发板的串口。

```bash
python -m pip install esptool
python -m esptool --chip esp32c6 --port PORT erase-flash
python -m esptool --chip esp32c6 --port PORT write-flash 0x0 ESP32-C6-Touch-AMOLED-1.8_FactoryOnly_20251222.bin
```

出厂固件源码暂未包含在本仓库中。
