<div align="center">
  <h1>ESP32-C6-Touch-AMOLED-1.8</h1>
  <p><strong>ESP32-C6 development board with a 1.8-inch 368 × 448 QSPI AMOLED touchscreen</strong></p>
  <p><strong>English</strong> | <a href="README_ZH.md">简体中文</a></p>
  <p>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml"><img alt="Build" src="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml/badge.svg"></a>
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/releases"><img alt="Latest Release" src="https://img.shields.io/github/v/release/waveshareteam/ESP32-C6-Touch-AMOLED-1.8"></a>
    <a href="LICENSE"><img alt="License" src="https://img.shields.io/github/license/waveshareteam/ESP32-C6-Touch-AMOLED-1.8"></a>
  </p>
  <p>
    <a href="https://www.waveshare.com/esp32-c6-touch-amoled-1.8.htm">🛒 Product</a> &middot;
    <a href="https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml">📦 Firmware</a> &middot;
    <a href="examples/esp-idf/">🧩 ESP-IDF</a> &middot;
    <a href="examples/arduino/examples/">🔧 Arduino</a> &middot;
    <a href="https://docs.waveshare.com/ESP32-C6-Touch-AMOLED-1.8/">📖 Documentation</a>
  </p>
  <p><img src="docs/images/ESP32-C6-Touch-AMOLED-1.8.jpg" alt="ESP32-C6-Touch-AMOLED-1.8 development board" width="500"></p>
</div>

---

## ✨ Overview

Use this board to build touch interfaces and experiment with motion sensing and audio. Start with [00_board_check](examples/esp-idf/00_board_check/) to identify the board revision in the serial log before choosing an Arduino sketch.

| Feature | Device or interface |
| --- | --- |
| MCU | ESP32-C6, single-core RISC-V up to 160 MHz |
| Wireless | 2.4 GHz Wi-Fi 6, Bluetooth LE, IEEE 802.15.4 |
| Memory | 16 MB Flash, no PSRAM |
| Screen | 1.8-inch 368 × 448 QSPI AMOLED with I²C capacitive touch |
| V1 display and touch | SH8601 with FT3168 or FT6146 |
| V2 display and touch | CO5300 with CST820 |
| Power and clock | AXP2101 and PCF85063A |
| Motion sensor | QMI8658 six-axis IMU |
| Audio and storage | ES8311, microphone, speaker connector and SPI microSD |
| Board support | Managed component `waveshare/waveshare_boards@0.4.1` |

## 📦 Quick Start

1. Download the example artifact from a successful [Build run](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/actions/workflows/build.yml). For Arduino, match V1 or V2 in the package name to your board.
2. Extract the download and its `*-combined.zip` archive. Install esptool with `python -m pip install esptool`.
3. Connect the board with a USB data cable and open a terminal in the folder containing the flash scripts.
4. Replace `PORT` with the board’s serial port and run `flash_combined.bat PORT` on Windows or `./flash_combined.sh PORT` on Linux.
5. Reset the board if it does not restart automatically.

To restore the factory demo, download the file with `FactoryOnly` in its name from the [`firmware` folder](firmware/) and follow the instructions there.

## 🧪 Examples

### ESP-IDF

V1 and V2 use the same [board definition](https://github.com/waveshareteam/waveshare_boards/blob/v0.4.1/docs/BOARDS.md). Select `esp32_c6_touch_amoled_1_8` in each project with `idf.py bmgr -b esp32_c6_touch_amoled_1_8`. The board package probes 0x15 (CO5300 and CST820) first, then 0x38 (SH8601 and FT5x06). Only the three graphical examples use LVGL 9.

**microSD and display on SPI2.** For either display revision, the ESP-IDF examples support only GPIO0/1/2 for SCK/MOSI/MISO, GPIO5 for LCD CS and GPIO6 for SD CS. Slots wired to GPIO11/10/18 are incompatible. Check the slot wiring separately, since the touch address only identifies the screen and touch controller.

The display examples start without a card by default. To use both devices, enable `EXAMPLE_MOUNT_SD` in **AMOLED example** with `idf.py menuconfig` after `idf.py set-target esp32c6`, then build and insert the card before powering up. The example mounts `fs_sdcard` at `/sdcard` before opening `display_lcd`. A mount failure stops startup without formatting the card.

| Example | Function |
| --- | --- |
| [00_board_check](examples/esp-idf/00_board_check/) | Read the chip revision, memory sizes and board capabilities over serial. |
| [00_bsp_quickstart](examples/esp-idf/00_bsp_quickstart/) | Start the display and touch controller using ESP Board Manager. |
| [01_AXP2101](examples/esp-idf/01_AXP2101/) | Configure the AXP2101 power rails and charging parameters with the bundled [XPowersLib](https://github.com/lewisxhe/XPowersLib) port. |
| [02_PCF85063](examples/esp-idf/02_PCF85063/) | Check the onboard PCF85063A real-time clock and initialize invalid dates. |
| [03_esp-brookesia](examples/esp-idf/03_esp-brookesia/) | Launch the ESP-Brookesia phone interface and install apps from the local registry. |
| [04_QMI8658](examples/esp-idf/04_QMI8658/) | Read acceleration, angular velocity and temperature from the QMI8658 IMU. |
| [05_LVGL_WITH_RAM](examples/esp-idf/05_LVGL_WITH_RAM/) | Run the LVGL music demo using internal RAM for display buffers. |

### Arduino

Both revisions use the [bundled libraries](examples/arduino/libraries/). V2 touch sketches use the compatible `Arduino_CST816x` driver in periodic interrupt mode for the CST820.

| Sketch | V1 | V2 | Function |
| --- | --- | --- | --- |
| 01_HelloWorld | [V1](examples/arduino/examples/V1_01_HelloWorld/) | [V2](examples/arduino/examples/V2_01_HelloWorld/) | Draw text with Arduino GFX. |
| 02_Drawing_board | [V1](examples/arduino/examples/V1_02_Drawing_board/) | [V2](examples/arduino/examples/V2_02_Drawing_board/) | Draw on the screen with a fingertip. |
| 03_GFX_AsciiTable | [V1](examples/arduino/examples/V1_03_GFX_AsciiTable/) | [V2](examples/arduino/examples/V2_03_GFX_AsciiTable/) | Display a character table with hexadecimal row and column labels. |
| 04_GFX_FT3168_Image | [V1](examples/arduino/examples/V1_04_GFX_FT3168_Image/) | [V2](examples/arduino/examples/V2_04_GFX_FT3168_Image/) | Cycle through four embedded RGB565 images by touch. |
| 05_GFX_PCF85063_simpleTime | [V1](examples/arduino/examples/V1_05_GFX_PCF85063_simpleTime/) | [V2](examples/arduino/examples/V2_05_GFX_PCF85063_simpleTime/) | Display the PCF85063A date and time with Arduino GFX. |
| 06_GFX_ESPWiFiAnalyzer | [V1](examples/arduino/examples/V1_06_GFX_ESPWiFiAnalyzer/) | — | Scan nearby 2.4 GHz Wi-Fi networks and graph signal strength by channel. |
| 07_GFX_Clock | [V1](examples/arduino/examples/V1_07_GFX_Clock/) | — | Draw an analog clock with Arduino GFX. |
| 08_LVGL_Animation | [V1](examples/arduino/examples/V1_08_LVGL_Animation/) | — | Show an interactive LVGL animation with the bundled `ui_a` library. |
| 09_LVGL_change_background | [V1](examples/arduino/examples/V1_09_LVGL_change_background/) | [V2](examples/arduino/examples/V2_09_LVGL_change_background/) | Switch between light and dark LVGL screens with `ui_b`. |
| 10_LVGL_PCF85063_simpleTime | [V1](examples/arduino/examples/V1_10_LVGL_PCF85063_simpleTime/) | — | Show the PCF85063A clock in an LVGL label. |
| 11_LVGL_QMI8658_ui | [V1](examples/arduino/examples/V1_11_LVGL_QMI8658_ui/) | [V2](examples/arduino/examples/V2_11_LVGL_QMI8658_ui/) | Plot three-axis acceleration from the QMI8658 in LVGL. |
| 13_LVGL_Widgets | [V1](examples/arduino/examples/V1_13_LVGL_Widgets/) | [V2](examples/arduino/examples/V2_13_LVGL_Widgets/) | Run the LVGL music player interface on the AMOLED display. |
| 15_ES8311 | [V1](examples/arduino/examples/V1_15_ES8311/) | [V2](examples/arduino/examples/V2_15_ES8311/) | Play an embedded PCM clip through the ES8311, then loop microphone input back to the speaker. |
| 16_LVGL_Sqprj | [V1](examples/arduino/examples/V1_16_LVGL_Sqprj/) | — | Display an LVGL dashboard with brightness control and network time. |

## 🛠️ Development Environment

| Framework | Version | Examples |
| --- | --- | ---: |
| ESP-IDF | `v6.1.1` | 7 |
| Arduino-ESP32 | `3.3.11` | 23 (14 V1 and 9 V2) |

For ESP-IDF, target `esp32c6`. In Arduino IDE, select **ESP32C6 Dev Module**, **16MB** flash and the **16M Flash (3MB APP/9.9MB FATFS)** partition scheme.

## 📚 Resources

- [Schematics including Rev1.1](hardware/schematic/)
- [Product page](https://www.waveshare.com/esp32-c6-touch-amoled-1.8.htm)
- [Documentation](https://docs.waveshare.com/ESP32-C6-Touch-AMOLED-1.8/)

## 🤝 Support

- [Open an issue](https://github.com/waveshareteam/ESP32-C6-Touch-AMOLED-1.8/issues/new/choose) for an example problem. Include the board revision, example path, framework version, firmware source, connected peripherals and serial log from reset.
- [Contact Waveshare support](https://service.waveshare.com/) for product, hardware or order questions.

## 📄 License

[Apache License 2.0](LICENSE). See [third-party notices](docs/THIRD_PARTY.md) for other licenses.
