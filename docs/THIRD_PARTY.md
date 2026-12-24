# Third-Party Software

[简体中文](THIRD_PARTY_ZH.md)

This repository includes source examples, firmware assets, managed component references, and bundled third-party libraries.

## Managed ESP-IDF Components

All ESP-IDF examples use ESP Board Manager. The component manifests select the following board package and device or UI dependencies as needed.

- `waveshare/waveshare_boards` 0.4.1 with `espressif/esp_board_manager`
- `lvgl/lvgl` 9 and `espressif/esp_lvgl_port` for graphical examples
- `waveshare/pcf85063a`
- `waveshare/qmi8658`

Version requirements are declared in each example's `main/idf_component.yml` and resolved during the build.

## Bundled Libraries

Both Arduino revisions share bundled libraries such as LVGL, Adafruit BusIO, SensorLib, GFX Library for Arduino, and board-specific helper libraries. These libraries keep their upstream licenses in their own directories.

The `examples/esp-idf/01_AXP2101` diagnostic includes a local XPowersLib port for low-level PMU bring-up. XPowersLib files retain their upstream MIT license notices.

## Firmware Binaries

Files under `firmware/` are prebuilt factory firmware images for this board. See [firmware/README.md](../firmware/README.md) for usage notes.

## License Summary

Unless noted otherwise in a file or subdirectory, repository source and documentation are provided under the Apache License 2.0. Third-party libraries, generated assets, and firmware binaries may have additional or different license terms. Review the notices in the relevant directory before redistribution.
