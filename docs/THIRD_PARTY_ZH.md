# 第三方软件

[English](THIRD_PARTY.md)

本仓库包括源码示例、固件资源、受管组件引用和捆绑第三方库。

## 受管 ESP-IDF 组件

所有 ESP-IDF 示例使用 `waveshare/waveshare_boards` 0.4.1 与 `espressif/esp_board_manager`。图形示例使用 `lvgl/lvgl` 9 和 `espressif/esp_lvgl_port`。RTC 和 IMU 示例分别使用 `waveshare/pcf85063a` 和 `waveshare/qmi8658`。版本约束在各示例的 `main/idf_component.yml` 中声明。

## 捆绑库

Arduino 示例树含 LVGL、Adafruit BusIO、SensorLib、GFX Library for Arduino 等捆绑库，其上游许可证保留在各自目录中。`examples/esp-idf/01_AXP2101` 诊断工程含本地 XPowersLib 端口以支持低层 PMU 启动，文件保留上游 MIT 声明。Brookesia 应用随示例提供。

## 固件二进制

`firmware/` 中的文件是本板预编译工厂固件，请参阅 [固件说明](../firmware/README_ZH.md)。
