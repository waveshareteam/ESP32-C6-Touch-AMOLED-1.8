#include <stdint.h>

#include "dev_display_lcd.h"
#include "driver/i2c_master.h"
#include "panel_variant.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "board_check";

void app_main(void)
{
    esp_chip_info_t chip_info = {0};
    uint32_t flash_size = 0;

    esp_chip_info(&chip_info);
    ESP_ERROR_CHECK(esp_flash_get_size(NULL, &flash_size));

    ESP_LOGI(TAG, "ESP32-C6-Touch-AMOLED-1.8");
    ESP_LOGI(TAG, "Chip: %d core(s), revision %d", chip_info.cores, chip_info.revision);
    ESP_LOGI(TAG, "Flash: %lu MB", (unsigned long)(flash_size / (1024 * 1024)));
    ESP_LOGI(TAG, "PSRAM: %lu bytes", (unsigned long)heap_caps_get_total_size(MALLOC_CAP_SPIRAM));
    // Probe the panel pair without starting LVGL, the LCD, audio or storage.
    esp_err_t detection = esp_board_manager_init_device_by_name("display_touch_reset");
    const dev_display_lcd_config_t *display = NULL;
    const i2c_master_bus_config_t *i2c = NULL;
    ESP_ERROR_CHECK(esp_board_manager_get_device_config("display_lcd", (void **)&display));
    ESP_ERROR_CHECK(esp_board_manager_get_periph_config("i2c_master", (void **)&i2c));
    ESP_LOGI(TAG, "Display: %d x %d", display->lcd_width, display->lcd_height);
    ESP_LOGI(TAG, "Board variant: %s", detection == ESP_OK ? panel_variant_name() : "unknown");
    ESP_LOGI(TAG, "I2C: port %d, SDA GPIO %d, SCL GPIO %d",
             i2c->i2c_port, i2c->sda_io_num, i2c->scl_io_num);
    // The QMI8658 uses its own driver on the shared I2C peripheral.
    ESP_LOGI(TAG, "Capabilities: display=%d touch=%d audio=%d SD=%d IMU=1 (QMI8658)",
             esp_board_manager_check_name("display_lcd"), esp_board_manager_check_name("lcd_touch"),
             esp_board_manager_check_name("audio_dac"), esp_board_manager_check_name("fs_sdcard"));

    if (flash_size != 16 * 1024 * 1024) {
        ESP_LOGW(TAG, "Expected 16 MB flash for this board");
    }
    if (heap_caps_get_total_size(MALLOC_CAP_SPIRAM) != 0) {
        ESP_LOGW(TAG, "This board is expected to operate without PSRAM");
    }
    if (detection != ESP_OK) {
        ESP_LOGE(TAG, "No supported touch controller was detected");
    } else {
        ESP_LOGI(TAG, "Board check complete");
    }
}
