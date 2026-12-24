#include "example_display.h"
#include "panel_variant.h"
#include "esp_log.h"
#include "lv_demos.h"

static const char *TAG = "lvgl_with_ram";

void app_main(void)
{
    lv_display_t *display = NULL;
    if (example_display_start(NULL, &display) != ESP_OK) {
        ESP_LOGE(TAG, "Display initialization failed");
        return;
    }
    ESP_LOGI(TAG, "Starting LVGL on %s", panel_variant_name());

    if (!lvgl_port_lock(0)) {
        ESP_LOGE(TAG, "Failed to lock LVGL");
        return;
    }
    lv_demo_music();
    lvgl_port_unlock();

    ESP_LOGI(TAG, "LVGL music demo is ready");
}
