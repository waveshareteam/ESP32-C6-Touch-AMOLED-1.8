#include "example_display.h"
#include "dev_display_lcd.h"
#include "dev_lcd_touch.h"
#include "esp_board_manager.h"
#include "esp_check.h"
#include "waveshare_amoled.h"

static const char *TAG = "example_display";

// Both controllers require even origins and an even number of pixels per axis.
static void align_area(lv_event_t *event)
{
    lv_area_t *area = lv_event_get_param(event);
    area->x1 &= ~1;
    area->y1 &= ~1;
    area->x2 |= 1;
    area->y2 |= 1;
}

esp_err_t example_display_start(const lvgl_port_cfg_t *port, lv_display_t **display)
{
    // The board hook deselects both devices. An inserted SD card must enter
    // SPI mode before the LCD sends any commands on the shared bus.
#ifdef CONFIG_EXAMPLE_MOUNT_SD
    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name("fs_sdcard"), TAG,
                        "SD mount failed, stopping before LCD initialization");
#endif
    const lvgl_port_cfg_t defaults = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_RETURN_ON_ERROR(lvgl_port_init(port ? port : &defaults), TAG, "LVGL initialization failed");

    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name("display_lcd"), TAG, "LCD initialization failed");

    const dev_display_lcd_config_t *config = NULL;
    const dev_display_lcd_handles_t *lcd = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_config("display_lcd", (void **)&config), TAG, "LCD config");
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("display_lcd", (void **)&lcd), TAG, "LCD handles");

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = lcd->io_handle,
        .panel_handle = lcd->panel_handle,
        .buffer_size = config->lcd_width * CONFIG_EXAMPLE_LVGL_BUFFER_LINES,
        .double_buffer = false,
        .hres = config->lcd_width,
        .vres = config->lcd_height,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .flags = {
            .sw_rotate = true,
            .swap_bytes = true,
        },
    };
    lv_display_t *disp = lvgl_port_add_disp(&disp_cfg);
    ESP_RETURN_ON_FALSE(disp, ESP_ERR_NO_MEM, TAG, "LVGL display registration failed");
    ESP_RETURN_ON_FALSE(lvgl_port_lock(0), ESP_FAIL, TAG, "LVGL lock failed");
    lv_display_add_event_cb(disp, align_area, LV_EVENT_INVALIDATE_AREA, NULL);
    lvgl_port_unlock();

    ESP_RETURN_ON_ERROR(esp_board_manager_init_device_by_name("lcd_touch"), TAG, "Touch initialization failed");
    const dev_lcd_touch_handles_t *touch = NULL;
    ESP_RETURN_ON_ERROR(esp_board_manager_get_device_handle("lcd_touch", (void **)&touch), TAG, "Touch handles");
    const lvgl_port_touch_cfg_t touch_cfg = {
        .disp = disp,
        .handle = touch->touch_handle,
    };
    ESP_RETURN_ON_FALSE(lvgl_port_add_touch(&touch_cfg), ESP_FAIL, TAG, "LVGL touch registration failed");
    ESP_RETURN_ON_ERROR(waveshare_amoled_set_brightness(lcd->io_handle, 100), TAG, "AMOLED brightness");
    *display = disp;
    return ESP_OK;
}
