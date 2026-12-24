#pragma once

#include "esp_lvgl_port.h"

#ifdef __cplusplus
extern "C" {
#endif

// Call once at startup. A NULL port configuration selects the LVGL port defaults.
esp_err_t example_display_start(const lvgl_port_cfg_t *port, lv_display_t **display);

#ifdef __cplusplus
}
#endif
