#pragma once

#include <stdint.h>
#include "esp_board_manager.h"

// The shared reset device owns the 7-bit address detected by the board package.
// It identifies the display pair only, never the microSD wiring.
static inline const char *panel_variant_name(void)
{
    const uint16_t *address = NULL;
    if (esp_board_manager_get_device_handle("display_touch_reset", (void **)&address) != ESP_OK || !address) {
        return "unknown";
    }
    switch (*address) {
    case 0x15:
        return "V2 (CO5300 + CST820)";
    case 0x38:
        return "V1 (SH8601 + FT5x06)";
    default:
        return "unknown";
    }
}
