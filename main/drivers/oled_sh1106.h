/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#pragma once

#include <esp_err.h>

// Start an OLED task (SH1106 over I2C) that shows a splash screen, then
// periodically updates with latest sensor values (if available). Pass the
// formatted serial line and keep it valid until the task draws the splash.
//
// Safe to call even if OLED isn't present on the bus; errors are logged and
// the app continues.
esp_err_t oled_sh1106_start(const char *boot_serial);

// Update the OLED commissioning QR payload. A null or empty string clears it.
void oled_sh1106_set_commissioning_qr(const char *qr_code);

// Toggle commissioning QR screen visibility.
void oled_sh1106_set_commissioning_active(bool active);

// Runtime bitmap alternation controls. The selected bitmap is shown during
// the bitmap phase when alternation is enabled.
bool oled_sh1106_get_bitmap_alternation_enabled();
void oled_sh1106_set_bitmap_alternation_enabled(bool enabled);
bool oled_sh1106_toggle_bitmap_alternation();
const char *oled_sh1106_get_selected_bitmap_name();
esp_err_t oled_sh1106_select_bitmap(const char *name);
