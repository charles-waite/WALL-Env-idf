/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#pragma once

#include <esp_err.h>
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t temp_endpoint = 0;
    uint16_t humidity_endpoint = 0;
    uint16_t air_quality_endpoint = 0;
    uint16_t co2_endpoint = 0;
    uint16_t tvoc_endpoint = 0;
    uint16_t pressure_endpoint = 0;
} bsec2_app_config_t;

typedef struct {
    bool have_temp;
    bool have_humidity;
    bool have_iaq;
    bool have_co2;
    bool have_tvoc;

    float temp_c;
    float humidity_pct;
    float iaq;
    uint8_t iaq_accuracy;
    uint8_t co2_accuracy;
    uint8_t tvoc_accuracy;
    float co2_ppm;
    float tvoc_ppm;
} bsec2_app_latest_t;

esp_err_t bsec2_app_start(const bsec2_app_config_t *config);
bool bsec2_app_get_latest(bsec2_app_latest_t *out_latest);
// Uses the same category mapping and accuracy gate as Matter AirQuality.
const char *bsec2_app_air_quality_label(float iaq, uint8_t accuracy);
esp_err_t bsec2_app_set_temp_profile(const char *profile_name, bool persist);
esp_err_t bsec2_app_set_temp_offset_custom(float offset_c, bool persist);
const char *bsec2_app_get_temp_profile();
float bsec2_app_get_temp_offset_c();
