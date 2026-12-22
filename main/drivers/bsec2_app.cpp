/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <cstring>
#include <cmath>

#include <esp_log.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <nvs.h>
#include <nvs_flash.h>

#include <app/server/Server.h>
#include <esp_matter.h>

#include <bsec2.h>

#include "drivers/i2c_bus.h"
#include "publish_gate.h"
#include "drivers/bsec2_app.h"
#include "drivers/bsec2_configs.h"

using namespace esp_matter;
using namespace esp_matter::attribute;
using namespace chip::app::Clusters;

static const char *TAG = "bsec2_app";

static constexpr const char *kNvsNamespace = "bsec2";
static constexpr const char *kNvsStateKey = "state";
static constexpr const char *kNvsTempProfileKey = "temp_profile";
static constexpr const char *kNvsTempOffsetCentiKey = "temp_off_c";
static constexpr int64_t kStateSaveIntervalMs = 60 * 60 * 1000; // 1 hour

typedef struct {
    i2c_master_dev_handle_t dev = nullptr;
} bsec2_i2c_ctx_t;

static Bsec2 s_bsec;
static bsec2_i2c_ctx_t s_i2c_ctx;
static bsec2_app_config_t s_cfg;
static TaskHandle_t s_task = nullptr;
static int64_t s_last_state_save_ms = 0;
static uint8_t s_last_iaq_accuracy = 0;
static int64_t s_last_log_ms = 0;

typedef struct {
    bool have_temp = false;
    bool have_humidity = false;
    bool have_iaq = false;
    bool have_co2 = false;
    bool have_tvoc = false;
    float temp_c = 0;
    float humidity_pct = 0;
    float pressure_hpa = 0;
    float static_iaq = 0;
    float co2_ppm = 0;
    float tvoc_ppm = 0;
    uint8_t iaq_accuracy = 0;
    uint8_t co2_accuracy = 0;
    uint8_t tvoc_accuracy = 0;
} bsec_latest_t;

static bsec_latest_t s_latest;
static portMUX_TYPE s_latest_mux = portMUX_INITIALIZER_UNLOCKED;


typedef struct {
    const char *name;
    float temp_offset_c;
} temp_profile_t;

static constexpr temp_profile_t kTempProfiles[] = {
    {.name = "v1", .temp_offset_c = 6.5f},
    {.name = "v2", .temp_offset_c = 5.0f},
};

static constexpr const temp_profile_t &kDefaultTempProfile = kTempProfiles[1]; // v2
static const temp_profile_t *s_active_temp_profile = &kDefaultTempProfile;
static float s_active_temp_offset_c = kDefaultTempProfile.temp_offset_c;
static bool s_active_temp_is_custom = false;
static bool s_pending_temp_offset_apply = false;
static bool s_temp_profile_loaded_from_nvs = false;

static PublishGate s_temp_gate;
static PublishGate s_humidity_gate;
static PublishGate s_air_quality_gate;
static PublishGate s_co2_gate;
static PublishGate s_tvoc_gate;
static PublishGate s_pressure_gate;

static const temp_profile_t *find_temp_profile(const char *name)
{
    if (!name || name[0] == '\0') {
        return nullptr;
    }
    for (size_t i = 0; i < ARRAY_LEN(kTempProfiles); ++i) {
        if (strcmp(name, kTempProfiles[i].name) == 0) {
            return &kTempProfiles[i];
        }
    }
    return nullptr;
}

static void set_active_temp_profile(const temp_profile_t *profile)
{
    if (!profile) {
        return;
    }
    s_active_temp_profile = profile;
    s_active_temp_offset_c = profile->temp_offset_c;
    s_active_temp_is_custom = false;
    s_pending_temp_offset_apply = true;
}

static void set_custom_temp_offset(float offset_c)
{
    s_active_temp_profile = nullptr;
    s_active_temp_offset_c = offset_c;
    s_active_temp_is_custom = true;
    s_pending_temp_offset_apply = true;
}

static const char *active_temp_profile_name()
{
    if (s_active_temp_is_custom) {
        return "custom";
    }
    return s_active_temp_profile ? s_active_temp_profile->name : "unknown";
}

static void save_temp_profile_nvs()
{
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed for temp profile save: %d", err);
        return;
    }
    const char *profile_name = active_temp_profile_name();
    err = nvs_set_str(nvs, kNvsTempProfileKey, profile_name);
    if (err == ESP_OK) {
        if (s_active_temp_is_custom) {
            const int32_t offset_centi = static_cast<int32_t>(std::lround(s_active_temp_offset_c * 100.0f));
            err = nvs_set_i32(nvs, kNvsTempOffsetCentiKey, offset_centi);
        } else {
            err = nvs_erase_key(nvs, kNvsTempOffsetCentiKey);
            if (err == ESP_ERR_NVS_NOT_FOUND) {
                err = ESP_OK;
            }
        }
    }
    if (err == ESP_OK) {
        err = nvs_commit(nvs);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS save temp profile failed: %d", err);
    } else {
        ESP_LOGI(TAG, "Temp profile saved: %s (offset %.2fC)",
                 profile_name, s_active_temp_offset_c);
    }
    nvs_close(nvs);
}

static void load_temp_profile_nvs()
{
    s_temp_profile_loaded_from_nvs = false;
    set_active_temp_profile(&kDefaultTempProfile);

    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed for temp profile load: %d", err);
        return;
    }

    char profile_name[16] = {0};
    size_t len = sizeof(profile_name);
    err = nvs_get_str(nvs, kNvsTempProfileKey, profile_name, &len);

    if (err != ESP_OK) {
        nvs_close(nvs);
        ESP_LOGI(TAG, "Temp profile not set in NVS; using %s (%.2fC)",
                 active_temp_profile_name(),
                 s_active_temp_offset_c);
        return;
    }

    if (strcmp(profile_name, "custom") == 0) {
        int32_t offset_centi = 0;
        err = nvs_get_i32(nvs, kNvsTempOffsetCentiKey, &offset_centi);
        nvs_close(nvs);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Custom temp profile selected, but no custom offset found in NVS");
            return;
        }
        set_custom_temp_offset(static_cast<float>(offset_centi) / 100.0f);
        s_temp_profile_loaded_from_nvs = true;
        ESP_LOGI(TAG, "Loaded temp profile: custom (offset %.2fC)", s_active_temp_offset_c);
        return;
    }

    const temp_profile_t *loaded = find_temp_profile(profile_name);
    if (!loaded) {
        nvs_close(nvs);
        ESP_LOGW(TAG, "Unknown temp profile '%s' in NVS; using %s (%.2fC)",
                 profile_name,
                 active_temp_profile_name(),
                 s_active_temp_offset_c);
        return;
    }

    nvs_close(nvs);
    set_active_temp_profile(loaded);
    s_temp_profile_loaded_from_nvs = true;
    ESP_LOGI(TAG, "Loaded temp profile: %s (offset %.2fC)",
             active_temp_profile_name(), s_active_temp_offset_c);
}

bool bsec2_app_get_latest(bsec2_app_latest_t *out_latest)
{
    if (!out_latest) {
        return false;
    }

    portENTER_CRITICAL(&s_latest_mux);
    const bsec_latest_t latest = s_latest;
    portEXIT_CRITICAL(&s_latest_mux);

    out_latest->have_temp = latest.have_temp;
    out_latest->have_humidity = latest.have_humidity;
    out_latest->have_iaq = latest.have_iaq;
    out_latest->have_co2 = latest.have_co2;
    out_latest->have_tvoc = latest.have_tvoc;
    out_latest->temp_c = latest.temp_c;
    out_latest->humidity_pct = latest.humidity_pct;
    out_latest->iaq = latest.static_iaq;
    out_latest->iaq_accuracy = latest.iaq_accuracy;
    out_latest->co2_accuracy = latest.co2_accuracy;
    out_latest->tvoc_accuracy = latest.tvoc_accuracy;
    out_latest->co2_ppm = latest.co2_ppm;
    out_latest->tvoc_ppm = latest.tvoc_ppm;
    return true;
}

static unsigned long bsec_millis()
{
    return static_cast<unsigned long>(esp_timer_get_time() / 1000ULL);
}

static void delay_us(uint32_t period_us, void *intf_ptr)
{
    (void) intf_ptr;
    constexpr uint32_t kUsPerSecond = 1000000;
    const uint64_t scaled_ticks = static_cast<uint64_t>(period_us) * configTICK_RATE_HZ;
    if (scaled_ticks < kUsPerSecond) {
        esp_rom_delay_us(period_us);
        return;
    }

    // Sleep for longer waits so CHIP/OpenThread can run. Round up and add a
    // tick because the first tick can arrive immediately after vTaskDelay().
    const auto ticks = static_cast<TickType_t>((scaled_ticks + kUsPerSecond - 1) / kUsPerSecond);
    vTaskDelay(ticks + 1);
}

static int8_t i2c_write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    if (!intf_ptr || (!reg_data && length > 0)) {
        return BME68X_E_NULL_PTR;
    }

    const auto *ctx = static_cast<const bsec2_i2c_ctx_t *>(intf_ptr);
    if (!ctx->dev) {
        return BME68X_E_NULL_PTR;
    }

    if (length > 64) {
        return BME68X_E_INVALID_LENGTH;
    }

    uint8_t buffer[65];
    buffer[0] = reg_addr;
    if (length > 0) {
        memcpy(&buffer[1], reg_data, length);
    }

    esp_err_t err = i2c_master_transmit(ctx->dev, buffer, length + 1, 1000);
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

static int8_t i2c_read(uint8_t reg_addr, uint8_t *reg_data, uint32_t length, void *intf_ptr)
{
    if (!intf_ptr || (!reg_data && length > 0)) {
        return BME68X_E_NULL_PTR;
    }

    const auto *ctx = static_cast<const bsec2_i2c_ctx_t *>(intf_ptr);
    if (!ctx->dev) {
        return BME68X_E_NULL_PTR;
    }

    const uint8_t reg = reg_addr;
    esp_err_t err = i2c_master_transmit_receive(ctx->dev, &reg, 1, reg_data, length, 1000);
    return (err == ESP_OK) ? BME68X_OK : BME68X_E_COM_FAIL;
}

static void update_temperature(float temp_c)
{
    const int16_t temp_c_x100 = static_cast<int16_t>(temp_c * 100.0f);
    if (!s_temp_gate.allow(esp_timer_get_time() / 1000)) {
        return;
    }

    chip::DeviceLayer::SystemLayer().ScheduleLambda([temp_c_x100]() {
        esp_matter_attr_val_t val = esp_matter_nullable_int16(temp_c_x100);
        esp_err_t err = attribute::update(s_cfg.temp_endpoint, TemperatureMeasurement::Id,
                                          TemperatureMeasurement::Attributes::MeasuredValue::Id, &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Temperature update failed: %d", err);
        }
    });
}

static void update_humidity(float humidity_pct)
{
    const uint16_t humidity_x100 = static_cast<uint16_t>(humidity_pct * 100.0f);
    if (!s_humidity_gate.allow(esp_timer_get_time() / 1000)) {
        return;
    }

    chip::DeviceLayer::SystemLayer().ScheduleLambda([humidity_x100]() {
        esp_matter_attr_val_t val = esp_matter_nullable_uint16(humidity_x100);
        esp_err_t err = attribute::update(s_cfg.humidity_endpoint, RelativeHumidityMeasurement::Id,
                                          RelativeHumidityMeasurement::Attributes::MeasuredValue::Id, &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Humidity update failed: %d", err);
        }
    });
}

static void update_pressure(float pressure_hpa)
{
    if (s_cfg.pressure_endpoint == 0 || !std::isfinite(pressure_hpa) ||
        pressure_hpa < 300.0f || pressure_hpa > 1100.0f) {
        return;
    }
    if (!s_pressure_gate.allow(esp_timer_get_time() / 1000)) {
        return;
    }

    // The bundled BSEC wrapper converts pressure to hPa before processing.
    // One hPa is one Matter Pressure Measurement increment (0.1 kPa).
    const int16_t pressure_kpa_x10 = static_cast<int16_t>(std::lround(pressure_hpa));
    chip::DeviceLayer::SystemLayer().ScheduleLambda([pressure_kpa_x10]() {
        esp_matter_attr_val_t val = esp_matter_nullable_int16(pressure_kpa_x10);
        esp_err_t err = attribute::update(s_cfg.pressure_endpoint, PressureMeasurement::Id,
                                          PressureMeasurement::Attributes::MeasuredValue::Id, &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Pressure update failed: %d", err);
        }
    });
}

static uint8_t map_iaq_to_enum(float iaq)
{
    using AirQualityEnum = AirQuality::AirQualityEnum;
    if (iaq <= 50.0f) return chip::to_underlying(AirQualityEnum::kGood);
    if (iaq <= 100.0f) return chip::to_underlying(AirQualityEnum::kFair);
    if (iaq <= 150.0f) return chip::to_underlying(AirQualityEnum::kModerate);
    if (iaq <= 200.0f) return chip::to_underlying(AirQualityEnum::kPoor);
    if (iaq <= 300.0f) return chip::to_underlying(AirQualityEnum::kVeryPoor);
    return chip::to_underlying(AirQualityEnum::kExtremelyPoor);
}

const char *bsec2_app_air_quality_label(float iaq, uint8_t accuracy)
{
  using AirQualityEnum = AirQuality::AirQualityEnum;
  if (accuracy < 1) return "Unknown";
  switch (static_cast<AirQualityEnum>(map_iaq_to_enum(iaq))) {
  case AirQualityEnum::kGood: return "Good";
  case AirQualityEnum::kFair: return "Fair";
  case AirQualityEnum::kModerate: return "Moderate";
  case AirQualityEnum::kPoor: return "Poor";
  case AirQualityEnum::kVeryPoor: return "VeryPoor";
  case AirQualityEnum::kExtremelyPoor: return "Ext.Poor";
  default: return "Unknown";
  }
}

static void update_air_quality(float static_iaq, uint8_t accuracy)
{
    s_last_iaq_accuracy = accuracy;
    const uint8_t aq_enum = (accuracy >= 1) ? map_iaq_to_enum(static_iaq)
                                            : chip::to_underlying(AirQuality::AirQualityEnum::kUnknown);
    if (!s_air_quality_gate.allow(esp_timer_get_time() / 1000)) {
        return;
    }

    chip::DeviceLayer::SystemLayer().ScheduleLambda([aq_enum]() {
        esp_matter_attr_val_t val = esp_matter_enum8(aq_enum);
        esp_err_t err = attribute::update(s_cfg.air_quality_endpoint, AirQuality::Id,
                                          AirQuality::Attributes::AirQuality::Id, &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "AirQuality update failed: %d", err);
        }
    });
}

template <chip::ClusterId ClusterId, chip::AttributeId MeasuredValueId>
static void update_gas_concentration(uint16_t endpoint, float ppm, uint8_t accuracy, PublishGate &gate)
{
    if (endpoint == 0) {
        return;
    }

    const bool reading_valid = accuracy >= 1 && std::isfinite(ppm) && ppm >= 0.0f;
    if (reading_valid && !gate.allow(esp_timer_get_time() / 1000)) {
        return;
    }

    chip::DeviceLayer::SystemLayer().ScheduleLambda([ppm, endpoint, reading_valid]() {
        // Keep the startup placeholder until the first accepted sample for this cluster.
        // If accuracy drops after that, invalidate the reading as before.
        static bool published_reading = false;
        if (!reading_valid && !published_reading) {
            return;
        }

        auto val = esp_matter_nullable_float(reading_valid ? nullable<float>(ppm) : nullable<float>());
        esp_err_t err = attribute::update(endpoint, ClusterId, MeasuredValueId, &val);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Concentration update failed for cluster 0x%04lx: %d",
                     static_cast<unsigned long>(ClusterId), err);
        } else {
            published_reading = reading_valid;
        }
    });
}

static void bsec_callback(const bme68xData data, const bsecOutputs outputs, const Bsec2 bsec)
{
    (void) data;
    (void) bsec;

    for (uint8_t i = 0; i < outputs.nOutputs; i++) {
        const bsecData &out = outputs.output[i];
        switch (out.sensor_id) {
        case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.have_temp = true;
            s_latest.temp_c = out.signal;
            portEXIT_CRITICAL(&s_latest_mux);
            update_temperature(out.signal);
            break;
        case BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.have_humidity = true;
            s_latest.humidity_pct = out.signal;
            portEXIT_CRITICAL(&s_latest_mux);
            update_humidity(out.signal);
            break;
        case BSEC_OUTPUT_RAW_PRESSURE:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.pressure_hpa = out.signal;
            portEXIT_CRITICAL(&s_latest_mux);
            update_pressure(out.signal);
            break;
        case BSEC_OUTPUT_STATIC_IAQ:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.have_iaq = true;
            s_latest.static_iaq = out.signal;
            s_latest.iaq_accuracy = out.accuracy;
            portEXIT_CRITICAL(&s_latest_mux);
            update_air_quality(out.signal, out.accuracy);
            break;
        case BSEC_OUTPUT_CO2_EQUIVALENT:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.have_co2 = true;
            s_latest.co2_accuracy = out.accuracy;
            s_latest.co2_ppm = out.signal;
            portEXIT_CRITICAL(&s_latest_mux);
            update_gas_concentration<CarbonDioxideConcentrationMeasurement::Id,
                                     CarbonDioxideConcentrationMeasurement::Attributes::MeasuredValue::Id>(
                s_cfg.co2_endpoint, out.signal, out.accuracy, s_co2_gate);
            break;
        case BSEC_OUTPUT_BREATH_VOC_EQUIVALENT:
            portENTER_CRITICAL(&s_latest_mux);
            s_latest.have_tvoc = true;
            s_latest.tvoc_accuracy = out.accuracy;
            s_latest.tvoc_ppm = out.signal;
            portEXIT_CRITICAL(&s_latest_mux);
            update_gas_concentration<TotalVolatileOrganicCompoundsConcentrationMeasurement::Id,
                                     TotalVolatileOrganicCompoundsConcentrationMeasurement::Attributes::MeasuredValue::Id>(
                s_cfg.tvoc_endpoint, out.signal, out.accuracy, s_tvoc_gate);
            break;
        default:
            break;
        }
    }

    // Throttle logs to avoid spamming serial output.
    const int64_t now_ms = esp_timer_get_time() / 1000;
    if ((now_ms - s_last_log_ms) >= 5000) {
        s_last_log_ms = now_ms;
        portENTER_CRITICAL(&s_latest_mux);
        const bsec_latest_t latest = s_latest;
        portEXIT_CRITICAL(&s_latest_mux);
        const float temp_f = (latest.temp_c * 9.0f / 5.0f) + 32.0f;
        ESP_LOGI(TAG, "BSEC: T=%.2fF RH=%.2f%% P=%.1fhPa IAQ=%.1f(acc=%u) CO2=%.0fppm TVOC=%.2fppm",
                 temp_f, latest.humidity_pct, latest.pressure_hpa,
                 latest.static_iaq, latest.iaq_accuracy, latest.co2_ppm, latest.tvoc_ppm);
    }
}

static void maybe_save_state()
{
    const int64_t now_ms = esp_timer_get_time() / 1000;
    if (s_last_iaq_accuracy < 2) {
        return;
    }
    if ((now_ms - s_last_state_save_ms) < kStateSaveIntervalMs) {
        return;
    }

    uint8_t state[BSEC_MAX_STATE_BLOB_SIZE] = {0};
    if (!s_bsec.getState(state)) {
        ESP_LOGW(TAG, "BSEC getState failed");
        return;
    }

    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed: %d", err);
        return;
    }
    err = nvs_set_blob(nvs, kNvsStateKey, state, BSEC_MAX_STATE_BLOB_SIZE);
    if (err == ESP_OK) {
        nvs_commit(nvs);
        s_last_state_save_ms = now_ms;
        ESP_LOGI(TAG, "[BSEC2] state saved");
    } else {
        ESP_LOGW(TAG, "NVS set blob failed: %d", err);
    }
    nvs_close(nvs);
}

static void restore_state()
{
    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(kNvsNamespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS open failed: %d", err);
        return;
    }
    uint8_t state[BSEC_MAX_STATE_BLOB_SIZE] = {0};
    size_t len = sizeof(state);
    err = nvs_get_blob(nvs, kNvsStateKey, state, &len);
    if (err == ESP_OK && len == sizeof(state)) {
        if (s_bsec.setState(state)) {
            ESP_LOGI(TAG, "[BSEC2] state restored");
        } else {
            ESP_LOGW(TAG, "BSEC setState failed");
        }
    }
    nvs_close(nvs);
}

static void bsec_task(void *arg)
{
    while (true) {
        if (s_pending_temp_offset_apply) {
            s_bsec.setTemperatureOffset(s_active_temp_offset_c);
            s_pending_temp_offset_apply = false;
            ESP_LOGI(TAG, "Applied temp profile %s (offset %.2fC)",
                     active_temp_profile_name(),
                     s_active_temp_offset_c);
        }
        s_bsec.run();
        maybe_save_state();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static bool set_bsec_config_from_blob(const uint8_t *blob, size_t blob_len)
{
    if (!blob || blob_len == 0) {
        return false;
    }

    // Bosch ".config" files in this repo include a 4-byte little-endian length prefix,
    // followed by the serialized settings blob.
    if (blob_len == (BSEC_MAX_PROPERTY_BLOB_SIZE + sizeof(uint32_t))) {
        uint32_t embedded_len = 0;
        memcpy(&embedded_len, blob, sizeof(embedded_len));
        if (embedded_len == BSEC_MAX_PROPERTY_BLOB_SIZE) {
            blob += sizeof(uint32_t);
            blob_len = embedded_len;
        }
    }

    return s_bsec.setConfig(blob, static_cast<uint32_t>(blob_len));
}

esp_err_t bsec2_app_start(const bsec2_app_config_t *config)
{
    if (!config) {
        return ESP_ERR_INVALID_ARG;
    }
    s_cfg = *config;

    esp_err_t err = i2c_bus_add_device(CONFIG_BME68X_I2C_ADDR, &s_i2c_ctx.dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "i2c_bus_add_device failed: %d", err);
        return err;
    }

    if (!s_bsec.begin(BME68X_I2C_INTF, i2c_read, i2c_write, delay_us, &s_i2c_ctx, bsec_millis)) {
        ESP_LOGE(TAG, "BSEC begin failed");
        return ESP_FAIL;
    }

    load_temp_profile_nvs();
    s_bsec.setTemperatureOffset(s_active_temp_offset_c);
    s_pending_temp_offset_apply = false;
    if (s_temp_profile_loaded_from_nvs) {
        ESP_LOGI(TAG, "Device calibration set for %s.",
                 active_temp_profile_name());
    } else {
        ESP_LOGW(TAG, "Device calibration not set. Set with 'profile <v1/v2>' or 'profile custom <offsetC>'. Using %s (%.2fC).",
                 active_temp_profile_name(),
                 s_active_temp_offset_c);
    }

    // Load a Bosch-provided configuration blob before subscribing to virtual sensors.
    if (!set_bsec_config_from_blob(wall_env::bsec2_config::kIaq33v3s4d,
                                   wall_env::bsec2_config::kIaq33v3s4dLen)) {
        ESP_LOGE(TAG, "BSEC setConfig failed (status=%d)", static_cast<int>(s_bsec.status));
        return ESP_FAIL;
    }

    bsecSensor sensor_list[] = {
        BSEC_OUTPUT_STATIC_IAQ,
        BSEC_OUTPUT_CO2_EQUIVALENT,
        BSEC_OUTPUT_BREATH_VOC_EQUIVALENT,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_TEMPERATURE,
        BSEC_OUTPUT_SENSOR_HEAT_COMPENSATED_HUMIDITY,
        BSEC_OUTPUT_RAW_PRESSURE,
    };
    if (!s_bsec.updateSubscription(sensor_list, ARRAY_LEN(sensor_list), BSEC_SAMPLE_RATE_LP)) {
        ESP_LOGE(TAG, "BSEC updateSubscription failed (status=%d)", static_cast<int>(s_bsec.status));
        return ESP_FAIL;
    }

    s_bsec.attachCallback(bsec_callback);
    restore_state();

    if (!s_task) {
        if (xTaskCreate(bsec_task, "bsec2_task", 8192, nullptr, 3, &s_task) != pdPASS) {
            ESP_LOGE(TAG, "Failed to start bsec2 task");
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

esp_err_t bsec2_app_set_temp_profile(const char *profile_name, bool persist)
{
    const temp_profile_t *profile = find_temp_profile(profile_name);
    if (!profile) {
        return ESP_ERR_NOT_FOUND;
    }

    set_active_temp_profile(profile);
    s_temp_profile_loaded_from_nvs = true;
    if (persist) {
        save_temp_profile_nvs();
    }
    return ESP_OK;
}

esp_err_t bsec2_app_set_temp_offset_custom(float offset_c, bool persist)
{
    if (std::isnan(offset_c) || std::isinf(offset_c)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (offset_c < -20.0f || offset_c > 20.0f) {
        return ESP_ERR_INVALID_ARG;
    }

    set_custom_temp_offset(offset_c);
    s_temp_profile_loaded_from_nvs = true;
    if (persist) {
        save_temp_profile_nvs();
    }
    return ESP_OK;
}

const char *bsec2_app_get_temp_profile()
{
    return active_temp_profile_name();
}

float bsec2_app_get_temp_offset_c()
{
    return s_active_temp_offset_c;
}
