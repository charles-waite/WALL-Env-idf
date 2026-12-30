/*
   This example code is in the Public Domain (or CC0 licensed, at your option.)

   Unless required by applicable law or agreed to in writing, this
   software is distributed on an "AS IS" BASIS, WITHOUT WARRANTIES OR
   CONDITIONS OF ANY KIND, either express or implied.
*/

#include <app/server/CommissioningWindowManager.h>
#include <app/server/Dnssd.h>
#include <app/server/Server.h>
#include <app/clusters/ota-requestor/BDXDownloader.h>
#include <app/clusters/ota-requestor/DefaultOTARequestor.h>
#include <app/clusters/ota-requestor/DefaultOTARequestorDriver.h>
#include <app/clusters/ota-requestor/DefaultOTARequestorStorage.h>
#include <app/clusters/ota-requestor/OTARequestorInterface.h>
#include <app-common/zap-generated/ids/Attributes.h>
#include <app-common/zap-generated/ids/Clusters.h>
#include <crypto/CHIPCryptoPAL.h>
#include <lib/core/CHIPError.h>
#include <platform/ESP32/OTAImageProcessorImpl.h>
#include <platform/ConfigurationManager.h>
#include <platform/ConnectivityManager.h>
#include <platform/ThreadStackManager.h>
#include <button_gpio.h>
#include <iot_button.h>
#include <esp_err.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <driver/usb_serial_jtag.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <nvs_flash.h>

#include <app_openthread_config.h>
#include <app_reset.h>
#include <esp_matter.h>
#include <esp_matter_attribute.h>
#include <esp_matter_cluster.h>
#include <esp_matter_endpoint.h>
#include <setup_payload/OnboardingCodesUtil.h>
#include <app-common/zap-generated/ids/Clusters.h>
#include "fabric_sharing.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <inttypes.h>

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
#include <openthread/link.h>
#include <openthread/platform/radio.h>
#include <openthread/thread.h>
#if CHIP_DEVICE_CONFIG_THREAD_FTD
#include <openthread/thread_ftd.h>
#endif // CHIP_DEVICE_CONFIG_THREAD_FTD
#endif // CHIP_DEVICE_CONFIG_ENABLE_THREAD

// drivers implemented by this example
#include <drivers/bsec2_app.h>
#include <drivers/oled_sh1106.h>

static const char *TAG = "app_main";
static constexpr chip::EndpointId kTimeSyncEndpoint = 0;
static constexpr chip::ClusterId kTimeSyncClusterId = chip::app::Clusters::TimeSynchronization::Id;
static constexpr chip::ClusterId kTemperatureClusterId = chip::app::Clusters::TemperatureMeasurement::Id;
static constexpr int kResetButtonGpio = CONFIG_WALL_ENV_RESET_BUTTON_GPIO;
static bool s_reboot_after_decom = false;
static bool s_decom_in_progress = false;
static chip::EndpointId s_temperature_endpoint = chip::kInvalidEndpointId;

#if CONFIG_ENABLE_OTA_REQUESTOR
static chip::DefaultOTARequestor s_ota_requestor;
static chip::DeviceLayer::DefaultOTARequestorDriver s_ota_driver;
static chip::DefaultOTARequestorStorage s_ota_storage;
static chip::BDXDownloader s_ota_downloader;
static chip::OTAImageProcessorImpl s_ota_image_processor;
#endif

#define ABORT_APP_ON_FAILURE(condition, log_action) \
  do { \
    if (!(condition)) { \
      log_action; \
      abort(); \
    } \
  } while (0)

enum class decom_state_t : uint8_t {
    kIdle = 0,
    kAccepted,
    kDeleteRequested,
    kFabricEvent,
    kServicesReset,
    kRebootScheduled,
};

static const char *decom_state_str(decom_state_t state)
{
    switch (state) {
    case decom_state_t::kIdle:
        return "idle";
    case decom_state_t::kAccepted:
        return "accepted";
    case decom_state_t::kDeleteRequested:
        return "delete_requested";
    case decom_state_t::kFabricEvent:
        return "fabric_event";
    case decom_state_t::kServicesReset:
        return "services_reset";
    case decom_state_t::kRebootScheduled:
        return "reboot_scheduled";
    default:
        return "unknown";
    }
}

static void log_decom_state(decom_state_t next, const char *reason)
{
    ESP_LOGI(TAG, "decom: state=%s (%s)", decom_state_str(next), reason ? reason : "n/a");
}

static const char *attribute_cb_type_str(esp_matter::attribute::callback_type_t type)
{
    switch (type) {
    case esp_matter::attribute::PRE_UPDATE:
        return "PRE_UPDATE";
    case esp_matter::attribute::POST_UPDATE:
        return "POST_UPDATE";
    case esp_matter::attribute::READ:
        return "READ";
    case esp_matter::attribute::WRITE:
        return "WRITE";
    default:
        return "UNKNOWN";
    }
}

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
static const char *thread_role_str(otDeviceRole role)
{
    switch (role) {
    case OT_DEVICE_ROLE_DISABLED:
        return "disabled";
    case OT_DEVICE_ROLE_DETACHED:
        return "detached";
    case OT_DEVICE_ROLE_CHILD:
        return "child";
    case OT_DEVICE_ROLE_ROUTER:
        return "router";
    case OT_DEVICE_ROLE_LEADER:
        return "leader";
    default:
        return "unknown";
    }
}

static void log_thread_diagnostics_snapshot()
{
    chip::DeviceLayer::ThreadStackMgr().LockThreadStack();
    otInstance *ot_inst = chip::DeviceLayer::ThreadStackMgrImpl().OTInstance();
    if (!ot_inst) {
        chip::DeviceLayer::ThreadStackMgr().UnlockThreadStack();
        ESP_LOGW(TAG, "thdiag: OpenThread instance unavailable");
        return;
    }

    const otDeviceRole role = otThreadGetDeviceRole(ot_inst);
    ESP_LOGI(TAG, "thdiag: role=%s channel=%u panid=0x%04X rloc16=0x%04X leaderRouterId=%u",
             thread_role_str(role), otLinkGetChannel(ot_inst), otLinkGetPanId(ot_inst),
             otThreadGetRloc16(ot_inst), otThreadGetLeaderRouterId(ot_inst));

    otRouterInfo parent_info;
    const otError parent_err = otThreadGetParentInfo(ot_inst, &parent_info);
    if (parent_err == OT_ERROR_NONE) {
        const int parent_router_id = (parent_info.mRloc16 >> 10) & 0x3F;
        int8_t parent_avg_rssi = OT_RADIO_RSSI_INVALID;
        int8_t parent_last_rssi = OT_RADIO_RSSI_INVALID;
        const bool have_avg_rssi = (otThreadGetParentAverageRssi(ot_inst, &parent_avg_rssi) == OT_ERROR_NONE);
        const bool have_last_rssi = (otThreadGetParentLastRssi(ot_inst, &parent_last_rssi) == OT_ERROR_NONE);

        if (!have_avg_rssi && !have_last_rssi) {
            ESP_LOGI(TAG, "thdiag: parent rloc16=0x%04X routerId=%d avgRssi=n/a lastRssi=n/a lqiIn=%u lqiOut=%u",
                     parent_info.mRloc16, parent_router_id, parent_info.mLinkQualityIn, parent_info.mLinkQualityOut);
        } else {
            ESP_LOGI(TAG, "thdiag: parent rloc16=0x%04X routerId=%d avgRssi=%d dBm lastRssi=%d dBm lqiIn=%u lqiOut=%u",
                     parent_info.mRloc16, parent_router_id, parent_avg_rssi, parent_last_rssi,
                     parent_info.mLinkQualityIn, parent_info.mLinkQualityOut);
        }
    } else {
        ESP_LOGI(TAG, "thdiag: parent unavailable (otErr=%d)", parent_err);
    }

    const otMleCounters *mle = otThreadGetMleCounters(ot_inst);
    if (mle) {
        ESP_LOGI(TAG, "thdiag: mle detached=%u child=%u router=%u leader=%u attachAttempts=%u parentChanges=%u",
                 mle->mDetachedRole, mle->mChildRole, mle->mRouterRole, mle->mLeaderRole,
                 mle->mAttachAttempts, mle->mParentChanges);
    }

#if CHIP_DEVICE_CONFIG_THREAD_FTD
    otChildInfo child_info;
    uint16_t child_index = 0;
    uint16_t child_count = 0;
    while (otThreadGetChildInfoByIndex(ot_inst, child_index, &child_info) == OT_ERROR_NONE) {
        const int child_id = child_info.mRloc16 & 0x01FF;
        ESP_LOGI(TAG, "thdiag: child[%u] rloc16=0x%04X childId=%d timeout=%u supervsn=%u",
                 child_count, child_info.mRloc16, child_id, child_info.mTimeout, child_info.mSupervisionInterval);
        child_count++;
        child_index++;
    }
    ESP_LOGI(TAG, "thdiag: childCount=%u", child_count);
#else
    ESP_LOGI(TAG, "thdiag: child table unavailable on MTD build");
#endif

    chip::DeviceLayer::ThreadStackMgr().UnlockThreadStack();
}
#endif // CHIP_DEVICE_CONFIG_ENABLE_THREAD

extern "C" void init_network_driver();

static bool init_time_sync_cluster(esp_matter::node_t *node)
{
    if (!node) {
        return false;
    }
    esp_matter::endpoint_t *root = esp_matter::endpoint::get(node, kTimeSyncEndpoint);
    if (!root) {
        return false;
    }

    esp_matter::cluster::time_synchronization::config_t cfg;
    esp_matter::cluster_t *cluster =
        esp_matter::cluster::time_synchronization::create(root, &cfg, esp_matter::CLUSTER_FLAG_SERVER);
    return cluster != nullptr;
}

static const char *ota_img_state_str(esp_ota_img_states_t state)
{
    switch (state) {
    case ESP_OTA_IMG_NEW:
        return "new";
    case ESP_OTA_IMG_PENDING_VERIFY:
        return "pending_verify";
    case ESP_OTA_IMG_VALID:
        return "valid";
    case ESP_OTA_IMG_INVALID:
        return "invalid";
    case ESP_OTA_IMG_ABORTED:
        return "aborted";
    case ESP_OTA_IMG_UNDEFINED:
        return "undefined";
    default:
        return "unknown";
    }
}

static void log_ota_partition_state(const char *phase)
{
    const esp_partition_t *running = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(nullptr);
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    esp_err_t state_err = running ? esp_ota_get_state_partition(running, &state) : ESP_ERR_NOT_FOUND;

    ESP_LOGI(TAG, "OTA %s: VID=0x%04X PID=0x%04X software=%u partition=%s offset=0x%06" PRIx32
                  " size=0x%06" PRIx32 " state=%s next=%s",
             phase, CONFIG_DEVICE_VENDOR_ID, CONFIG_DEVICE_PRODUCT_ID, CHIP_CONFIG_SOFTWARE_VERSION_NUMBER,
             running ? running->label : "none", running ? running->address : 0, running ? running->size : 0,
             state_err == ESP_OK ? ota_img_state_str(state) : "unavailable", next ? next->label : "none");
}

static bool init_ota_requestor()
{
#if CONFIG_ENABLE_OTA_REQUESTOR
    chip::DeviceLayer::PlatformMgr().LockChipStack();
    chip::Server &server = chip::Server::GetInstance();
    s_ota_storage.Init(server.GetPersistentStorage());
    chip::SetRequestorInstance(&s_ota_requestor);

    CHIP_ERROR err = s_ota_requestor.Init(server, s_ota_storage, s_ota_driver, s_ota_downloader);
    if (err != CHIP_NO_ERROR) {
        chip::DeviceLayer::PlatformMgr().UnlockChipStack();
        ESP_LOGE(TAG, "Failed to initialize OTA Requestor: %" CHIP_ERROR_FORMAT, err.Format());
        return false;
    }

    s_ota_driver.Init(&s_ota_requestor, &s_ota_image_processor);
    s_ota_image_processor.SetOTADownloader(&s_ota_downloader);
    s_ota_downloader.SetImageProcessorDelegate(&s_ota_image_processor);
    chip::DeviceLayer::PlatformMgr().UnlockChipStack();

    ESP_LOGI(TAG, "Matter OTA Requestor initialized on endpoint 0");
    return true;
#else
    ESP_LOGI(TAG, "Matter OTA Requestor disabled by sdkconfig");
    return true;
#endif
}

static bool confirm_ota_image_if_pending()
{
#if CONFIG_ENABLE_OTA_REQUESTOR
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (!running) {
        ESP_LOGW(TAG, "OTA rollback validation skipped: no running partition");
        return false;
    }

    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    esp_err_t state_err = esp_ota_get_state_partition(running, &state);
    if (state_err != ESP_OK) {
        ESP_LOGW(TAG, "OTA rollback validation skipped: state read failed err=%d", state_err);
        return false;
    }

    if (state != ESP_OTA_IMG_PENDING_VERIFY) {
        ESP_LOGI(TAG, "OTA rollback validation not required: state=%s", ota_img_state_str(state));
        return true;
    }

    CHIP_ERROR confirm_err = s_ota_image_processor.ConfirmCurrentImage();
    if (confirm_err != CHIP_NO_ERROR) {
        ESP_LOGE(TAG, "OTA image confirmation failed; leaving image pending for rollback: %" CHIP_ERROR_FORMAT,
                 confirm_err.Format());
        return false;
    }

    esp_err_t mark_err = esp_ota_mark_app_valid_cancel_rollback();
    if (mark_err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mark OTA image valid: %d", mark_err);
        return false;
    }

    ESP_LOGI(TAG, "OTA image marked valid; rollback cancelled");
    return true;
#else
    return true;
#endif
}

static constexpr char kMatterSerialPrefix[] = "WENV-";
static constexpr size_t kMatterSerialDigits = 5;
static constexpr size_t kMatterSerialLength = sizeof(kMatterSerialPrefix) - 1 + kMatterSerialDigits;
static_assert(kMatterSerialLength <= chip::DeviceLayer::ConfigurationManager::kMaxSerialNumberLength);

static bool set_factory_matter_serial(char (&serial)[kMatterSerialLength + 1]) {
  // ESP32-C6 returns an EUI-64 with MAC_EXT inserted between the factory MAC halves.
  uint8_t factory_eui[8];
  const esp_err_t error = esp_efuse_mac_get_default(factory_eui);
  if (error != ESP_OK) {
    ESP_LOGE(TAG, "Reading factory MAC for Matter serial failed: %s", esp_err_to_name(error));
    return false;
  }

  const uint8_t mac[] = {factory_eui[0], factory_eui[1], factory_eui[2],
                         factory_eui[5], factory_eui[6], factory_eui[7]};
  constexpr uint8_t blank_mac[6] = {};
  constexpr uint8_t erased_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  if (memcmp(mac, blank_mac, sizeof(mac)) == 0 || memcmp(mac, erased_mac, sizeof(mac)) == 0) {
    ESP_LOGE(TAG, "Factory MAC is blank or erased");
    return false;
  }

  // Match the serial derivation shared with TinyENV.
  char hash_input[sizeof("esp32c6:") + 2 * sizeof(mac)];
  const int input_length = std::snprintf(hash_input, sizeof(hash_input), "esp32c6:%02X%02X%02X%02X%02X%02X",
                                         unsigned(mac[0]), unsigned(mac[1]), unsigned(mac[2]),
                                         unsigned(mac[3]), unsigned(mac[4]), unsigned(mac[5]));
  if (input_length != static_cast<int>(sizeof(hash_input) - 1)) {
    ESP_LOGE(TAG, "Formatting factory MAC for Matter serial failed");
    return false;
  }
  uint8_t digest[chip::Crypto::kSHA256_Hash_Length];
  const auto hash_error = chip::Crypto::Hash_SHA256(reinterpret_cast<const uint8_t *>(hash_input),
                                                    input_length, digest);
  if (hash_error != CHIP_NO_ERROR) {
    ESP_LOGE(TAG, "Hashing factory MAC for Matter serial failed: %" CHIP_ERROR_FORMAT, hash_error.Format());
    return false;
  }

  uint64_t value = 0;
  for (size_t i = 0; i < 8; ++i) {
    value = (value << 8) | digest[i];
  }
  const auto suffix = static_cast<unsigned>(value % 100000);
  const int serial_length = std::snprintf(serial, sizeof(serial), "%s%05u", kMatterSerialPrefix, suffix);
  if (serial_length != static_cast<int>(kMatterSerialLength)) {
    ESP_LOGE(TAG, "Formatting factory Matter serial failed");
    return false;
  }

  // Basic Information reads this key through the DeviceInstanceInfoProvider.
  const auto store_error = chip::DeviceLayer::ConfigurationMgr().StoreSerialNumber(serial, kMatterSerialLength);
  if (store_error != CHIP_NO_ERROR) {
    ESP_LOGE(TAG, "Storing factory Matter serial failed: %" CHIP_ERROR_FORMAT, store_error.Format());
    return false;
  }
  return true;
}

static void normalize_serial_command(char *cmd)
{
    if (!cmd) {
        return;
    }

    size_t len = strlen(cmd);
    if (len == 0) {
        return;
    }

    // Trim leading whitespace.
    size_t start = 0;
    while (start < len && std::isspace(static_cast<unsigned char>(cmd[start]))) {
        start++;
    }

    // Trim trailing whitespace.
    size_t end = len;
    while (end > start && std::isspace(static_cast<unsigned char>(cmd[end - 1]))) {
        end--;
    }

    size_t out = 0;
    for (size_t i = start; i < end; ++i) {
        cmd[out++] = static_cast<char>(std::tolower(static_cast<unsigned char>(cmd[i])));
    }
    cmd[out] = '\0';
}

static void schedule_decommission()
{
    chip::DeviceLayer::SystemLayer().ScheduleLambda([]() {
        auto &fabric_table = chip::Server::GetInstance().GetFabricTable();
        const uint8_t before = fabric_table.FabricCount();
        log_decom_state(decom_state_t::kAccepted, "command accepted on CHIP thread");
        if (before == 0) {
            ESP_LOGI(TAG, "decom: no fabrics to remove");
            s_decom_in_progress = false;
            s_reboot_after_decom = false;
            log_decom_state(decom_state_t::kIdle, "no fabrics");
            return;
        }

        ESP_LOGI(TAG, "decom: removing %u fabric(s)", before);
        s_decom_in_progress = true;
        s_reboot_after_decom = true;
        fabric_table.DeleteAllFabrics();
        log_decom_state(decom_state_t::kDeleteRequested, "DeleteAllFabrics issued");
        ESP_LOGI(TAG, "decom: removal requested, remaining fabrics now %u", fabric_table.FabricCount());
    });
}

static void schedule_factory_reset()
{
    chip::DeviceLayer::SystemLayer().ScheduleLambda([]() {
        ESP_LOGW(TAG, "factoryreset: scheduling full factory reset");
        chip::Server::GetInstance().ScheduleFactoryReset();
    });
}

static void schedule_temperature_sharing(const char *args)
{
    char action_text[8], fabric_text[8], extra;
    auto action = FabricSharing::Action::Status;
    chip::FabricIndex fabric = chip::kUndefinedFabricIndex;
    if (*args != '\0' &&
        (std::sscanf(args, " %7s %7s %c", action_text, fabric_text, &extra) != 2 ||
         !FabricSharing::ParseChange(action_text, fabric_text, action, fabric))) {
        ESP_LOGI(TAG, "Use: temp_share | temp_share on <fabric-index> | temp_share off <fabric-index>");
        return;
    }

    const auto err = chip::DeviceLayer::SystemLayer().ScheduleLambda([action, fabric]() {
        auto report = [action](chip::FabricIndex index) {
            bool enabled;
            const auto result = FabricSharing::Apply(action, index, s_temperature_endpoint,
                                                     kTemperatureClusterId, enabled);
            if (result != CHIP_NO_ERROR) {
                ESP_LOGW(TAG, "Temperature sharing on fabric %u: %" CHIP_ERROR_FORMAT, unsigned(index), result.Format());
                return;
            }
            ESP_LOGI(TAG, "Temperature sharing on fabric %u: %s", unsigned(index), enabled ? "on" : "off");
        };

        if (action != FabricSharing::Action::Status) {
            report(fabric);
            return;
        }
        const auto &fabrics = chip::Server::GetInstance().GetFabricTable();
        if (fabrics.FabricCount() == 0) {
            ESP_LOGI(TAG, "No commissioned fabrics");
        }
        for (const auto &entry : fabrics) {
            ESP_LOGI(TAG, "Fabric %u vendor ID 0x%04x", unsigned(entry.GetFabricIndex()),
                     unsigned(entry.GetVendorId()));
            report(entry.GetFabricIndex());
        }
    });
    if (err != CHIP_NO_ERROR) {
        ESP_LOGW(TAG, "Unable to schedule temperature sharing: %" CHIP_ERROR_FORMAT, err.Format());
    }
}

static void execute_serial_command(const char *cmd)
{
    if (!cmd || cmd[0] == '\0') {
        return;
    }

    ESP_LOGI(TAG, "serial cmd: '%s'", cmd);

    if (strcmp(cmd, "decom") == 0 || strcmp(cmd, "decommission") == 0) {
        ESP_LOGI(TAG, "decom: command accepted");
        schedule_decommission();
        return;
    }

    if (strcmp(cmd, "factoryreset") == 0 || strcmp(cmd, "reset") == 0) {
        schedule_factory_reset();
        return;
    }

    constexpr char sharing_command[] = "temp_share";
    constexpr size_t sharing_command_length = sizeof(sharing_command) - 1;
    if (strncmp(cmd, sharing_command, sharing_command_length) == 0 &&
        (cmd[sharing_command_length] == '\0' || cmd[sharing_command_length] == ' ')) {
        schedule_temperature_sharing(cmd + sharing_command_length);
        return;
    }

    if (strcmp(cmd, "profile") == 0) {
        ESP_LOGI(TAG, "Temp profile: %s (offset %.2fC)",
                 bsec2_app_get_temp_profile(), bsec2_app_get_temp_offset_c());
        ESP_LOGI(TAG, "Use: profile v1 | profile v2 | profile custom <offsetC>");
        return;
    }

    if (strncmp(cmd, "profile custom ", 15) == 0) {
        const char *offset_str = cmd + 15;
        char *end = nullptr;
        float offset_c = strtof(offset_str, &end);
        if (end == offset_str || (end && *end != '\0')) {
            ESP_LOGW(TAG, "Invalid custom offset '%s'. Example: profile custom 4.75", offset_str);
            return;
        }
        esp_err_t err = bsec2_app_set_temp_offset_custom(offset_c, true);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Temp profile set: %s (offset %.2fC)",
                     bsec2_app_get_temp_profile(), bsec2_app_get_temp_offset_c());
        } else {
            ESP_LOGW(TAG, "Invalid custom offset %.3fC. Allowed range: -20.0 to 20.0", offset_c);
        }
        return;
    }

    if (strncmp(cmd, "profile ", 8) == 0) {
        const char *name = cmd + 8;
        esp_err_t err = bsec2_app_set_temp_profile(name, true);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "Temp profile set: %s (offset %.2fC)",
                     bsec2_app_get_temp_profile(), bsec2_app_get_temp_offset_c());
        } else {
            ESP_LOGW(TAG, "Unknown profile '%s'. Valid: v1, v2, custom", name);
        }
        return;
    }

    if (strcmp(cmd, "oled") == 0 || strcmp(cmd, "oled status") == 0) {
        ESP_LOGI(TAG, "OLED bitmap alternation: %s, bitmap: %s",
                 oled_sh1106_get_bitmap_alternation_enabled() ? "on" : "off",
                 oled_sh1106_get_selected_bitmap_name());
        ESP_LOGI(TAG, "Use: oled alt toggle | oled alt on | oled alt off | oled bitmap <name>");
        return;
    }

    if (strcmp(cmd, "oled alt") == 0 || strcmp(cmd, "oled alt toggle") == 0) {
        const bool enabled = oled_sh1106_toggle_bitmap_alternation();
        ESP_LOGI(TAG, "OLED bitmap alternation: %s", enabled ? "on" : "off");
        return;
    }

    if (strcmp(cmd, "oled alt on") == 0) {
        oled_sh1106_set_bitmap_alternation_enabled(true);
        ESP_LOGI(TAG, "OLED bitmap alternation: on");
        return;
    }

    if (strcmp(cmd, "oled alt off") == 0) {
        oled_sh1106_set_bitmap_alternation_enabled(false);
        ESP_LOGI(TAG, "OLED bitmap alternation: off");
        return;
    }

    if (strncmp(cmd, "oled bitmap ", 12) == 0) {
        const char *name = cmd + 12;
        esp_err_t err = oled_sh1106_select_bitmap(name);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "OLED bitmap selected: %s", oled_sh1106_get_selected_bitmap_name());
        } else {
            ESP_LOGW(TAG, "Unknown OLED bitmap '%s'. Available now: kirby", name);
        }
        return;
    }

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
    if (strcmp(cmd, "thdiag") == 0 || strcmp(cmd, "threaddiag") == 0) {
        log_thread_diagnostics_snapshot();
        return;
    }
#endif

    if (strcmp(cmd, "help") == 0) {
        ESP_LOGI(TAG,
                 "serial commands: decom, decommission, factoryreset, reset, profile, profile v1, profile v2, profile custom <offsetC>, oled, oled alt toggle, oled alt on, oled alt off, oled bitmap <name>, thdiag, threaddiag, temp_share [on|off <fabric-index>], help");
        return;
    }

    ESP_LOGW(TAG, "Unknown serial command: '%s' (try 'help')", cmd);
}

static bool ensure_usb_serial_jtag_driver()
{
    if (usb_serial_jtag_is_driver_installed()) {
        return true;
    }
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "USB Serial JTAG install failed, err=%d", err);
        return false;
    }
    return true;
}

static int read_console_char()
{
    uint8_t ch = 0;

    // Try USB-Serial-JTAG first (cu.usbmodem* monitor path).
    if (ensure_usb_serial_jtag_driver()) {
        int n = usb_serial_jtag_read_bytes(&ch, 1, 0);
        if (n == 1) {
            return ch;
        }
    }

#if CONFIG_ESP_CONSOLE_UART
    // Fallback to UART0 console only when UART console is enabled.
    int n = uart_read_bytes(UART_NUM_0, &ch, 1, 0);
    if (n == 1) {
        return ch;
    }
#endif

    return EOF;
}

static void serial_command_task(void *arg)
{
    (void) arg;
    static constexpr size_t kCmdMax = 32;
    char cmd[kCmdMax] = {0};
    size_t idx = 0;

    ESP_LOGI(TAG, "Serial command task ready. Type 'help' for commands (including 'thdiag').");
    while (true) {
        int ch = read_console_char();
        if (ch == EOF) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (ch == '\r' || ch == '\n') {
            if (idx > 0) {
                cmd[idx] = '\0';
                normalize_serial_command(cmd);
                execute_serial_command(cmd);
                idx = 0;
            }
            continue;
        }

        if (ch == 0x08 || ch == 0x7F) { // Backspace / DEL
            if (idx > 0) {
                idx--;
            }
            continue;
        }

        if (idx < (kCmdMax - 1)) {
            cmd[idx++] = static_cast<char>(ch);
        }
    }
}

static esp_err_t factory_reset_button_register()
{
    if (kResetButtonGpio < 0) {
        ESP_LOGI(TAG, "Factory reset button disabled by config");
        return ESP_OK;
    }

    button_handle_t push_button = nullptr;
    const button_config_t btn_cfg = {
        .long_press_time = 5000,
        .short_press_time = 180,
    };
    const button_gpio_config_t btn_gpio_cfg = {
        .gpio_num = kResetButtonGpio,
        .active_level = 0,
        .enable_power_save = false,
        .disable_pull = false,
    };
    esp_err_t err = iot_button_new_gpio_device(&btn_cfg, &btn_gpio_cfg, &push_button);
    VerifyOrReturnError(err == ESP_OK, err);
    return app_reset_button_register(push_button);
}

static void open_commissioning_window_if_necessary()
{
    VerifyOrReturn(chip::Server::GetInstance().GetFabricTable().FabricCount() == 0);

    chip::CommissioningWindowManager  &commissionMgr = chip::Server::GetInstance().GetCommissioningWindowManager();
    VerifyOrReturn(commissionMgr.IsCommissioningWindowOpen() == false);

    // After removing last fabric, this example does not remove the Wi-Fi credentials
    // and still has IP connectivity so, only advertising on DNS-SD.
    CHIP_ERROR err = commissionMgr.OpenBasicCommissioningWindow(chip::System::Clock::Seconds16(300),
                                                                chip::CommissioningWindowAdvertisement::kDnssdOnly);
    if (err != CHIP_NO_ERROR) {
        ESP_LOGE(TAG, "Failed to open commissioning window, err:%" CHIP_ERROR_FORMAT, err.Format());
    }
}

static void log_boot_commissioning_state()
{
    auto &server = chip::Server::GetInstance();
    auto &commission_mgr = server.GetCommissioningWindowManager();
    const uint8_t fabric_count = server.GetFabricTable().FabricCount();
    const bool commissioning_window_open = commission_mgr.IsCommissioningWindowOpen();

    if (fabric_count > 0) {
        ESP_LOGI(TAG, "Matter fabric config detected (%u fabric%s). Commissioning window remains closed.",
                 fabric_count, (fabric_count == 1) ? "" : "s");
        return;
    }

    ESP_LOGI(TAG, "No Matter fabric config detected. Commissioning window %s.",
             commissioning_window_open ? "is open" : "is closed");
}

static void reset_discovery_after_decommission()
{
    auto &commissionMgr = chip::Server::GetInstance().GetCommissioningWindowManager();
    if (commissionMgr.IsCommissioningWindowOpen()) {
        ESP_LOGI(TAG, "decom: closing existing commissioning window before re-open");
        commissionMgr.CloseCommissioningWindow();
    }

    open_commissioning_window_if_necessary();

    // Force DNS-SD service refresh after fabric removal to avoid stale operational advertisements.
    chip::app::DnssdServer::Instance().StartServer(chip::Dnssd::CommissioningMode::kEnabledBasic);
    ESP_LOGI(TAG, "decom: discovery services restart requested");
}

static void decommission_reboot_timer_cb(chip::System::Layer *systemLayer, void *appState)
{
    (void) systemLayer;
    (void) appState;
    ESP_LOGW(TAG, "decom: rebooting to clear stale sessions");
    esp_restart();
}

static void update_oled_commissioning_state()
{
    const bool is_uncommissioned = (chip::Server::GetInstance().GetFabricTable().FabricCount() == 0);
    oled_sh1106_set_commissioning_active(is_uncommissioned);
}

static void push_commissioning_qr_to_oled()
{
    char qr_buf[128] = {0};
    chip::MutableCharSpan qr_span(qr_buf);

    CHIP_ERROR qr_err = GetQRCode(qr_span, chip::RendezvousInformationFlags(chip::RendezvousInformationFlag::kBLE));

    if (qr_err != CHIP_NO_ERROR) {
        ESP_LOGW(TAG, "Failed to generate QR payload for OLED, err=%" CHIP_ERROR_FORMAT, qr_err.Format());
        qr_buf[0] = '\0';
    }
    oled_sh1106_set_commissioning_qr(qr_buf);
}


#ifdef CONFIG_WALL_ENV_TEMPERATURE_SHARING
static constexpr bool kAutomaticTemperatureSharing = true;
#else
static constexpr bool kAutomaticTemperatureSharing = false;
#endif

static FabricSharing::Profile s_temperature_profile(kTemperatureClusterId, "mmws");
static FabricSharing::Profile s_time_profile(kTimeSyncClusterId, "time");

static void app_event_cb(const ChipDeviceEvent *event, intptr_t arg)
{
    switch (event->Type) {
    case chip::DeviceLayer::DeviceEventType::kCommissioningComplete:
        ESP_LOGI(TAG, "Commissioning complete");
        update_oled_commissioning_state();
        break;

    case chip::DeviceLayer::DeviceEventType::kFailSafeTimerExpired:
        ESP_LOGI(TAG, "Commissioning failed, fail safe timer expired");
        break;

    case chip::DeviceLayer::DeviceEventType::kFabricRemoved:
        ESP_LOGI(TAG, "Fabric removed successfully");
        if (s_decom_in_progress) {
            auto &fabric_table = chip::Server::GetInstance().GetFabricTable();
            ESP_LOGI(TAG, "decom: fabric removed event, remaining fabrics=%u", fabric_table.FabricCount());
            log_decom_state(decom_state_t::kFabricEvent, "fabric removed event");
        }
        open_commissioning_window_if_necessary();
        push_commissioning_qr_to_oled();
        update_oled_commissioning_state();
        if (s_reboot_after_decom && chip::Server::GetInstance().GetFabricTable().FabricCount() == 0) {
            log_decom_state(decom_state_t::kServicesReset, "all fabrics removed");
            reset_discovery_after_decommission();
            s_decom_in_progress = false;
            s_reboot_after_decom = false;
            log_decom_state(decom_state_t::kRebootScheduled, "reboot in 1200 ms");
            chip::DeviceLayer::SystemLayer().StartTimer(chip::System::Clock::Milliseconds32(1200),
                                                        decommission_reboot_timer_cb, nullptr);
        }
        break;

    case chip::DeviceLayer::DeviceEventType::kBLEDeinitialized:
        ESP_LOGI(TAG, "BLE deinitialized and memory reclaimed");
        break;

    default:
        break;
    }
}

// This callback is called for every attribute update. Since this device is a sensor-only
// device, we don't expect any attribute writes from the network.
static esp_err_t app_attribute_update_cb(esp_matter::attribute::callback_type_t type, uint16_t endpoint_id, uint32_t cluster_id,
                                        uint32_t attribute_id, esp_matter_attr_val_t *val, void *priv_data)
{
    if (cluster_id == kTimeSyncClusterId) {
        ESP_LOGI(TAG, "TimeSync attr event: type=%s ep=%u attr=0x%08" PRIX32 " val_type=%d",
                 attribute_cb_type_str(type), endpoint_id, attribute_id, val ? static_cast<int>(val->type) : -1);

        if (!val) {
            return ESP_OK;
        }

        if (attribute_id == chip::app::Clusters::TimeSynchronization::Attributes::UTCTime::Id) {
            if (val->type == ESP_MATTER_VAL_TYPE_UINT64 || val->type == ESP_MATTER_VAL_TYPE_NULLABLE_UINT64) {
                ESP_LOGI(TAG, "TimeSync UTCTime value=%" PRIu64, val->val.u64);
            }
        } else if (attribute_id == chip::app::Clusters::TimeSynchronization::Attributes::Granularity::Id) {
            if (val->type == ESP_MATTER_VAL_TYPE_ENUM8 || val->type == ESP_MATTER_VAL_TYPE_NULLABLE_ENUM8) {
                ESP_LOGI(TAG, "TimeSync Granularity=%u", static_cast<unsigned>(val->val.u8));
            }
        } else if (attribute_id == chip::app::Clusters::TimeSynchronization::Attributes::TimeSource::Id) {
            if (val->type == ESP_MATTER_VAL_TYPE_ENUM8 || val->type == ESP_MATTER_VAL_TYPE_NULLABLE_ENUM8) {
                ESP_LOGI(TAG, "TimeSync TimeSource=%u", static_cast<unsigned>(val->val.u8));
            }
        } else if (attribute_id == chip::app::Clusters::TimeSynchronization::Attributes::LocalTime::Id) {
            if (val->type == ESP_MATTER_VAL_TYPE_UINT64 || val->type == ESP_MATTER_VAL_TYPE_NULLABLE_UINT64) {
                ESP_LOGI(TAG, "TimeSync LocalTime=%" PRIu64, val->val.u64);
            }
        }
    }

    return ESP_OK;
}

static esp_err_t app_identification_cb(esp_matter::identification::callback_type_t type, uint16_t endpoint_id, uint8_t effect_id,
                                      uint8_t effect_variant, void *priv_data)
{
    return ESP_OK;
}

extern "C" void app_main()
{
    /* Initialize the ESP NVS layer */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS init returned %d; erasing NVS partition and retrying", nvs_err);
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ABORT_APP_ON_FAILURE(nvs_err == ESP_OK, ESP_LOGE(TAG, "Failed to initialize NVS, err:%d", nvs_err));
    char matter_serial[kMatterSerialLength + 1];
    ABORT_APP_ON_FAILURE(set_factory_matter_serial(matter_serial),
                         ESP_LOGE(TAG, "Matter startup stopped because a per-unit serial is unavailable"));
    static char boot_serial_line[sizeof("Serial #: ") + kMatterSerialLength];
    std::snprintf(boot_serial_line, sizeof(boot_serial_line), "Serial #: %s", matter_serial);
    ESP_LOGI(TAG, "%s", boot_serial_line);

    // Keep monitor output readable: suppress per-attribute value dumps from esp-matter.
    esp_log_level_set("esp_matter_attribute", ESP_LOG_WARN);

    /* Initialize push button on the dev-kit to reset the device */
    esp_err_t err = factory_reset_button_register();
    ABORT_APP_ON_FAILURE(ESP_OK == err, ESP_LOGE(TAG, "Failed to initialize reset button, err:%d", err));

    // Optional OLED splash/status task (does not abort app on failure).
    (void) oled_sh1106_start(boot_serial_line);

    /* Create a Matter node (Root Node device type on endpoint 0 is added automatically) */
    esp_matter::node::config_t node_config;
    esp_matter::node_t *node = esp_matter::node::create(&node_config, app_attribute_update_cb, app_identification_cb);
    ABORT_APP_ON_FAILURE(node != nullptr, ESP_LOGE(TAG, "Failed to create Matter node"));

    // Keep temperature and humidity on dedicated endpoints for better Apple Home UI mapping.
    esp_matter::endpoint::temperature_sensor::config_t temp_sensor_cfg;
    esp_matter::endpoint_t *temp_ep = esp_matter::endpoint::temperature_sensor::create(node, &temp_sensor_cfg, 0, nullptr);
    ABORT_APP_ON_FAILURE(temp_ep != nullptr, ESP_LOGE(TAG, "Failed to create temperature endpoint"));

    esp_matter::endpoint::humidity_sensor::config_t humidity_sensor_cfg;
    esp_matter::endpoint_t *humidity_ep = esp_matter::endpoint::humidity_sensor::create(node, &humidity_sensor_cfg, 0, nullptr);
    ABORT_APP_ON_FAILURE(humidity_ep != nullptr, ESP_LOGE(TAG, "Failed to create humidity endpoint"));

    // Keep AQ as a dedicated Air Quality Sensor endpoint.
    esp_matter::endpoint_t *aq_ep = esp_matter::endpoint::create(node, 0, nullptr);
    ABORT_APP_ON_FAILURE(aq_ep != nullptr, ESP_LOGE(TAG, "Failed to create air-quality endpoint"));
    esp_matter::cluster::descriptor::config_t descriptor_cfg;
    ABORT_APP_ON_FAILURE(esp_matter::cluster::descriptor::create(aq_ep, &descriptor_cfg, esp_matter::CLUSTER_FLAG_SERVER) != nullptr,
                         ESP_LOGE(TAG, "Failed to create descriptor cluster on AQ endpoint"));
    ABORT_APP_ON_FAILURE(
        esp_matter::endpoint::add_device_type(aq_ep, ESP_MATTER_AIR_QUALITY_SENSOR_DEVICE_TYPE_ID,
                                              ESP_MATTER_AIR_QUALITY_SENSOR_DEVICE_TYPE_VERSION) == ESP_OK,
        ESP_LOGE(TAG, "Failed to add air-quality device type"));
    esp_matter::cluster::identify::config_t identify_cfg;
    ABORT_APP_ON_FAILURE(esp_matter::cluster::identify::create(aq_ep, &identify_cfg, esp_matter::CLUSTER_FLAG_SERVER) != nullptr,
                         ESP_LOGE(TAG, "Failed to create identify cluster on AQ endpoint"));

    esp_matter::cluster_t *aq_cluster = esp_matter::cluster::create(aq_ep, chip::app::Clusters::AirQuality::Id, esp_matter::CLUSTER_FLAG_SERVER);
    ABORT_APP_ON_FAILURE(aq_cluster != nullptr, ESP_LOGE(TAG, "Failed to create AirQuality cluster"));
    using namespace esp_matter::cluster::air_quality::feature;
    const uint32_t aq_features = fair::get_id() | moderate::get_id() | very_poor::get_id() | extremely_poor::get_id();
    ABORT_APP_ON_FAILURE(esp_matter::cluster::global::attribute::create_feature_map(aq_cluster, aq_features) != nullptr,
                         ESP_LOGE(TAG, "Failed to create AirQuality FeatureMap"));
    ABORT_APP_ON_FAILURE(
        esp_matter::attribute::create(
            aq_cluster, chip::app::Clusters::AirQuality::Attributes::AirQuality::Id, esp_matter::ATTRIBUTE_FLAG_NONE,
            esp_matter_enum8(chip::to_underlying(chip::app::Clusters::AirQuality::AirQualityEnum::kUnknown))) != nullptr,
        ESP_LOGE(TAG, "Failed to create AirQuality measured-value attribute"));
    ABORT_APP_ON_FAILURE(esp_matter::cluster::global::attribute::create_cluster_revision(aq_cluster, 1) != nullptr,
                         ESP_LOGE(TAG, "Failed to create AirQuality ClusterRevision"));

    // Add CO2 concentration cluster on the air-quality endpoint.
    esp_matter::cluster::carbon_dioxide_concentration_measurement::config_t co2_cfg;
    co2_cfg.delegate = nullptr;
    co2_cfg.feature_flags = esp_matter::cluster::carbon_dioxide_concentration_measurement::feature::numeric_measurement::get_id();
    // Home Assistant skips null measurements on the first interview.
    co2_cfg.features.numeric_measurement.measured_value = 500.0f; // Startup placeholder in ppm.
    esp_matter::cluster_t *co2_cluster =
        esp_matter::cluster::carbon_dioxide_concentration_measurement::create(aq_ep, &co2_cfg, esp_matter::CLUSTER_FLAG_SERVER);
    ABORT_APP_ON_FAILURE(co2_cluster != nullptr, ESP_LOGE(TAG, "Failed to create CO2 cluster"));

    esp_matter::cluster::total_volatile_organic_compounds_concentration_measurement::config_t tvoc_cfg;
    tvoc_cfg.delegate = nullptr;
    tvoc_cfg.feature_flags = esp_matter::cluster::concentration_measurement::feature::numeric_measurement::get_id();
    tvoc_cfg.features.numeric_measurement.measured_value = 0.0f; // Startup placeholder in ppm.
    tvoc_cfg.features.numeric_measurement.measurement_unit = 0x00; // ppm
    esp_matter::cluster_t *tvoc_cluster =
        esp_matter::cluster::total_volatile_organic_compounds_concentration_measurement::create(
            aq_ep, &tvoc_cfg, esp_matter::CLUSTER_FLAG_SERVER);
    ABORT_APP_ON_FAILURE(tvoc_cluster != nullptr, ESP_LOGE(TAG, "Failed to create TVOC cluster"));

    // Append pressure after Air Quality to preserve the existing sensor endpoint IDs.
    esp_matter::endpoint::pressure_sensor::config_t pressure_sensor_cfg;
    esp_matter::endpoint_t *pressure_ep = esp_matter::endpoint::pressure_sensor::create(node, &pressure_sensor_cfg, 0, nullptr);
    ABORT_APP_ON_FAILURE(pressure_ep != nullptr, ESP_LOGE(TAG, "Failed to create pressure endpoint"));

    const uint16_t temp_endpoint_id = esp_matter::endpoint::get_id(temp_ep);
    s_temperature_endpoint = temp_endpoint_id;
    const uint16_t humidity_endpoint_id = esp_matter::endpoint::get_id(humidity_ep);
    const uint16_t air_quality_endpoint_id = esp_matter::endpoint::get_id(aq_ep);
    const uint16_t pressure_endpoint_id = esp_matter::endpoint::get_id(pressure_ep);
    ESP_LOGI(TAG, "Sensor endpoints: temp=%u humidity=%u aq/co2/tvoc=%u pressure=%u",
             temp_endpoint_id, humidity_endpoint_id, air_quality_endpoint_id, pressure_endpoint_id);

    // Keep Time Sync available on endpoint 0. If ZAP already instantiated this cluster,
    // create() is a no-op and returns the existing instance.
    ABORT_APP_ON_FAILURE(init_time_sync_cluster(node), ESP_LOGE(TAG, "Failed to ensure Time Synchronization cluster on endpoint 0"));

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
    /* Set OpenThread platform config */
    esp_openthread_platform_config_t config = {
        .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
        .port_config = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
    };
    set_openthread_platform_config(&config);
#endif

    // Initialize network glue early so that when CHIP brings up mDNS/DNS-SD during
    // esp_matter::start(), it's already able to bind to the OpenThread netif.
    init_network_driver();

    /* Matter start */
    err = esp_matter::start(app_event_cb);
    ABORT_APP_ON_FAILURE(err == ESP_OK, ESP_LOGE(TAG, "Failed to start Matter, err:%d", err));

    const auto profile_error = chip::DeviceLayer::SystemLayer().ScheduleLambda([]() {
        ESP_LOGI(TAG, "Automatic temperature sharing: %s", kAutomaticTemperatureSharing ? "enabled" : "disabled");
        const auto temperature_error = s_temperature_profile.Start(s_temperature_endpoint, kAutomaticTemperatureSharing,
            [](chip::FabricIndex index, CHIP_ERROR result) {
                ESP_LOGW(TAG, "Temperature sharing profile, fabric %u: %" CHIP_ERROR_FORMAT,
                         unsigned(index), result.Format());
            });
        const auto time_error = s_time_profile.Start(kTimeSyncEndpoint, true,
            [](chip::FabricIndex index, CHIP_ERROR result) {
                ESP_LOGW(TAG, "Time sharing profile, fabric %u: %" CHIP_ERROR_FORMAT,
                         unsigned(index), result.Format());
            });

        // Register both profiles before either can remove an entry and shift ACL indices.
        if (temperature_error == CHIP_NO_ERROR) {
            s_temperature_profile.ReconcileExistingFabrics();
        } else {
            ESP_LOGE(TAG, "Could not start temperature sharing profile: %" CHIP_ERROR_FORMAT, temperature_error.Format());
        }
        if (time_error == CHIP_NO_ERROR) {
            s_time_profile.ReconcileExistingFabrics();
        } else {
            ESP_LOGE(TAG, "Could not start time sharing profile: %" CHIP_ERROR_FORMAT, time_error.Format());
        }
    });
    if (profile_error != CHIP_NO_ERROR) {
        ESP_LOGE(TAG, "Could not schedule fabric sharing setup: %" CHIP_ERROR_FORMAT, profile_error.Format());
    }

    ABORT_APP_ON_FAILURE(init_ota_requestor(), ESP_LOGE(TAG, "Failed to initialize OTA Requestor"));
    log_ota_partition_state("boot");

    log_boot_commissioning_state();

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
    // Force Router-capable behavior for better Thread mesh relay coverage.
    if (chip::DeviceLayer::ConnectivityMgr().SetThreadDeviceType(
            chip::DeviceLayer::ConnectivityManager::kThreadDeviceType_Router) != CHIP_NO_ERROR) {
        ESP_LOGW(TAG, "Failed to set Thread device type to Router");
    } else {
        ESP_LOGI(TAG, "Thread device type set to Router");
    }
#endif

    if (xTaskCreate(serial_command_task, "serial_cmd", 4096, nullptr, 4, nullptr) != pdPASS) {
        ESP_LOGW(TAG, "Failed to start serial command task");
    }

    // Print commissioning codes on every boot to simplify bring-up/testing.
    ESP_LOGI(TAG, "Matter commissioning codes:");
    PrintOnboardingCodes(chip::RendezvousInformationFlags(chip::RendezvousInformationFlag::kBLE));
    push_commissioning_qr_to_oled();
    update_oled_commissioning_state();

    // Start BSEC2 processing loop (updates split sensor endpoints).
    bsec2_app_config_t bsec_cfg = {
        .temp_endpoint = temp_endpoint_id,
        .humidity_endpoint = humidity_endpoint_id,
        .air_quality_endpoint = air_quality_endpoint_id,
        .co2_endpoint = air_quality_endpoint_id,
        .tvoc_endpoint = air_quality_endpoint_id,
        .pressure_endpoint = pressure_endpoint_id,
    };
    err = bsec2_app_start(&bsec_cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BSEC2 init failed (%d); continuing without sensor publishing", err);
    }

    (void) confirm_ota_image_if_pending();
    log_ota_partition_state("validated");
}
