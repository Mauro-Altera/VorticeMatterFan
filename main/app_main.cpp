#include <esp_err.h>
#include <esp_log.h>
#include <esp_matter.h>
#include <esp_matter_attribute_utils.h>
#include <esp_matter_endpoint.h>
#include <esp_matter_attribute_impl.h>
#include <nvs_flash.h>
#include <esp_timer.h>
#include <stdio.h>
#include <string.h>

#include <app/clusters/mode-base-server/mode-base-cluster-objects.h>
#include <app/clusters/mode-select-server/supported-modes-manager.h>
#include <app/server/CommissioningWindowManager.h>
#include <app/server/Server.h>
#include <app/util/attribute-storage.h>
#include <button_gpio.h>
#include <iot_button.h>
#include <lib/support/CHIPMem.h>
#include <lib/support/CodeUtils.h>
#include <platform/CHIPDeviceLayer.h>
#include <app_reset.h>
#include <sdkconfig.h>

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
#include <esp_openthread.h>
#endif

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hru_modbus.h"
#include "hru_state.h"

using namespace chip::app::Clusters;
using namespace esp_matter;
using namespace esp_matter::endpoint;

static const char *TAG = "vortice_fan";
static constexpr uint16_t k_commissioning_window_timeout_seconds = 300;
static constexpr uint32_t k_publish_period_ms = 3000;
static constexpr uint32_t k_command_debounce_ms = 600;
static constexpr uint8_t k_mode_select_auto = 0;
static constexpr uint8_t k_mode_select_vacation = 1;
static constexpr char k_node_label[] = "Vortice HRU Fan";
static constexpr char k_unique_id[] = "VORTICE-HRU-FAN-001";
static constexpr char k_serial_number[] = "VORTICE-HRU-FAN-001";

static uint16_t s_fan_endpoint_id = 0;
static uint16_t s_vacation_endpoint_id = 0;
static uint16_t s_mode_select_endpoint_id = 0;
static bool s_internal_attribute_update = false;
static uint8_t s_last_published_percent = UINT8_MAX;
static portMUX_TYPE s_pending_command_lock = portMUX_INITIALIZER_UNLOCKED;
static bool s_pending_speed_valid = false;
static hru_speed_t s_pending_speed = HRU_SPEED_0;
static int64_t s_pending_speed_updated_us = 0;
static int8_t s_last_published_vacation_on = -1;
static int8_t s_last_published_mode_select = -1;

namespace {

using VorticeModeOptionStruct = ModeSelect::Structs::ModeOptionStruct::Type;
using SemanticTagStructType = ModeSelect::Structs::SemanticTagStruct::Type;

const SemanticTagStructType k_auto_mode_tags[] = {
    { .mfgCode = static_cast<chip::VendorId>(0), .value = static_cast<uint16_t>(ModeBase::ModeTag::kAuto) },
};

const SemanticTagStructType k_vacation_mode_tags[] = {
    { .mfgCode = static_cast<chip::VendorId>(0), .value = static_cast<uint16_t>(ModeBase::ModeTag::kVacation) },
};

const VorticeModeOptionStruct k_mode_options[] = {
    {
        .label = chip::CharSpan::fromCharString("Auto"),
        .mode = k_mode_select_auto,
        .semanticTags = chip::app::DataModel::List<const SemanticTagStructType>(k_auto_mode_tags),
    },
    {
        .label = chip::CharSpan::fromCharString("Vacanza"),
        .mode = k_mode_select_vacation,
        .semanticTags = chip::app::DataModel::List<const SemanticTagStructType>(k_vacation_mode_tags),
    },
};

class VorticeModeSelectManager : public ModeSelect::SupportedModesManager {
public:
    ModeOptionsProvider getModeOptionsProvider(chip::EndpointId endpoint_id) const override
    {
        if (endpoint_id != s_mode_select_endpoint_id) {
            return ModeOptionsProvider();
        }

        return ModeOptionsProvider(k_mode_options, k_mode_options + (sizeof(k_mode_options) / sizeof(k_mode_options[0])));
    }

    chip::Protocols::InteractionModel::Status getModeOptionByMode(chip::EndpointId endpoint_id,
                                                                   uint8_t mode,
                                                                   const VorticeModeOptionStruct **data_ptr) const override
    {
        ModeOptionsProvider provider = getModeOptionsProvider(endpoint_id);
        for (const auto &option : provider) {
            if (option.mode == mode) {
                *data_ptr = &option;
                return chip::Protocols::InteractionModel::Status::Success;
            }
        }

        return chip::Protocols::InteractionModel::Status::NotFound;
    }
};

VorticeModeSelectManager s_mode_select_manager;

} // namespace

static void open_commissioning_window()
{
    chip::CommissioningWindowManager &commission_mgr =
        chip::Server::GetInstance().GetCommissioningWindowManager();

    if (commission_mgr.IsCommissioningWindowOpen()) {
        ESP_LOGI(TAG, "Commissioning window already open");
        return;
    }

    constexpr auto timeout = chip::System::Clock::Seconds16(k_commissioning_window_timeout_seconds);
    CHIP_ERROR err = commission_mgr.OpenBasicCommissioningWindow(
        timeout, chip::CommissioningWindowAdvertisement::kDnssdOnly);
    if (err != CHIP_NO_ERROR) {
        ESP_LOGE(TAG, "Failed to open commissioning window: %" CHIP_ERROR_FORMAT, err.Format());
        return;
    }

    ESP_LOGI(TAG, "Commissioning window opened from service button");
}

static void service_button_short_press_cb(void *arg, void *data)
{
    (void)arg;
    (void)data;

    ESP_LOGI(TAG, "Service button short press: opening commissioning window");
    LogErrorOnFailure(chip::DeviceLayer::PlatformMgr().ScheduleWork([](intptr_t) {
        open_commissioning_window();
    }));
}

static esp_err_t service_button_register()
{
    button_handle_t handle = nullptr;
    const button_config_t button_config = {};
    const button_gpio_config_t gpio_config = {
        .gpio_num = CONFIG_VORTICE_SERVICE_BUTTON_GPIO,
        .active_level = CONFIG_VORTICE_SERVICE_BUTTON_ACTIVE_LEVEL,
        .enable_power_save = false,
        .disable_pull = false,
    };

    esp_err_t err = iot_button_new_gpio_device(&button_config, &gpio_config, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create service button on GPIO%d: %d",
                 CONFIG_VORTICE_SERVICE_BUTTON_GPIO, err);
        return err;
    }

    err = iot_button_register_cb(handle, BUTTON_SINGLE_CLICK, nullptr, service_button_short_press_cb, nullptr);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register service button short press: %d", err);
        return err;
    }

    err = app_reset_button_register(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register service button factory reset: %d", err);
        return err;
    }

    ESP_LOGI(TAG, "Service button registered on GPIO%d active_level=%d",
             CONFIG_VORTICE_SERVICE_BUTTON_GPIO, CONFIG_VORTICE_SERVICE_BUTTON_ACTIVE_LEVEL);
    return ESP_OK;
}

static uint8_t clamp_percent(uint8_t percent)
{
    return percent > 100 ? 100 : percent;
}

static uint8_t fan_mode_from_percent(uint8_t percent)
{
    if (percent == 0) {
        return 0; // Off
    }
    return 3; // High. PercentSetting carries the requested speed.
}

static hru_model_t current_hru_model()
{
    hru_state_t state = {};
    if (hru_state_get_copy(&state)) {
        return state.model;
    }

    return HRU_MODEL_UNKNOWN;
}

static uint8_t quantize_percent(uint8_t percent)
{
    hru_model_t model = current_hru_model();
    hru_speed_t speed = hru_state_matter_percent_to_speed_for_model(model, clamp_percent(percent));
    return hru_state_speed_to_matter_percent_for_model(model, speed);
}

static uint8_t confirmed_percent()
{
    if (s_last_published_percent != UINT8_MAX) {
        return s_last_published_percent;
    }

    hru_state_t state = {};
    if (hru_state_get_copy(&state)) {
        return hru_state_speed_to_matter_percent_for_model(state.model, state.speed);
    }

    return 0;
}

static void keep_attribute_at_confirmed_percent(esp_matter_attr_val_t *val)
{
    if (val != nullptr) {
        val->val.u8 = confirmed_percent();
    }
}

static void schedule_speed_command(hru_speed_t speed)
{
    portENTER_CRITICAL(&s_pending_command_lock);
    s_pending_speed = speed;
    s_pending_speed_valid = true;
    s_pending_speed_updated_us = esp_timer_get_time();
    portEXIT_CRITICAL(&s_pending_command_lock);
}

static void schedule_percent_command(uint8_t percent)
{
    hru_model_t model = current_hru_model();
    hru_speed_t speed = hru_state_matter_percent_to_speed_for_model(model, quantize_percent(percent));
    schedule_speed_command(speed);
}

static void publish_fan_percent(uint8_t percent)
{
    if (s_fan_endpoint_id == 0) {
        return;
    }

    percent = clamp_percent(percent);
    if (percent == s_last_published_percent) {
        return;
    }

    s_internal_attribute_update = true;
    esp_matter_attr_val_t current_percent = esp_matter_uint8(percent);
    attribute::update(s_fan_endpoint_id,
                      FanControl::Id,
                      FanControl::Attributes::PercentCurrent::Id,
                      &current_percent);

    esp_matter_attr_val_t setting_percent = esp_matter_nullable_uint8(nullable<uint8_t>(percent));
    attribute::update(s_fan_endpoint_id,
                      FanControl::Id,
                      FanControl::Attributes::PercentSetting::Id,
                      &setting_percent);

    esp_matter_attr_val_t fan_mode = esp_matter_enum8(fan_mode_from_percent(percent));
    attribute::update(s_fan_endpoint_id,
                      FanControl::Id,
                      FanControl::Attributes::FanMode::Id,
                      &fan_mode);
    s_internal_attribute_update = false;
    s_last_published_percent = percent;
}

static void publish_vacation_on(bool on)
{
    if (s_vacation_endpoint_id == 0) {
        return;
    }

    int8_t on_value = on ? 1 : 0;
    if (on_value == s_last_published_vacation_on) {
        return;
    }

    s_internal_attribute_update = true;
    esp_matter_attr_val_t on_off = esp_matter_bool(on);
    attribute::update(s_vacation_endpoint_id,
                      OnOff::Id,
                      OnOff::Attributes::OnOff::Id,
                      &on_off);
    s_internal_attribute_update = false;
    s_last_published_vacation_on = on_value;
}

static void publish_mode_select(uint8_t mode)
{
    if (s_mode_select_endpoint_id == 0) {
        return;
    }

    if (mode == s_last_published_mode_select) {
        return;
    }

    s_internal_attribute_update = true;
    esp_matter_attr_val_t current_mode = esp_matter_uint8(mode);
    attribute::update(s_mode_select_endpoint_id,
                      ModeSelect::Id,
                      ModeSelect::Attributes::CurrentMode::Id,
                      &current_mode);
    s_internal_attribute_update = false;
    s_last_published_mode_select = mode;
}

static esp_err_t app_identification_cb(identification::callback_type_t type,
                                       uint16_t endpoint_id,
                                       uint8_t effect_id,
                                       uint8_t effect_variant,
                                       void *priv_data)
{
    ESP_LOGI(TAG,
             "Identify callback: type=%u endpoint=%u effect=%u variant=%u",
             type,
             endpoint_id,
             effect_id,
             effect_variant);
    return ESP_OK;
}

static esp_err_t handle_fan_attribute_update(uint32_t attribute_id, esp_matter_attr_val_t *val)
{
    if (s_internal_attribute_update) {
        return ESP_OK;
    }

    if (attribute_id == FanControl::Attributes::PercentSetting::Id) {
        uint8_t requested_percent = clamp_percent(val->val.u8);
        uint8_t target_percent = quantize_percent(requested_percent);
        ESP_LOGI(TAG, "Matter command: PercentSetting=%u -> pending %u", requested_percent, target_percent);
        schedule_percent_command(target_percent);
        keep_attribute_at_confirmed_percent(val);
        return ESP_OK;
    }

    if (attribute_id == FanControl::Attributes::FanMode::Id) {
        uint8_t fan_mode = val->val.u8;
        if (fan_mode == 0) {
            ESP_LOGI(TAG, "Matter command: FanMode=0 -> pending 0");
            schedule_percent_command(0);
        } else {
            ESP_LOGI(TAG, "Matter command: FanMode=%u ignored; PercentSetting carries the speed", fan_mode);
        }
        val->val.u8 = fan_mode_from_percent(confirmed_percent());
        return ESP_OK;
    }

    return ESP_OK;
}

static esp_err_t handle_vacation_attribute_update(uint32_t attribute_id, esp_matter_attr_val_t *val)
{
    if (s_internal_attribute_update) {
        return ESP_OK;
    }

    if (attribute_id == OnOff::Attributes::OnOff::Id) {
        hru_model_t model = current_hru_model();
        hru_speed_t speed = val->val.b ? hru_state_model_vacation_speed(model) : HRU_SPEED_2;
        ESP_LOGI(TAG, "Matter command: Vacation=%s model=%d -> V%d",
                 val->val.b ? "on" : "off", model, speed);
        schedule_speed_command(speed);
        return ESP_OK;
    }

    return ESP_OK;
}

static esp_err_t handle_mode_select_attribute_update(uint32_t attribute_id, esp_matter_attr_val_t *val)
{
    if (s_internal_attribute_update) {
        return ESP_OK;
    }

    if (attribute_id == ModeSelect::Attributes::CurrentMode::Id) {
        hru_model_t model = current_hru_model();
        uint8_t mode = val->val.u8;
        hru_speed_t speed = HRU_SPEED_2;

        if (mode == k_mode_select_vacation) {
            speed = hru_state_model_vacation_speed(model);
        } else if (mode != k_mode_select_auto) {
            ESP_LOGW(TAG, "Matter command: unsupported ModeSelect mode=%u", mode);
            return ESP_ERR_INVALID_ARG;
        }

        ESP_LOGI(TAG, "Matter command: ModeSelect=%s model=%d -> V%d",
                 mode == k_mode_select_vacation ? "Vacanza" : "Auto", model, speed);
        schedule_speed_command(speed);
        return ESP_OK;
    }

    return ESP_OK;
}

static esp_err_t app_attribute_update_cb(attribute::callback_type_t type,
                                         uint16_t endpoint_id,
                                         uint32_t cluster_id,
                                         uint32_t attribute_id,
                                         esp_matter_attr_val_t *val,
                                         void *priv_data)
{
    if ((type == attribute::PRE_UPDATE) && (endpoint_id == s_fan_endpoint_id) && (cluster_id == FanControl::Id)) {
        return handle_fan_attribute_update(attribute_id, val);
    }

    if ((type == attribute::PRE_UPDATE) && (endpoint_id == s_vacation_endpoint_id) && (cluster_id == OnOff::Id)) {
        return handle_vacation_attribute_update(attribute_id, val);
    }

    if ((type == attribute::PRE_UPDATE) && (endpoint_id == s_mode_select_endpoint_id) &&
        (cluster_id == ModeSelect::Id)) {
        return handle_mode_select_attribute_update(attribute_id, val);
    }

    return ESP_OK;
}

static void app_event_cb(const ChipDeviceEvent *event, intptr_t arg)
{
    switch (event->Type) {
    case chip::DeviceLayer::DeviceEventType::kInterfaceIpAddressChanged:
        ESP_LOGI(TAG, "Interface IP address changed");
        break;

    case chip::DeviceLayer::DeviceEventType::kCommissioningComplete:
        ESP_LOGI(TAG, "Commissioning complete");
        break;

    case chip::DeviceLayer::DeviceEventType::kCommissioningSessionStarted:
        ESP_LOGI(TAG, "Commissioning session started");
        break;

    case chip::DeviceLayer::DeviceEventType::kCommissioningSessionStopped:
        ESP_LOGI(TAG, "Commissioning session stopped");
        break;

    case chip::DeviceLayer::DeviceEventType::kCommissioningWindowOpened:
        ESP_LOGI(TAG, "Commissioning window opened");
        break;

    case chip::DeviceLayer::DeviceEventType::kCommissioningWindowClosed:
        ESP_LOGI(TAG, "Commissioning window closed");
        break;

    case chip::DeviceLayer::DeviceEventType::kFabricRemoved:
        ESP_LOGI(TAG, "Fabric removed");
        if (chip::Server::GetInstance().GetFabricTable().FabricCount() == 0) {
            chip::CommissioningWindowManager &commission_mgr =
                chip::Server::GetInstance().GetCommissioningWindowManager();
            constexpr auto timeout =
                chip::System::Clock::Seconds16(k_commissioning_window_timeout_seconds);
            if (!commission_mgr.IsCommissioningWindowOpen()) {
                CHIP_ERROR err = commission_mgr.OpenBasicCommissioningWindow(
                    timeout, chip::CommissioningWindowAdvertisement::kDnssdOnly);
                if (err != CHIP_NO_ERROR) {
                    ESP_LOGE(TAG, "Failed to open commissioning window: %" CHIP_ERROR_FORMAT, err.Format());
                }
            }
        }
        break;

    default:
        break;
    }
}

static void matter_to_hru_task(void *arg)
{
    (void)arg;

    while (true) {
        bool should_send = false;
        hru_speed_t speed = HRU_SPEED_0;
        int64_t now_us = esp_timer_get_time();

        portENTER_CRITICAL(&s_pending_command_lock);
        if (s_pending_speed_valid &&
            (now_us - s_pending_speed_updated_us) >= (int64_t)k_command_debounce_ms * 1000) {
            speed = s_pending_speed;
            s_pending_speed_valid = false;
            should_send = true;
        }
        portEXIT_CRITICAL(&s_pending_command_lock);

        if (should_send) {
            ESP_LOGI(TAG, "Applying debounced Matter command: V%d", speed);
            hru_modbus_set_speed(speed);
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

static void hru_to_matter_task(void *arg)
{
    hru_state_t state = {};

    while (true) {
        if (hru_state_get_copy(&state)) {
            hru_speed_t vacation_speed = hru_state_model_vacation_speed(state.model);
            bool vacation_on = state.speed == vacation_speed;
            publish_vacation_on(vacation_on);
            publish_mode_select(vacation_on ? k_mode_select_vacation : k_mode_select_auto);
            publish_fan_percent(vacation_on ? 0 : hru_state_speed_to_matter_percent_for_model(state.model, state.speed));
        }

        vTaskDelay(pdMS_TO_TICKS(k_publish_period_ms));
    }
}

extern "C" void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    hru_state_init();
    hru_modbus_start();

    node::config_t node_config = {};
    snprintf(node_config.root_node.basic_information.node_label,
             sizeof(node_config.root_node.basic_information.node_label),
             "%s",
             k_node_label);
    snprintf(node_config.root_node.basic_information.unique_id,
             sizeof(node_config.root_node.basic_information.unique_id),
             "%s",
             k_unique_id);
    node_t *node = node::create(&node_config, app_attribute_update_cb, app_identification_cb);
    if (node == nullptr) {
        ESP_LOGE(TAG, "Failed to create Matter node");
        return;
    }

    cluster_t *basic_info_cluster = esp_matter::cluster::get(static_cast<uint16_t>(0), BasicInformation::Id);
    if (basic_info_cluster != nullptr) {
        cluster::basic_information::attribute::create_serial_number(
            basic_info_cluster,
            const_cast<char *>(k_serial_number),
            strlen(k_serial_number));
    } else {
        ESP_LOGW(TAG, "Basic Information cluster not found; serial number not added");
    }

    fan::config_t fan_config = {};
    fan_config.fan_control.fan_mode = 0;
    fan_config.fan_control.fan_mode_sequence = 2;
    fan_config.fan_control.percent_setting = nullable<uint8_t>(0);
    fan_config.fan_control.percent_current = 0;

    endpoint_t *endpoint = fan::create(node, &fan_config, ENDPOINT_FLAG_NONE, nullptr);
    if (endpoint == nullptr) {
        ESP_LOGE(TAG, "Failed to create Fan endpoint");
        return;
    }
    s_fan_endpoint_id = endpoint::get_id(endpoint);
    ESP_LOGI(TAG, "Matter Fan endpoint created: endpoint_id=%u", s_fan_endpoint_id);

    on_off_plug_in_unit::config_t vacation_config = {};
    vacation_config.on_off.on_off = false;
    endpoint_t *vacation_endpoint = on_off_plug_in_unit::create(node, &vacation_config, ENDPOINT_FLAG_NONE, nullptr);
    if (vacation_endpoint == nullptr) {
        ESP_LOGE(TAG, "Failed to create Vacation endpoint");
        return;
    }
    s_vacation_endpoint_id = endpoint::get_id(vacation_endpoint);
    ESP_LOGI(TAG, "Vacation Mode endpoint created: endpoint_id=%u", s_vacation_endpoint_id);

#if CONFIG_VORTICE_ENABLE_MODE_SELECT
    esp_matter::endpoint::mode_select::config_t mode_select_config = {};
    snprintf(mode_select_config.mode_select.description,
             sizeof(mode_select_config.mode_select.description),
             "Vortice Mode");
    mode_select_config.mode_select.current_mode = k_mode_select_auto;
    mode_select_config.mode_select.delegate = &s_mode_select_manager;
    endpoint_t *mode_select_endpoint = esp_matter::endpoint::mode_select::create(
        node, &mode_select_config, ENDPOINT_FLAG_NONE, nullptr);
    if (mode_select_endpoint == nullptr) {
        ESP_LOGE(TAG, "Failed to create Mode Select endpoint");
        return;
    }
    s_mode_select_endpoint_id = endpoint::get_id(mode_select_endpoint);
    ESP_LOGI(TAG, "Mode Select endpoint created: endpoint_id=%u", s_mode_select_endpoint_id);
#else
    ESP_LOGI(TAG, "Mode Select endpoint disabled for controller compatibility test");
#endif

#if CHIP_DEVICE_CONFIG_ENABLE_THREAD
    esp_openthread_platform_config_t openthread_config = {
        .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
        .port_config = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
    };
    set_openthread_platform_config(&openthread_config);
#endif

    err = esp_matter::start(app_event_cb);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start Matter: %d", err);
        return;
    }

    ESP_ERROR_CHECK(service_button_register());

    xTaskCreate(hru_to_matter_task, "hru_to_matter", 8192, nullptr, 4, nullptr);
    xTaskCreate(matter_to_hru_task, "matter_to_hru", 4096, nullptr, 4, nullptr);

}
