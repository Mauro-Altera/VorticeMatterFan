#include "hru_state.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static hru_state_t s_hru_state;
static SemaphoreHandle_t s_hru_state_mutex;
static StaticSemaphore_t s_hru_state_mutex_storage;

void hru_state_init(void)
{
    s_hru_state_mutex = xSemaphoreCreateMutexStatic(&s_hru_state_mutex_storage);
    memset(&s_hru_state, 0, sizeof(s_hru_state));

    s_hru_state.model = HRU_MODEL_UNKNOWN;
    s_hru_state.mode = HRU_MODE_RECOVERY;
    s_hru_state.speed = HRU_SPEED_0;
    s_hru_state.online = false;
    s_hru_state.last_update_us = esp_timer_get_time();
}

bool hru_state_get_copy(hru_state_t *copy)
{
    if ((copy == NULL) || (s_hru_state_mutex == NULL))
    {
        return false;
    }

    if (xSemaphoreTake(s_hru_state_mutex, pdMS_TO_TICKS(50)) != pdTRUE)
    {
        return false;
    }

    memcpy(copy, &s_hru_state, sizeof(s_hru_state));
    xSemaphoreGive(s_hru_state_mutex);
    return true;
}

void hru_state_update_from_modbus(const hru_state_t *state)
{
    if ((state == NULL) || (s_hru_state_mutex == NULL))
    {
        return;
    }

    if (xSemaphoreTake(s_hru_state_mutex, pdMS_TO_TICKS(50)) != pdTRUE)
    {
        return;
    }

    memcpy(&s_hru_state, state, sizeof(s_hru_state));
    s_hru_state.last_update_us = esp_timer_get_time();
    xSemaphoreGive(s_hru_state_mutex);
}

uint8_t hru_state_model_normal_max_speed(hru_model_t model)
{
    switch (model)
    {
    case HRU_MODEL_75:
    case HRU_MODEL_64:
        return 3;

    case HRU_MODEL_72:
    case HRU_MODEL_73:
    case HRU_MODEL_65:
    case HRU_MODEL_100:
    case HRU_MODEL_101:
        return 4;

    case HRU_MODEL_76:
    case HRU_MODEL_77:
        return 5;

    case HRU_MODEL_UNKNOWN:
    default:
        return 4;
    }
}

hru_speed_t hru_state_model_vacation_speed(hru_model_t model)
{
    switch (model)
    {
    case HRU_MODEL_75:
    case HRU_MODEL_64:
        return HRU_SPEED_4;

    case HRU_MODEL_72:
    case HRU_MODEL_73:
    case HRU_MODEL_65:
    case HRU_MODEL_100:
    case HRU_MODEL_101:
    case HRU_MODEL_UNKNOWN:
        return HRU_SPEED_5;

    case HRU_MODEL_76:
    case HRU_MODEL_77:
    default:
        return HRU_SPEED_6;
    }
}

uint8_t hru_state_speed_to_matter_percent_for_model(hru_model_t model, hru_speed_t speed)
{
    if (speed <= HRU_SPEED_0)
    {
        return 0;
    }

    uint8_t normal_max_speed = hru_state_model_normal_max_speed(model);
    uint8_t step_count = (uint8_t)(normal_max_speed + 1U);

    if (speed == hru_state_model_vacation_speed(model))
    {
        return (uint8_t)(100U / step_count);
    }

    if (speed >= (hru_speed_t)normal_max_speed)
    {
        return 100;
    }

    return (uint8_t)((((uint16_t)speed + 1U) * 100U) / step_count);
}

hru_speed_t hru_state_matter_percent_to_speed_for_model(hru_model_t model, uint8_t percent)
{
    if (percent == 0)
    {
        return HRU_SPEED_0;
    }

    if (percent > 100)
    {
        percent = 100;
    }

    uint8_t normal_max_speed = hru_state_model_normal_max_speed(model);
    uint8_t step_count = (uint8_t)(normal_max_speed + 1U);
    uint8_t step = (uint8_t)(((uint16_t)percent * step_count + 99U) / 100U);
    if (step <= 1U)
    {
        return hru_state_model_vacation_speed(model);
    }

    uint8_t speed = (uint8_t)(step - 1U);
    if (speed > normal_max_speed)
    {
        speed = normal_max_speed;
    }

    return (hru_speed_t)speed;
}

uint8_t hru_state_speed_to_matter_percent(hru_speed_t speed)
{
    return hru_state_speed_to_matter_percent_for_model(HRU_MODEL_UNKNOWN, speed);
}

hru_speed_t hru_state_matter_percent_to_speed(uint8_t percent)
{
    return hru_state_matter_percent_to_speed_for_model(HRU_MODEL_UNKNOWN, percent);
}
