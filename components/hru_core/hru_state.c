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

uint8_t hru_state_speed_to_matter_percent(hru_speed_t speed)
{
    switch (speed)
    {
    case HRU_SPEED_0:
        return 0;
    case HRU_SPEED_1:
        return 20;
    case HRU_SPEED_2:
        return 40;
    case HRU_SPEED_3:
        return 60;
    case HRU_SPEED_4:
        return 80;
    case HRU_SPEED_5:
    case HRU_SPEED_6:
        return 100;
    default:
        return 0;
    }
}

hru_speed_t hru_state_matter_percent_to_speed(uint8_t percent)
{
    if (percent == 0)
    {
        return HRU_SPEED_0;
    }
    if (percent <= 20)
    {
        return HRU_SPEED_1;
    }
    if (percent <= 40)
    {
        return HRU_SPEED_2;
    }
    if (percent <= 60)
    {
        return HRU_SPEED_3;
    }
    if (percent <= 80)
    {
        return HRU_SPEED_4;
    }
    return HRU_SPEED_5;
}
