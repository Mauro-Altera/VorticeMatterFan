#include "hru_modbus.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hru_state.h"

static const char *TAG = "hru_modbus";

#define HRU_MODBUS_QUEUE_LEN 8
#define HRU_MODBUS_TASK_STACK_SIZE 4096
#define HRU_MODBUS_TASK_PRIORITY 5
#define HRU_MODBUS_POLL_MS 2000

static QueueHandle_t s_command_queue;
static StaticQueue_t s_command_queue_storage;
static uint8_t s_command_queue_buffer[HRU_MODBUS_QUEUE_LEN * sizeof(hru_command_t)];
static StaticTask_t s_task_storage;
static StackType_t s_task_stack[HRU_MODBUS_TASK_STACK_SIZE];

static void hru_modbus_apply_command(hru_state_t *state, const hru_command_t *command)
{
    switch (command->type)
    {
    case HRU_COMMAND_SET_SPEED:
        ESP_LOGI(TAG, "Mock write speed: V%d", command->data.speed);
        state->speed = command->data.speed;
        state->override_active = true;
        break;

    case HRU_COMMAND_SET_REGISTER:
        ESP_LOGI(TAG, "Mock write register %u = %d", command->data.reg.address, command->data.reg.value);
        if (command->data.reg.address == 16412)
        {
            state->v5h = command->data.reg.value;
        }
        break;

    default:
        break;
    }
}

static void hru_modbus_poll_mock(hru_state_t *state)
{
    state->online = true;
    state->model = HRU_MODEL_76;
    state->mode = HRU_MODE_RECOVERY;
    state->bypass_on = false;
    state->nofrost_on = false;
    state->postheater_on = false;

    state->temp_exh = 23;
    state->temp_ext = 35;
    state->temp_int = 24;
    state->temp_sup = 24;

    state->v1s = 20;
    state->v2s = 22;
    state->v3s = 24;
    state->v4s = 100;
    state->v5s = 100;
    state->v1h = 25;
    state->v2h = 46;
    state->v3h = 67;
    state->v4h = 93;
    if (state->v5h == 0)
    {
        state->v5h = 98;
    }
}

static void hru_modbus_task(void *arg)
{
    hru_state_t state = {0};
    hru_command_t command;

    (void)arg;

    state.speed = HRU_SPEED_2;
    state.v5h = 98;

    while (true)
    {
        while (xQueueReceive(s_command_queue, &command, 0) == pdTRUE)
        {
            hru_modbus_apply_command(&state, &command);
        }

        hru_modbus_poll_mock(&state);
        hru_state_update_from_modbus(&state);

        ESP_LOGI(TAG, "Mock poll: model=%d speed=%d temp_int=%d v5h=%u",
                 state.model, state.speed, state.temp_int, state.v5h);

        vTaskDelay(pdMS_TO_TICKS(HRU_MODBUS_POLL_MS));
    }
}

void hru_modbus_start(void)
{
    s_command_queue = xQueueCreateStatic(
        HRU_MODBUS_QUEUE_LEN,
        sizeof(hru_command_t),
        s_command_queue_buffer,
        &s_command_queue_storage);

    xTaskCreateStatic(
        hru_modbus_task,
        "hru_modbus",
        HRU_MODBUS_TASK_STACK_SIZE,
        NULL,
        HRU_MODBUS_TASK_PRIORITY,
        s_task_stack,
        &s_task_storage);
}

bool hru_modbus_set_speed(hru_speed_t speed)
{
    hru_command_t command = {
        .type = HRU_COMMAND_SET_SPEED,
        .data.speed = speed,
    };

    return (s_command_queue != NULL) && (xQueueSend(s_command_queue, &command, pdMS_TO_TICKS(50)) == pdTRUE);
}

bool hru_modbus_set_register(uint16_t address, int16_t value)
{
    hru_command_t command = {
        .type = HRU_COMMAND_SET_REGISTER,
        .data.reg = {
            .address = address,
            .value = value,
        },
    };

    return (s_command_queue != NULL) && (xQueueSend(s_command_queue, &command, pdMS_TO_TICKS(50)) == pdTRUE);
}
