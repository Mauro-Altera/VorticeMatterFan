#include "hru_modbus.h"

#include <string.h>

#include "driver/uart.h"
#include "esp_err.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "hru_state.h"
#include "sdkconfig.h"

#ifndef CONFIG_HRU_MODBUS_REAL_BACKEND
#define CONFIG_HRU_MODBUS_REAL_BACKEND 1
#endif
#ifndef CONFIG_HRU_MODBUS_MOCK_FALLBACK
#define CONFIG_HRU_MODBUS_MOCK_FALLBACK 1
#endif
#ifndef CONFIG_HRU_MODBUS_UART_PORT_NUM
#define CONFIG_HRU_MODBUS_UART_PORT_NUM 2
#endif
#ifndef CONFIG_HRU_MODBUS_UART_TX_GPIO
#define CONFIG_HRU_MODBUS_UART_TX_GPIO 16
#endif
#ifndef CONFIG_HRU_MODBUS_UART_RX_GPIO
#define CONFIG_HRU_MODBUS_UART_RX_GPIO 17
#endif
#ifndef CONFIG_HRU_MODBUS_UART_TXEN_GPIO
#define CONFIG_HRU_MODBUS_UART_TXEN_GPIO 23
#endif
#ifndef CONFIG_HRU_MODBUS_BAUD_RATE
#define CONFIG_HRU_MODBUS_BAUD_RATE 19200
#endif
#ifndef CONFIG_HRU_MODBUS_POLL_MS
#define CONFIG_HRU_MODBUS_POLL_MS 2000
#endif

static const char *TAG = "hru_modbus";

#define HRU_MODBUS_QUEUE_LEN 8
#define HRU_MODBUS_TASK_STACK_SIZE 4096
#define HRU_MODBUS_TASK_PRIORITY 5
#define HRU_MODBUS_POLL_MS CONFIG_HRU_MODBUS_POLL_MS

#define HRU_MODBUS_ADDRESS 1
#define HRU_MODBUS_BUF_SIZE 256
#define HRU_MODBUS_RESPONSE_TIMEOUT_MS 500

#define HRU_MODBUS_FUNC_READ_HOLDING_REGS 0x03
#define HRU_MODBUS_FUNC_PRESET_MULTIPLE_REGS 0x10
#define HRU_MODBUS_FUNC_READ_SLAVE_ID 0x11

#define HRU_ONOFF_ADDR 16399
#define HRU_SPEED_ADDR 16400
#define HRU_SETTINGS1_ADDR 16401
#define HRU_EXH_AIR_TEMP_ADDR 8976
#define HRU_BYPASS_ADDR 8981

static QueueHandle_t s_command_queue;
static StaticQueue_t s_command_queue_storage;
static uint8_t s_command_queue_buffer[HRU_MODBUS_QUEUE_LEN * sizeof(hru_command_t)];
static StaticTask_t s_task_storage;
static StackType_t s_task_stack[HRU_MODBUS_TASK_STACK_SIZE];
static bool s_real_backend_available;

static uint8_t hru_modbus_lrc(const uint8_t *data, size_t len)
{
    uint8_t lrc = 0;

    while (len-- > 0)
    {
        lrc = (uint8_t)(lrc + *data++);
    }

    return (uint8_t)(-((int8_t)lrc));
}

static char hru_modbus_to_hex(uint8_t value)
{
    value &= 0x0f;
    return (value < 10) ? (char)('0' + value) : (char)('A' + value - 10);
}

static int hru_modbus_from_hex(char value)
{
    if (value >= '0' && value <= '9')
    {
        return value - '0';
    }
    if (value >= 'A' && value <= 'F')
    {
        return value - 'A' + 10;
    }
    if (value >= 'a' && value <= 'f')
    {
        return value - 'a' + 10;
    }
    return -1;
}

static size_t hru_modbus_build_ascii(const uint8_t *binary, size_t binary_len, char *ascii, size_t ascii_size)
{
    size_t pos = 0;

    if (ascii_size < (binary_len * 2U) + 3U)
    {
        return 0;
    }

    ascii[pos++] = ':';
    for (size_t i = 0; i < binary_len; ++i)
    {
        ascii[pos++] = hru_modbus_to_hex(binary[i] >> 4);
        ascii[pos++] = hru_modbus_to_hex(binary[i]);
    }
    ascii[pos++] = '\r';
    ascii[pos++] = '\n';

    return pos;
}

static bool hru_modbus_parse_ascii(const char *ascii, size_t ascii_len, uint8_t *binary, size_t binary_size, size_t *binary_len)
{
    size_t start = 0;
    size_t end = ascii_len;
    size_t pos = 0;

    while (start < ascii_len && ascii[start] != ':')
    {
        ++start;
    }
    if (start == ascii_len)
    {
        return false;
    }
    ++start;

    while (end > start && (ascii[end - 1] == '\r' || ascii[end - 1] == '\n' || ascii[end - 1] == '\0'))
    {
        --end;
    }
    if (((end - start) % 2U) != 0U)
    {
        return false;
    }

    for (size_t i = start; i < end; i += 2)
    {
        int hi = hru_modbus_from_hex(ascii[i]);
        int lo = hru_modbus_from_hex(ascii[i + 1]);
        if (hi < 0 || lo < 0 || pos >= binary_size)
        {
            return false;
        }
        binary[pos++] = (uint8_t)((hi << 4) | lo);
    }

    if (pos < 3)
    {
        return false;
    }

    uint8_t sum = 0;
    for (size_t i = 0; i < pos; ++i)
    {
        sum = (uint8_t)(sum + binary[i]);
    }
    if (sum != 0)
    {
        ESP_LOGW(TAG, "Modbus ASCII LRC mismatch");
        return false;
    }

    *binary_len = pos;
    return true;
}

static esp_err_t hru_modbus_send_request(const uint8_t *request, size_t request_len,
                                         uint8_t *response, size_t response_size, size_t *response_len)
{
    char tx_ascii[HRU_MODBUS_BUF_SIZE];
    char rx_ascii[HRU_MODBUS_BUF_SIZE];
    size_t tx_len = hru_modbus_build_ascii(request, request_len, tx_ascii, sizeof(tx_ascii));

    if (tx_len == 0)
    {
        return ESP_ERR_INVALID_SIZE;
    }

    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_flush_input(CONFIG_HRU_MODBUS_UART_PORT_NUM));

    ESP_LOGD(TAG, "TX %.*s", (int)tx_len, tx_ascii);
    int written = uart_write_bytes(CONFIG_HRU_MODBUS_UART_PORT_NUM, tx_ascii, tx_len);
    if (written != (int)tx_len)
    {
        return ESP_FAIL;
    }
    ESP_ERROR_CHECK_WITHOUT_ABORT(uart_wait_tx_done(CONFIG_HRU_MODBUS_UART_PORT_NUM, pdMS_TO_TICKS(100)));

    int read = uart_read_bytes(CONFIG_HRU_MODBUS_UART_PORT_NUM, rx_ascii, sizeof(rx_ascii) - 1,
                               pdMS_TO_TICKS(HRU_MODBUS_RESPONSE_TIMEOUT_MS));
    if (read <= 0)
    {
        return ESP_ERR_TIMEOUT;
    }
    rx_ascii[read] = '\0';
    ESP_LOGD(TAG, "RX %s", rx_ascii);

    if (!hru_modbus_parse_ascii(rx_ascii, (size_t)read, response, response_size, response_len))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (*response_len >= 3 && (response[1] & 0x80U) != 0U)
    {
        ESP_LOGW(TAG, "Modbus exception func=0x%02x code=0x%02x", response[1], response[2]);
        return ESP_FAIL;
    }

    return ESP_OK;
}

static esp_err_t hru_modbus_read_holding(uint16_t address, uint16_t count, uint16_t *values)
{
    uint8_t request[7];
    uint8_t response[HRU_MODBUS_BUF_SIZE];
    size_t response_len = 0;

    request[0] = HRU_MODBUS_ADDRESS;
    request[1] = HRU_MODBUS_FUNC_READ_HOLDING_REGS;
    request[2] = (uint8_t)(address >> 8);
    request[3] = (uint8_t)address;
    request[4] = (uint8_t)(count >> 8);
    request[5] = (uint8_t)count;
    request[6] = hru_modbus_lrc(request, 6);

    esp_err_t err = hru_modbus_send_request(request, sizeof(request), response, sizeof(response), &response_len);
    if (err != ESP_OK)
    {
        return err;
    }

    if (response_len < (size_t)(4 + (count * 2)) || response[0] != HRU_MODBUS_ADDRESS ||
        response[1] != HRU_MODBUS_FUNC_READ_HOLDING_REGS || response[2] != (uint8_t)(count * 2))
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    for (uint16_t i = 0; i < count; ++i)
    {
        values[i] = ((uint16_t)response[3 + (i * 2)] << 8) | response[4 + (i * 2)];
    }

    return ESP_OK;
}

static esp_err_t hru_modbus_write_register(uint16_t address, uint16_t value)
{
    uint8_t request[10];
    uint8_t response[HRU_MODBUS_BUF_SIZE];
    size_t response_len = 0;

    request[0] = HRU_MODBUS_ADDRESS;
    request[1] = HRU_MODBUS_FUNC_PRESET_MULTIPLE_REGS;
    request[2] = (uint8_t)(address >> 8);
    request[3] = (uint8_t)address;
    request[4] = 0;
    request[5] = 1;
    request[6] = 2;
    request[7] = (uint8_t)(value >> 8);
    request[8] = (uint8_t)value;
    request[9] = hru_modbus_lrc(request, 9);

    esp_err_t err = hru_modbus_send_request(request, sizeof(request), response, sizeof(response), &response_len);
    if (err != ESP_OK)
    {
        return err;
    }

    if (response_len < 7 || response[0] != HRU_MODBUS_ADDRESS ||
        response[1] != HRU_MODBUS_FUNC_PRESET_MULTIPLE_REGS ||
        response[2] != request[2] || response[3] != request[3])
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    return ESP_OK;
}

static bool hru_modbus_model_from_raw(uint8_t raw_model, hru_model_t *model)
{
    switch (raw_model)
    {
    case HRU_MODEL_75:
    case HRU_MODEL_72:
    case HRU_MODEL_73:
    case HRU_MODEL_64:
    case HRU_MODEL_65:
    case HRU_MODEL_76:
    case HRU_MODEL_77:
    case HRU_MODEL_100:
    case HRU_MODEL_101:
        *model = (hru_model_t)raw_model;
        return true;

    default:
        *model = HRU_MODEL_UNKNOWN;
        return false;
    }
}

static esp_err_t hru_modbus_read_model(hru_model_t *model)
{
    uint8_t request[3];
    uint8_t response[HRU_MODBUS_BUF_SIZE];
    size_t response_len = 0;

    request[0] = HRU_MODBUS_ADDRESS;
    request[1] = HRU_MODBUS_FUNC_READ_SLAVE_ID;
    request[2] = hru_modbus_lrc(request, 2);

    esp_err_t err = hru_modbus_send_request(request, sizeof(request), response, sizeof(response), &response_len);
    if (err != ESP_OK)
    {
        return err;
    }

    if (response_len < 5 || response[0] != HRU_MODBUS_ADDRESS ||
        response[1] != HRU_MODBUS_FUNC_READ_SLAVE_ID || response[2] < 1)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (!hru_modbus_model_from_raw(response[3], model))
    {
        ESP_LOGW(TAG, "Unsupported HRU model code 0x%02x", response[3]);
        return ESP_ERR_NOT_SUPPORTED;
    }

    return ESP_OK;
}

static hru_speed_t hru_modbus_speed_from_register(uint16_t value)
{
    uint8_t low = (uint8_t)value;

    if (low >= '0' && low <= '6')
    {
        return (hru_speed_t)(low - '0');
    }
    if (value <= HRU_SPEED_6)
    {
        return (hru_speed_t)value;
    }
    return HRU_SPEED_ERROR;
}

static uint16_t hru_modbus_speed_to_register(hru_speed_t speed)
{
    if (speed < HRU_SPEED_0 || speed > HRU_SPEED_6)
    {
        speed = HRU_SPEED_0;
    }

    /* The legacy stack reads speed as ASCII but writes speed - '0'. */
    return (uint16_t)speed;
}

static int16_t hru_modbus_signed_register(uint16_t value)
{
    return (int16_t)value;
}

static esp_err_t hru_modbus_init_real(void)
{
    uart_config_t uart_config = {
        .baud_rate = CONFIG_HRU_MODBUS_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_APB,
    };

    esp_err_t err = uart_driver_install(CONFIG_HRU_MODBUS_UART_PORT_NUM, HRU_MODBUS_BUF_SIZE, 0, 0, NULL, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
    {
        return err;
    }

    ESP_RETURN_ON_ERROR(uart_param_config(CONFIG_HRU_MODBUS_UART_PORT_NUM, &uart_config), TAG, "uart_param_config failed");
    ESP_RETURN_ON_ERROR(uart_set_pin(CONFIG_HRU_MODBUS_UART_PORT_NUM,
                                     CONFIG_HRU_MODBUS_UART_TX_GPIO,
                                     CONFIG_HRU_MODBUS_UART_RX_GPIO,
                                     CONFIG_HRU_MODBUS_UART_TXEN_GPIO,
                                     UART_PIN_NO_CHANGE),
                        TAG, "uart_set_pin failed");
    ESP_RETURN_ON_ERROR(uart_set_mode(CONFIG_HRU_MODBUS_UART_PORT_NUM, UART_MODE_RS485_HALF_DUPLEX), TAG,
                        "uart_set_mode failed");

    ESP_LOGI(TAG, "Real Modbus ASCII backend on UART%d tx=%d rx=%d txen=%d baud=%d",
             CONFIG_HRU_MODBUS_UART_PORT_NUM, CONFIG_HRU_MODBUS_UART_TX_GPIO,
             CONFIG_HRU_MODBUS_UART_RX_GPIO, CONFIG_HRU_MODBUS_UART_TXEN_GPIO,
             CONFIG_HRU_MODBUS_BAUD_RATE);
    return ESP_OK;
}

static bool hru_modbus_poll_real(hru_state_t *state)
{
    uint16_t first_regs[13] = {0};
    esp_err_t err = hru_modbus_read_holding(HRU_ONOFF_ADDR, 13, first_regs);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Read status failed: %s", esp_err_to_name(err));
        state->online = false;
        return false;
    }

    state->online = true;
    if (state->model == HRU_MODEL_UNKNOWN)
    {
        hru_model_t detected_model = HRU_MODEL_UNKNOWN;
        esp_err_t model_err = hru_modbus_read_model(&detected_model);
        if (model_err == ESP_OK)
        {
            state->model = detected_model;
            ESP_LOGI(TAG, "Detected HRU model=%d normal_max_speed=V%d",
                     state->model, hru_state_model_normal_max_speed(state->model));
        }
        else
        {
            ESP_LOGW(TAG, "Read model failed: %s", esp_err_to_name(model_err));
        }
    }
    state->speed = hru_modbus_speed_from_register(first_regs[1]);
    state->mode = HRU_MODE_RECOVERY;

    uint16_t temp_regs[4] = {0};
    err = hru_modbus_read_holding(HRU_EXH_AIR_TEMP_ADDR, 4, temp_regs);
    if (err == ESP_OK)
    {
        state->temp_exh = hru_modbus_signed_register(temp_regs[0]);
        state->temp_ext = hru_modbus_signed_register(temp_regs[1]);
        state->temp_int = hru_modbus_signed_register(temp_regs[2]);
        state->temp_sup = hru_modbus_signed_register(temp_regs[3]);
    }
    else
    {
        ESP_LOGW(TAG, "Read temperatures failed: %s", esp_err_to_name(err));
    }

    uint16_t status2_regs[4] = {0};
    err = hru_modbus_read_holding(HRU_BYPASS_ADDR, 4, status2_regs);
    if (err == ESP_OK)
    {
        state->bypass_on = (status2_regs[0] & 0xff) == '1' || status2_regs[0] == 1;
        state->nofrost_on = (status2_regs[1] & 0xff) == '1' || status2_regs[1] == 1;
        state->postheater_on = (status2_regs[2] & 0xff) == '1' || status2_regs[2] == 1;
        state->alarms.raw = status2_regs[3];
    }
    else
    {
        ESP_LOGW(TAG, "Read status2 failed: %s", esp_err_to_name(err));
    }

    uint16_t settings1_regs[15] = {0};
    err = hru_modbus_read_holding(HRU_SETTINGS1_ADDR, 15, settings1_regs);
    if (err == ESP_OK)
    {
        state->v1s = settings1_regs[2];
        state->v2s = settings1_regs[3];
        state->v3s = settings1_regs[4];
        state->v4s = settings1_regs[5];
        state->v1h = settings1_regs[6];
        state->v2h = settings1_regs[7];
        state->v3h = settings1_regs[8];
        state->v4h = settings1_regs[9];
        state->v5s = settings1_regs[10];
        state->v5h = settings1_regs[11];
    }
    else
    {
        ESP_LOGW(TAG, "Read settings failed: %s", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "Real poll: model=%d speed=%d temp_int=%d bypass=%d v5h=%u",
             state->model, state->speed, state->temp_int, state->bypass_on, state->v5h);
    return true;
}

static void hru_modbus_poll_mock(hru_state_t *state)
{
    state->online = true;
    state->model = HRU_MODEL_100;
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

static void hru_modbus_apply_command(hru_state_t *state, const hru_command_t *command)
{
    switch (command->type)
    {
    case HRU_COMMAND_SET_SPEED:
        if (s_real_backend_available)
        {
            esp_err_t err = hru_modbus_write_register(HRU_SPEED_ADDR, hru_modbus_speed_to_register(command->data.speed));
            if (err != ESP_OK)
            {
                ESP_LOGW(TAG, "Real write speed V%d failed: %s", command->data.speed, esp_err_to_name(err));
                break;
            }
            ESP_LOGI(TAG, "Real write speed: V%d", command->data.speed);
        }
        else
        {
            ESP_LOGI(TAG, "Mock write speed: V%d", command->data.speed);
        }
        state->speed = command->data.speed;
        state->override_active = true;
        break;

    case HRU_COMMAND_SET_REGISTER:
        if (s_real_backend_available)
        {
            esp_err_t err = hru_modbus_write_register(command->data.reg.address, (uint16_t)command->data.reg.value);
            if (err != ESP_OK)
            {
                ESP_LOGW(TAG, "Real write register %u failed: %s", command->data.reg.address, esp_err_to_name(err));
                break;
            }
            ESP_LOGI(TAG, "Real write register %u = %d", command->data.reg.address, command->data.reg.value);
        }
        else
        {
            ESP_LOGI(TAG, "Mock write register %u = %d", command->data.reg.address, command->data.reg.value);
        }
        if (command->data.reg.address == 16412)
        {
            state->v5h = command->data.reg.value;
        }
        break;

    default:
        break;
    }
}

static void hru_modbus_task(void *arg)
{
    hru_state_t state = {0};
    hru_command_t command;

    (void)arg;

    state.speed = HRU_SPEED_2;
    state.v5h = 98;

#if CONFIG_HRU_MODBUS_REAL_BACKEND
    esp_err_t init_err = hru_modbus_init_real();
    if (init_err == ESP_OK)
    {
        s_real_backend_available = true;
    }
    else
    {
        ESP_LOGW(TAG, "Real Modbus backend disabled: %s", esp_err_to_name(init_err));
#if !CONFIG_HRU_MODBUS_MOCK_FALLBACK
        state.online = false;
#endif
    }
#else
    ESP_LOGI(TAG, "Mock Modbus backend selected");
#endif

    while (true)
    {
        while (xQueueReceive(s_command_queue, &command, 0) == pdTRUE)
        {
            hru_modbus_apply_command(&state, &command);
        }

        if (s_real_backend_available)
        {
            bool ok = hru_modbus_poll_real(&state);
#if CONFIG_HRU_MODBUS_MOCK_FALLBACK
            if (!ok)
            {
                ESP_LOGW(TAG, "Using mock state for this poll because real Modbus did not respond");
                hru_modbus_poll_mock(&state);
            }
#endif
        }
        else
        {
            hru_modbus_poll_mock(&state);
            ESP_LOGI(TAG, "Mock poll: model=%d speed=%d temp_int=%d v5h=%u",
                     state.model, state.speed, state.temp_int, state.v5h);
        }

        hru_state_update_from_modbus(&state);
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
