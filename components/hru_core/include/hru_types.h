#ifndef HRU_TYPES_H_
#define HRU_TYPES_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum
{
    HRU_MODEL_UNKNOWN = 0,
    HRU_MODEL_75 = 75,
    HRU_MODEL_72 = 72,
    HRU_MODEL_73 = 73,
    HRU_MODEL_64 = 64,
    HRU_MODEL_65 = 65,
    HRU_MODEL_76 = 76,
    HRU_MODEL_77 = 77,
    HRU_MODEL_100 = 100,
    HRU_MODEL_101 = 101,
} hru_model_t;

typedef enum
{
    HRU_SPEED_ERROR = -1,
    HRU_SPEED_0 = 0,
    HRU_SPEED_1 = 1,
    HRU_SPEED_2 = 2,
    HRU_SPEED_3 = 3,
    HRU_SPEED_4 = 4,
    HRU_SPEED_5 = 5,
    HRU_SPEED_6 = 6,
} hru_speed_t;

typedef enum
{
    HRU_MODE_RECOVERY = 0,
    HRU_MODE_EXTRACTION,
    HRU_MODE_INPUT,
} hru_mode_t;

typedef struct
{
    uint16_t raw;
    bool hardware_generic;
    bool nofrost_failure;
    bool supply_temp;
    bool digital_input;
    bool filters_dirty;
} hru_alarm_state_t;

typedef struct
{
    hru_model_t model;
    hru_mode_t mode;
    hru_speed_t speed;

    bool online;
    bool bypass_on;
    bool nofrost_on;
    bool postheater_on;
    bool override_active;

    int16_t temp_exh;
    int16_t temp_ext;
    int16_t temp_int;
    int16_t temp_sup;

    uint16_t v1s;
    uint16_t v2s;
    uint16_t v3s;
    uint16_t v4s;
    uint16_t v5s;
    uint16_t v1h;
    uint16_t v2h;
    uint16_t v3h;
    uint16_t v4h;
    uint16_t v5h;

    hru_alarm_state_t alarms;
    uint64_t last_update_us;
} hru_state_t;

typedef enum
{
    HRU_COMMAND_SET_SPEED,
    HRU_COMMAND_SET_REGISTER,
} hru_command_type_t;

typedef struct
{
    hru_command_type_t type;
    union
    {
        hru_speed_t speed;
        struct
        {
            uint16_t address;
            int16_t value;
        } reg;
    } data;
} hru_command_t;

#ifdef __cplusplus
}
#endif

#endif
