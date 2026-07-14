#ifndef HRU_MODBUS_H_
#define HRU_MODBUS_H_

#include <stdbool.h>

#include "hru_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void hru_modbus_start(void);
bool hru_modbus_set_speed(hru_speed_t speed);
bool hru_modbus_set_register(uint16_t address, int16_t value);

#ifdef __cplusplus
}
#endif

#endif
