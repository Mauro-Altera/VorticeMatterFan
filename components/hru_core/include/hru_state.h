#ifndef HRU_STATE_H_
#define HRU_STATE_H_

#include "hru_types.h"

#ifdef __cplusplus
extern "C" {
#endif

void hru_state_init(void);
bool hru_state_get_copy(hru_state_t *copy);
void hru_state_update_from_modbus(const hru_state_t *state);

uint8_t hru_state_model_normal_max_speed(hru_model_t model);
hru_speed_t hru_state_model_vacation_speed(hru_model_t model);
uint8_t hru_state_speed_to_matter_percent_for_model(hru_model_t model, hru_speed_t speed);
hru_speed_t hru_state_matter_percent_to_speed_for_model(hru_model_t model, uint8_t percent);

uint8_t hru_state_speed_to_matter_percent(hru_speed_t speed);
hru_speed_t hru_state_matter_percent_to_speed(uint8_t percent);

#ifdef __cplusplus
}
#endif

#endif
