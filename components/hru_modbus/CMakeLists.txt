idf_component_register(
    SRCS "hru_modbus.c"
    INCLUDE_DIRS "include"
    REQUIRES hru_core freertos esp_timer driver
)
