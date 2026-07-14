idf_component_register(
    SRCS "app_main.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        esp_matter
        nvs_flash
        app_reset
        espressif__button
        hru_core
        hru_modbus
)
