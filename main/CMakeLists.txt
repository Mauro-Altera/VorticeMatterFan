idf_component_register(
    SRCS "app_main.cpp"
    INCLUDE_DIRS "."
    REQUIRES
        esp_matter
        nvs_flash
        hru_core
        hru_modbus
)
