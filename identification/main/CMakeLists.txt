idf_component_register(
    SRCS
        "Caracterizacion_2.c"
        "dshot_esc_encoder.c"
    INCLUDE_DIRS "."
    # ESP-IDF v6: el componente "driver" ya no incluye estos drivers; hay que pedirlos explícitamente
    PRIV_REQUIRES
        esp_driver_rmt
        esp_driver_mcpwm
        esp_driver_gpio
        esp_timer
)