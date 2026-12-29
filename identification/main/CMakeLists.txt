idf_component_register(
    SRCS
        "Caracterizacion_2.c"
        "dshot_esc_encoder.c"
    INCLUDE_DIRS "."
    # ESP-IDF v6: the "driver" component no longer includes these drivers; they must be requested explicitly
    PRIV_REQUIRES
        esp_driver_rmt
        esp_driver_mcpwm
        esp_driver_gpio
        esp_timer
)