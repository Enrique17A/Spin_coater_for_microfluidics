idf_component_register(
    SRCS
        "Prueba_ctrl_caracterizado.c"
        "dshot_esc_encoder.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_driver_rmt
        esp_driver_mcpwm
        esp_driver_gpio
        esp_timer
)
