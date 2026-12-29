idf_component_register(
    SRCS
        "spin_coater.c"
        "motor_ctrl.c"
        "display.c"
        "knob.c"
        "dshot_esc_encoder.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp_driver_rmt
        esp_driver_mcpwm
        esp_driver_gpio
        esp_driver_pcnt
        esp_driver_i2c
        esp_lcd
        esp_timer
        nvs_flash
)
