idf_component_register(SRCS "mcpwm_bdc_control_example_main.c" "motor.c" "encoder.c" "mpu6050.c" "balance.c" "console_tune.c"
                            "cmd_core.c" "telemetry.c" "ble_link.c" "camera.c"
                       PRIV_REQUIRES "esp_driver_mcpwm" "esp_driver_gpio" "esp_driver_pcnt" "esp_driver_i2c" "esp_timer" "console"
                            "bt" "nvs_flash"
                       INCLUDE_DIRS ".")
