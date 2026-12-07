idf_component_register(SRCS "keypad.cpp" "lcd2004.cpp" "tof_sensor_test.cpp" "vl53l0x.cpp" "main.c"
                            "stepper_direction_test_code.cpp"
                            "Stepper_switch.cpp"
                            "switch_test.cpp"
                            "motor_control.cpp"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio esp_driver_uart esp_driver_i2c esp_timer esp_adc)
