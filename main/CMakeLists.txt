idf_component_register(SRCS "main.c"
                            "stepper_direction_test_code.cpp"
                            "Stepper_switch.cpp"
                            "switch_test.cpp"
                            "motor_control.cpp"
                    INCLUDE_DIRS "."
                    PRIV_REQUIRES esp_driver_gpio esp_driver_uart)
