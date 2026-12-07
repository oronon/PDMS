idf_component_register(SRCS "main.cpp" "machine.cpp" "menu.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES arm rollers dish_sensor keypad lcd2004 stepper esp_driver_gpio)
