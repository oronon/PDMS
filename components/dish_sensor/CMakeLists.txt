idf_component_register(SRCS "dish_sensor.cpp"
                       INCLUDE_DIRS "include"
                       REQUIRES esp_driver_gpio esp_driver_i2c vl53l0x)
