// Every GPIO used by the Petri-Dish System, in one place.

#pragma once

#include "driver/gpio.h"
#include "lcd2004.h"
#include "rollers.h"
#include "stepper.h"

namespace pins {

// Motors 1 & 2 (rollers): both STEP inputs are tied to one pin
constexpr Rollers::Pins ROLLERS = {
    .step = GPIO_NUM_33,
    .dir1 = GPIO_NUM_32,
    .dir2 = GPIO_NUM_17,
};

// Motor 3: homes in the LOW direction
constexpr Stepper::Config MOTOR3 = {
    .step = GPIO_NUM_13,
    .dir = GPIO_NUM_12,
    .homeSwitch = GPIO_NUM_16,
    .homeLevel = 0,
};

// Motor 4: homes in the HIGH direction
constexpr Stepper::Config MOTOR4 = {
    .step = GPIO_NUM_14,
    .dir = GPIO_NUM_27,
    .homeSwitch = GPIO_NUM_15,
    .homeLevel = 1,
};

// LCD2004 (4-bit mode, RW tied to GND)
constexpr Lcd2004::Pins LCD = {
    .rs = GPIO_NUM_19,
    .en = GPIO_NUM_23,
    .d4 = GPIO_NUM_18,
    .d5 = GPIO_NUM_5,
    .d6 = GPIO_NUM_26,
    .d7 = GPIO_NUM_4,
};

// 5-button keypad: analog line, via voltage divider (ADC2: no Wi-Fi)
constexpr gpio_num_t KEYPAD = GPIO_NUM_25;

// VL53L0X laser range sensor (I2C)
constexpr gpio_num_t I2C_SDA = GPIO_NUM_21;
constexpr gpio_num_t I2C_SCL = GPIO_NUM_22;

} // namespace pins
