// 5-button analog keypad (resistor ladder on a single ADC pin), as found on
// LCD keypad boards. Each button pulls the line to a different voltage.

#pragma once

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"

enum class Button { None, Up, Back, Menu, Enter, Down };

class Keypad {
public:
    explicit Keypad(gpio_num_t pin) : pin_(pin) {}

    esp_err_t init();

    // Call every ~10 ms. Returns a button once, when it is pressed (after
    // debouncing); otherwise Button::None. Holding a button does not repeat.
    Button poll();

    // Raw 12-bit ADC reading (0-4095). Note: GPIO25 is on ADC2, which can't
    // be read while Wi-Fi is running (returns ESP_ERR_TIMEOUT).
    esp_err_t readRaw(int *raw);

    // Maps a raw reading to the button whose measured level (in keypad.cpp)
    // is closest. Button::None means no button is pressed.
    static Button classify(int raw);

    static const char *name(Button b);

private:
    gpio_num_t pin_;
    adc_oneshot_unit_handle_t adc_ = nullptr;
    adc_channel_t channel_ = ADC_CHANNEL_0;

    // Debounce state for poll()
    Button candidate_ = Button::None;
    Button current_ = Button::None;
    int stableCount_ = 0;
};
