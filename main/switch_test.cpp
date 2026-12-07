// Switch test (ESP-IDF C++)
//
// Polls the button on GPIO15 (internal pull-up, active-low) and prints to the
// terminal whenever the switch is activated or released. Motor pins untouched.

#include "stepper_tests.h"

#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "SWITCH_TEST";

constexpr gpio_num_t BUTTON_PIN = GPIO_NUM_15;

constexpr uint32_t POLL_INTERVAL_MS = 10;
// The level must stay unchanged for this long before it is accepted (debounce)
constexpr uint32_t DEBOUNCE_MS = 30;

void setup()
{
    gpio_config_t in_conf = {};
    in_conf.pin_bit_mask = (1ULL << BUTTON_PIN);
    in_conf.mode = GPIO_MODE_INPUT;
    in_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&in_conf));
}

} // namespace

extern "C" void switch_test(void)
{
    setup();

    int stableLevel = gpio_get_level(BUTTON_PIN);
    int lastRawLevel = stableLevel;
    uint32_t unchangedMs = 0;
    uint32_t pressCount = 0;

    ESP_LOGI(TAG, "Monitoring switch on GPIO%d (currently %s)",
             (int)BUTTON_PIN, stableLevel == 0 ? "ACTIVATED" : "released");

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(POLL_INTERVAL_MS));

        int raw = gpio_get_level(BUTTON_PIN);
        if (raw != lastRawLevel) {
            lastRawLevel = raw;
            unchangedMs = 0;
            continue;
        }

        unchangedMs += POLL_INTERVAL_MS;
        if (unchangedMs < DEBOUNCE_MS || raw == stableLevel) {
            continue;
        }

        stableLevel = raw;
        if (stableLevel == 0) {
            ++pressCount;
            ESP_LOGI(TAG, "Switch ACTIVATED (press #%u)", (unsigned)pressCount);
        } else {
            ESP_LOGI(TAG, "Switch released");
        }
    }
}
