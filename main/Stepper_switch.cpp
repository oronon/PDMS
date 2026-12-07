// Stepper switch test (ESP-IDF C++)
//
// Steps continuously. When the button (GPIO15, active-low, internal pull-up) is pressed, the
// direction is reversed for REVERSE_STEPS steps, then restored.
// STEP on GPIO13, DIR on GPIO12.

#include "stepper_tests.h"

#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "STEPPER_SWITCH";

constexpr gpio_num_t STEP_PIN   = GPIO_NUM_13;
constexpr gpio_num_t DIR_PIN    = GPIO_NUM_12;
constexpr gpio_num_t BUTTON_PIN = GPIO_NUM_15;

// Pulse timing (faster pulse rate for 1/16 microstepping)
constexpr uint32_t STEP_HALF_PERIOD_US = 175;
constexpr uint32_t LOOP_GAP_US         = 50;

constexpr uint32_t REVERSE_STEPS = 10000;
constexpr uint32_t DIR_SETTLE_MS = 20;

// Busy-wait delays starve the idle task and trip the Task Watchdog, so yield
// once every this many steps rather than after every step.
constexpr uint32_t STEPS_PER_YIELD = 500;

uint32_t motorDirection = 1;  // 1 = HIGH, 0 = LOW
uint32_t stepsSinceYield = 0;

void setup()
{
    gpio_config_t out_conf = {};
    out_conf.pin_bit_mask = (1ULL << STEP_PIN) | (1ULL << DIR_PIN);
    out_conf.mode = GPIO_MODE_OUTPUT;
    out_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    out_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&out_conf));

    // Button with internal pull-up: reads 0 when pressed
    gpio_config_t in_conf = {};
    in_conf.pin_bit_mask = (1ULL << BUTTON_PIN);
    in_conf.mode = GPIO_MODE_INPUT;
    in_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&in_conf));

    gpio_set_level(STEP_PIN, 0);
    gpio_set_level(DIR_PIN, motorDirection);
}

void step()
{
    gpio_set_level(STEP_PIN, 1);
    esp_rom_delay_us(STEP_HALF_PERIOD_US);
    gpio_set_level(STEP_PIN, 0);
    esp_rom_delay_us(STEP_HALF_PERIOD_US);

    if (++stepsSinceYield >= STEPS_PER_YIELD) {
        stepsSinceYield = 0;
        vTaskDelay(1);
    }
}

void toggleDirection()
{
    motorDirection = motorDirection ? 0 : 1;
    gpio_set_level(DIR_PIN, motorDirection);
    ESP_LOGI(TAG, "Direction: %u", (unsigned)motorDirection);
    vTaskDelay(pdMS_TO_TICKS(DIR_SETTLE_MS));
}

void loop()
{
    if (gpio_get_level(BUTTON_PIN) == 0) {
        toggleDirection();
        for (uint32_t count = 0; count < REVERSE_STEPS; ++count) {
            step();
        }
        toggleDirection();
    } else {
        step();
    }
    esp_rom_delay_us(LOOP_GAP_US);
}

} // namespace

extern "C" void stepper_switch_test(void)
{
    ESP_LOGI(TAG, "Initializing stepper and button pins...");
    setup();
    ESP_LOGI(TAG, "Running; press button on GPIO%d to reverse", (int)BUTTON_PIN);

    while (true) {
        loop();
    }
}
