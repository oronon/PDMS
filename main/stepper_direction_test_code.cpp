// v2 motor direction test (ESP-IDF C++)
//
// Drives the stepper continuously in one direction: STEP on GPIO13, DIR on GPIO12.

#include "stepper_tests.h"

#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "STEPPER_DIR";

constexpr gpio_num_t STEP_PIN = GPIO_NUM_13;
constexpr gpio_num_t DIR_PIN  = GPIO_NUM_12;

// 1 = HIGH, 0 = LOW
constexpr uint32_t MOTOR_DIRECTION = 1;

// Pulse timing (suitable for 1/16 microstepping)
constexpr uint32_t STEP_HIGH_US = 1000;
constexpr uint32_t STEP_LOW_US  = 1000;
constexpr uint32_t STEP_GAP_US  = 50;

// Busy-wait delays starve the idle task and trip the Task Watchdog, so yield
// once every this many steps (~200 ms) rather than after every step.
constexpr uint32_t STEPS_PER_YIELD = 100;

void setup()
{
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << STEP_PIN) | (1ULL << DIR_PIN);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io_conf));

    gpio_set_level(STEP_PIN, 0);
    gpio_set_level(DIR_PIN, MOTOR_DIRECTION);
}

void step()
{
    gpio_set_level(STEP_PIN, 1);
    esp_rom_delay_us(STEP_HIGH_US);
    gpio_set_level(STEP_PIN, 0);
    esp_rom_delay_us(STEP_LOW_US);
    esp_rom_delay_us(STEP_GAP_US);
}

} // namespace

extern "C" void stepper_direction_test(void)
{
    ESP_LOGI(TAG, "Initializing stepper pins...");
    setup();
    ESP_LOGI(TAG, "Stepping continuously (direction=%u)", (unsigned)MOTOR_DIRECTION);

    uint32_t steps = 0;
    while (true) {
        step();
        if (++steps >= STEPS_PER_YIELD) {
            steps = 0;
            vTaskDelay(1);
        }
    }
}
