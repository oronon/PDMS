// Stepper motor driver - see stepper.h.

#include "stepper.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_rom_sys.h"

namespace {

// Time the driver needs after a DIR change before the next STEP
constexpr uint32_t DIR_SETUP_US = 50;

// Home switch debounce: once it reads pressed, it must stay pressed for
// SWITCH_CONFIRM_US (checked every SWITCH_SAMPLE_US) to count.
constexpr uint32_t SWITCH_CONFIRM_US = 5000;  // 5 ms
constexpr uint32_t SWITCH_SAMPLE_US = 100;

} // namespace

void Stepper::init()
{
    gpio_config_t out = {};
    out.pin_bit_mask = (1ULL << cfg_.step) | (1ULL << cfg_.dir);
    out.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(cfg_.step, 0);

    gpio_config_t in = {};
    in.pin_bit_mask = 1ULL << cfg_.homeSwitch;
    in.mode = GPIO_MODE_INPUT;
    in.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&in));

    setDirection(false);
}

void Stepper::setDirection(bool towardsHome)
{
    towardsHome_ = towardsHome;
    gpio_set_level(cfg_.dir, towardsHome ? cfg_.homeLevel : !cfg_.homeLevel);
    esp_rom_delay_us(DIR_SETUP_US);
}

void Stepper::stepHigh()
{
    gpio_set_level(cfg_.step, 1);
    position_ += towardsHome_ ? -1 : 1;
}

void Stepper::stepLow()
{
    gpio_set_level(cfg_.step, 0);
}

bool Stepper::atHome() const
{
    if (gpio_get_level(cfg_.homeSwitch) != 0) {
        return false;  // normal case: no delay at all
    }
    for (uint32_t t = 0; t < SWITCH_CONFIRM_US; t += SWITCH_SAMPLE_US) {
        esp_rom_delay_us(SWITCH_SAMPLE_US);
        if (gpio_get_level(cfg_.homeSwitch) != 0) {
            // Noise. Yield so repeated false alarms can't trip the watchdog.
            vTaskDelay(1);
            return false;
        }
    }
    return true;
}

void Stepper::setHome()
{
    position_ = 0;
    homed_ = true;
}
