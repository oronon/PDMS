// Motors 1 and 2 - see rollers.h.

#include "rollers.h"

#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_rom_sys.h"

namespace {

// Speed: one step every 2 x the half period
constexpr uint32_t ROLL_HALF_PERIOD_US = 500;  // Roll Forth / Roll Back
constexpr uint32_t SPIN_HALF_PERIOD_US = 333;  // Spin (1.5x the roll speed)

// Time the drivers need after a DIR change before the next STEP
constexpr uint32_t DIR_SETUP_US = 50;

// Busy-wait stepping starves the idle task and trips the Task Watchdog, so
// yield once every this many steps.
constexpr uint32_t STEPS_PER_YIELD = 500;

// DIR levels for (motor 1, motor 2) in each mode
struct Directions {
    int dir1;
    int dir2;
};

Directions directionsFor(Rollers::Mode mode)
{
    switch (mode) {
    case Rollers::Mode::RollForth: return {1, 0};
    case Rollers::Mode::RollBack:  return {0, 1};
    case Rollers::Mode::Spin:      return {1, 1};
    }
    return {1, 1};
}

} // namespace

void Rollers::init()
{
    gpio_config_t out = {};
    out.pin_bit_mask = (1ULL << pins_.step) | (1ULL << pins_.dir1) | (1ULL << pins_.dir2);
    out.mode = GPIO_MODE_OUTPUT;
    ESP_ERROR_CHECK(gpio_config(&out));
    gpio_set_level(pins_.step, 0);
}

void Rollers::run(Mode mode, const std::atomic<bool> &stop,
                  const std::function<bool()> &until)
{
    const uint32_t halfPeriodUs =
        mode == Mode::Spin ? SPIN_HALF_PERIOD_US : ROLL_HALF_PERIOD_US;

    Directions d = directionsFor(mode);
    gpio_set_level(pins_.dir1, d.dir1);
    gpio_set_level(pins_.dir2, d.dir2);
    esp_rom_delay_us(DIR_SETUP_US);

    for (uint32_t i = 0; !stop && !(until && until()); ++i) {
        gpio_set_level(pins_.step, 1);
        esp_rom_delay_us(halfPeriodUs);
        gpio_set_level(pins_.step, 0);
        esp_rom_delay_us(halfPeriodUs);

        if ((i + 1) % STEPS_PER_YIELD == 0) {
            vTaskDelay(1);
        }
    }
}
