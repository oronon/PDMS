// Motors 1 and 2: the rollers.
//
// Both drivers share one STEP pin, so the two motors always move at the
// same time; only their directions differ.

#pragma once

#include <atomic>
#include <functional>
#include "driver/gpio.h"

class Rollers {
public:
    struct Pins {
        gpio_num_t step;  // shared by both motors
        gpio_num_t dir1;
        gpio_num_t dir2;
    };

    enum class Mode {
        RollForth,  // opposite directions, one way
        RollBack,   // opposite directions, the other way
        Spin,       // both the same direction
    };

    explicit Rollers(const Pins &pins) : pins_(pins) {}

    void init();

    // Rolls in `mode` until `stop` becomes true or, if given, `until()`
    // returns true (checked every step).
    void run(Mode mode, const std::atomic<bool> &stop,
             const std::function<bool()> &until = nullptr);

private:
    Pins pins_;
};
