// One stepper motor driver (STEP/DIR pins) with a home switch.
//
// Position is counted in steps away from the home switch: 0 at home and
// positive everywhere else. It is only meaningful once homed.
//
// Stepping is split into stepHigh() and stepLow() so that several motors can
// be pulsed at exactly the same moment (see the Arm component).

#pragma once

#include <atomic>
#include "driver/gpio.h"

class Stepper {
public:
    struct Config {
        gpio_num_t step;
        gpio_num_t dir;
        gpio_num_t homeSwitch;  // active-low, uses the internal pull-up
        int homeLevel;          // DIR level that moves towards the switch
    };

    explicit Stepper(const Config &cfg) : cfg_(cfg) {}

    void init();

    // Chooses which way the next steps go.
    void setDirection(bool towardsHome);
    bool towardsHome() const { return towardsHome_; }

    // One step = stepHigh(), wait, stepLow(), wait.
    void stepHigh();
    void stepLow();

    // True if the home switch is pressed and stays pressed for 15 ms
    // (filters out electrical noise). Returns at once if not pressed.
    bool atHome() const;

    // Marks the current position as home (position 0).
    void setHome();
    // Forgets home: position is unknown until homed again.
    void clearHome() { homed_ = false; }

    long position() const { return position_; }
    bool homed() const { return homed_; }

private:
    Config cfg_;
    bool towardsHome_ = false;
    // Read by the display task while the motion task moves the motor
    std::atomic<long> position_{0};
    std::atomic<bool> homed_{false};
};
