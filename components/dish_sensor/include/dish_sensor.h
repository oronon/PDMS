// Detects a Petri dish with the VL53L0X laser range sensor: a dish is
// present when something is within `detectMm` of the sensor.

#pragma once

#include <atomic>
#include <cstdint>
#include <optional>
#include "driver/gpio.h"
#include "vl53l0x.h"

class DishSensor {
public:
    enum class State {
        Starting,  // no confirmed reading yet
        Present,
        Absent,
        Fault,     // sensor didn't start; see the terminal log
    };

    struct Config {
        gpio_num_t sda;
        gpio_num_t scl;
        uint16_t detectMm;
    };

    explicit DishSensor(const Config &cfg) : cfg_(cfg) {}

    // Finds and starts the sensor. On failure state() is Fault and the rest
    // of the system carries on without it.
    void init();

    // Call regularly (e.g. every 10 ms). Reads each new measurement.
    void poll();

    // Safe to call from any task
    State state() const { return state_; }
    bool dishPresent() const { return state_ == State::Present; }
    uint16_t distanceMm() const { return lastMm_; }

private:
    bool start();

    Config cfg_;
    std::optional<Vl53l0x> sensor_;
    std::atomic<State> state_{State::Starting};  // read by the motion task
    uint16_t lastMm_ = 0;

    // Debounce: readings must agree several times before the state changes
    bool lastNear_ = false;
    int agreeCount_ = 0;
};
