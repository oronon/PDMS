// Runs the machine's functions on a background task, so the display and
// buttons stay responsive while the motors move.

#pragma once

#include <atomic>
#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "arm.h"
#include "dish_sensor.h"
#include "rollers.h"

enum class Function {
    // Motors 3 & 4
    Home,
    Cater,
    Grab,
    Image,
    // Motors 1 & 2
    RollForth,
    RollBack,
    Spin,
    // Everything: process dishes continuously
    Auto,
};

class Machine {
public:
    enum class Outcome { Done, Stopped, HomeNotFound, SensorFault };

    Machine(Arm &arm, Rollers &rollers, const DishSensor &dish)
        : arm_(arm), rollers_(rollers), dish_(dish) {}

    // Starts the background motion task. Call once, after the motors' init().
    void start();

    // Begins running `f`. Returns false if another function is still running.
    bool run(Function f);

    // Asks the running function to stop as soon as possible.
    void stop() { stop_ = true; }

    bool busy() const { return busy_; }
    Function current() const { return current_; }
    Outcome lastOutcome() const { return outcome_; }

    // Auto mode progress, for the display
    const char *autoStage() const { return autoStage_; }
    uint32_t dishesDone() const { return dishesDone_; }

private:
    static void taskEntry(void *arg);
    Outcome execute(Function f);
    Outcome runAuto();
    // Auto mode arm move: shows `stage`, moves to `pose`. Returns false
    // (with the reason in *outcome) if stopped or homing failed.
    bool autoArmTo(const char *stage, const Arm::Pose &pose, Outcome *outcome);
    bool wait(TickType_t time);  // false if stopped while waiting

    Arm &arm_;
    Rollers &rollers_;
    const DishSensor &dish_;
    QueueHandle_t queue_ = nullptr;

    std::atomic<bool> stop_{false};
    std::atomic<bool> busy_{false};
    std::atomic<Function> current_{Function::Home};
    std::atomic<Outcome> outcome_{Outcome::Done};

    std::atomic<const char *> autoStage_{""};
    std::atomic<uint32_t> dishesDone_{0};
};
