// Motors 3 and 4 - see arm.h.

#include "arm.h"

#include <cstdint>
#include <cstdlib>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"

namespace {

// Full speed: one step every 2 x HALF_PERIOD_US (suits 1/16 microstepping)
constexpr uint32_t HALF_PERIOD_US = 71;  // ~7000 steps/s

// Starting at full speed from standstill can stall a loaded motor (it gets
// pushed backwards until it catches up). So each move starts at
// START_HALF_PERIOD_US and speeds up to full speed over RAMP_STEPS steps,
// then slows down again over the last RAMP_STEPS steps.
constexpr uint32_t START_HALF_PERIOD_US = 1000;
constexpr uint32_t RAMP_STEPS = 500;

// Homing gives up if a switch isn't reached within this many steps
constexpr uint32_t MAX_HOMING_STEPS = 1000000;

// Busy-wait stepping starves the idle task and trips the Task Watchdog, so
// yield (a 10 ms pause) once every this many steps. ~1 s apart at full
// speed: well inside the 5 s watchdog, and rare enough not to jolt the motors.
constexpr uint32_t STEPS_PER_YIELD = 5000;

constexpr int MOTORS = 2;

// Half period for a step `stepsDone` steps into a move with `stepsLeft` steps
// still to go: slow near either end, full speed in the middle.
uint32_t rampedHalfPeriod(uint32_t stepsDone, uint32_t stepsLeft)
{
    uint32_t fromEnd = stepsDone < stepsLeft ? stepsDone : stepsLeft;
    if (fromEnd >= RAMP_STEPS) {
        return HALF_PERIOD_US;
    }
    return START_HALF_PERIOD_US - (START_HALF_PERIOD_US - HALF_PERIOD_US) * fromEnd / RAMP_STEPS;
}

// Steps every motor whose `active` flag is set, all at the same moment.
void stepTogether(Stepper *const motors[MOTORS], const bool active[MOTORS],
                  uint32_t stepNumber, uint32_t halfPeriodUs)
{
    for (int k = 0; k < MOTORS; ++k) {
        if (active[k]) {
            motors[k]->stepHigh();
        }
    }
    esp_rom_delay_us(halfPeriodUs);
    for (int k = 0; k < MOTORS; ++k) {
        motors[k]->stepLow();
    }
    esp_rom_delay_us(halfPeriodUs);

    if ((stepNumber + 1) % STEPS_PER_YIELD == 0) {
        vTaskDelay(1);
    }
}

} // namespace

void Arm::init()
{
    m3_.init();
    m4_.init();
}

Arm::Result Arm::home(const std::atomic<bool> &stop)
{
    Stepper *motors[MOTORS] = {&m3_, &m4_};
    bool moving[MOTORS] = {true, true};

    for (Stepper *m : motors) {
        m->clearHome();
        m->setDirection(true);
    }

    for (uint32_t i = 0; i < MAX_HOMING_STEPS; ++i) {
        if (stop) {
            return Result::Stopped;
        }
        for (int k = 0; k < MOTORS; ++k) {
            if (moving[k] && motors[k]->atHome()) {
                motors[k]->setHome();
                moving[k] = false;
            }
        }
        if (!moving[0] && !moving[1]) {
            return Result::Done;
        }
        // Distance to the switch is unknown, so only ramp up at the start
        stepTogether(motors, moving, i, rampedHalfPeriod(i, RAMP_STEPS));
    }
    return Result::HomeNotFound;
}

Arm::Result Arm::moveTo(const Pose &pose, const std::atomic<bool> &stop)
{
    if (!homed()) {
        Result r = home(stop);
        if (r != Result::Done) {
            return r;
        }
    }

    Stepper *motors[MOTORS] = {&m3_, &m4_};
    const long targets[MOTORS] = {pose.m3, pose.m4};
    long remaining[MOTORS];

    for (int k = 0; k < MOTORS; ++k) {
        long delta = targets[k] - motors[k]->position();
        motors[k]->setDirection(delta < 0);
        remaining[k] = labs(delta);
    }

    for (uint32_t i = 0; remaining[0] > 0 || remaining[1] > 0; ++i) {
        if (stop) {
            return Result::Stopped;
        }
        bool active[MOTORS];
        for (int k = 0; k < MOTORS; ++k) {
            // Safety: a motor heading home that reaches its switch is at 0
            if (remaining[k] > 0 && motors[k]->towardsHome() && motors[k]->atHome()) {
                motors[k]->setHome();
                remaining[k] = 0;
            }
            active[k] = remaining[k] > 0;
            if (active[k]) {
                --remaining[k];
            }
        }
        uint32_t stepsLeft = (uint32_t)(remaining[0] > remaining[1] ? remaining[0] : remaining[1]);
        stepTogether(motors, active, i, rampedHalfPeriod(i, stepsLeft));
    }
    return Result::Done;
}
