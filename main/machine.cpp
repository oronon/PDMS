// Background motion task - see machine.h.

#include "machine.h"

#include "freertos/task.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "MACHINE";

// The motion task busy-waits while stepping, so it gets its own CPU core
// (the display, buttons and sensor run on core 0).
constexpr BaseType_t MOTION_CORE = 1;
constexpr UBaseType_t MOTION_PRIORITY = 5;
constexpr uint32_t MOTION_STACK = 4096;

// Auto mode timings
constexpr TickType_t AUTO_SETTLE_TIME = pdMS_TO_TICKS(300);  // keep rolling after detection
constexpr TickType_t AUTO_SPIN_TIME = pdMS_TO_TICKS(3000);
constexpr TickType_t AUTO_IMAGE_TIME = pdMS_TO_TICKS(1000);

Machine::Outcome toOutcome(Arm::Result r)
{
    switch (r) {
    case Arm::Result::Done:         return Machine::Outcome::Done;
    case Arm::Result::Stopped:      return Machine::Outcome::Stopped;
    case Arm::Result::HomeNotFound: return Machine::Outcome::HomeNotFound;
    }
    return Machine::Outcome::Done;
}

} // namespace

void Machine::start()
{
    queue_ = xQueueCreate(1, sizeof(Function));
    xTaskCreatePinnedToCore(taskEntry, "motion", MOTION_STACK, this,
                            MOTION_PRIORITY, nullptr, MOTION_CORE);
}

bool Machine::run(Function f)
{
    if (busy_) {
        return false;
    }
    busy_ = true;
    stop_ = false;
    current_ = f;
    xQueueSend(queue_, &f, portMAX_DELAY);
    return true;
}

void Machine::taskEntry(void *arg)
{
    auto *self = static_cast<Machine *>(arg);
    Function f;
    while (true) {
        if (xQueueReceive(self->queue_, &f, portMAX_DELAY) == pdTRUE) {
            self->outcome_ = self->execute(f);
            self->busy_ = false;
        }
    }
}

Machine::Outcome Machine::execute(Function f)
{
    switch (f) {
    case Function::Home:
        ESP_LOGI(TAG, "Home");
        return toOutcome(arm_.home(stop_));
    case Function::Cater:
        ESP_LOGI(TAG, "Cater");
        return toOutcome(arm_.moveTo(Arm::CATER, stop_));
    case Function::Grab:
        ESP_LOGI(TAG, "Grab");
        return toOutcome(arm_.moveTo(Arm::GRAB, stop_));
    case Function::Image:
        ESP_LOGI(TAG, "Image");
        return toOutcome(arm_.moveTo(Arm::IMAGE, stop_));

    // The rollers keep going until stopped
    case Function::RollForth:
        ESP_LOGI(TAG, "Roll Forth");
        rollers_.run(Rollers::Mode::RollForth, stop_);
        return Outcome::Stopped;
    case Function::RollBack:
        ESP_LOGI(TAG, "Roll Back");
        rollers_.run(Rollers::Mode::RollBack, stop_);
        return Outcome::Stopped;
    case Function::Spin:
        ESP_LOGI(TAG, "Spin");
        rollers_.run(Rollers::Mode::Spin, stop_);
        return Outcome::Stopped;

    case Function::Auto:
        ESP_LOGI(TAG, "Auto mode");
        return runAuto();
    }
    return Outcome::Done;
}

// Auto mode: process dishes one after another until BACK is pressed.
//
//   Cater -> Roll Back until a dish arrives, then 0.3 s more -> Grab -> Spin 3 s
//         -> Image, hold 1 s -> Grab -> (back to Cater)
//
// The arm homes first if it hasn't been homed since power-up.
Machine::Outcome Machine::runAuto()
{
    if (dish_.state() == DishSensor::State::Fault) {
        return Outcome::SensorFault;
    }

    dishesDone_ = 0;
    // The first dish may already be in place. After that, the finished
    // dish must roll away (sensor clear) before the next one counts.
    bool sensorClear = true;
    Outcome outcome;

    while (true) {
        if (!autoArmTo(arm_.homed() ? "Cater" : "Homing", Arm::CATER, &outcome)) {
            return outcome;
        }

        autoStage_ = "Waiting for dish";
        rollers_.run(Rollers::Mode::RollBack, stop_, [&] {
            if (!dish_.dishPresent()) {
                sensorClear = true;
            }
            return sensorClear && dish_.dishPresent();
        });
        if (stop_) {
            return Outcome::Stopped;
        }
        ESP_LOGI(TAG, "Auto: dish %u arrived", (unsigned)dishesDone_ + 1);

        // The dish is detected before it's fully in place: roll a little more
        autoStage_ = "Dish arriving";
        TickType_t detectedAt = xTaskGetTickCount();
        rollers_.run(Rollers::Mode::RollBack, stop_, [&] {
            return xTaskGetTickCount() - detectedAt >= AUTO_SETTLE_TIME;
        });
        if (stop_) {
            return Outcome::Stopped;
        }

        if (!autoArmTo("Grab", Arm::GRAB, &outcome)) {
            return outcome;
        }

        autoStage_ = "Spinning";
        TickType_t spinStart = xTaskGetTickCount();
        rollers_.run(Rollers::Mode::Spin, stop_, [&] {
            return xTaskGetTickCount() - spinStart >= AUTO_SPIN_TIME;
        });
        if (stop_) {
            return Outcome::Stopped;
        }

        if (!autoArmTo("Image", Arm::IMAGE, &outcome)) {
            return outcome;
        }

        autoStage_ = "Imaging";
        if (!wait(AUTO_IMAGE_TIME)) {
            return Outcome::Stopped;
        }

        if (!autoArmTo("Grab", Arm::GRAB, &outcome)) {
            return outcome;
        }

        ++dishesDone_;
        sensorClear = false;
    }
}

bool Machine::autoArmTo(const char *stage, const Arm::Pose &pose, Outcome *outcome)
{
    autoStage_ = stage;
    Arm::Result r = arm_.moveTo(pose, stop_);
    *outcome = toOutcome(r);
    return r == Arm::Result::Done;
}

bool Machine::wait(TickType_t time)
{
    TickType_t start = xTaskGetTickCount();
    while (xTaskGetTickCount() - start < time) {
        if (stop_) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    return !stop_;
}
