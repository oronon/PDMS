// Minimal VL53L0X time-of-flight distance sensor driver (ESP-IDF C++).
//
// The initialisation and calibration sequence follows ST's VL53L0X API, as
// distilled by Pololu's vl53l0x-arduino library (MIT licence).

#pragma once

#include <cstdint>
#include "driver/i2c_master.h"
#include "esp_err.h"

class Vl53l0x {
public:
    static constexpr uint8_t DEFAULT_ADDRESS = 0x29;
    static constexpr uint8_t MODEL_ID = 0xEE;

    // Range values at or above this mean "nothing in range"
    static constexpr uint16_t OUT_OF_RANGE_MM = 8190;

    // `dev` must already be added to an I2C master bus.
    explicit Vl53l0x(i2c_master_dev_handle_t dev) : dev_(dev) {}

    // Reads the model ID register (0xEE expected for a VL53L0X).
    esp_err_t readModelId(uint8_t *id);

    // Software reset over I2C: returns the sensor to its power-on state
    // (stopping any measurements left running). Use instead of XSHUT.
    esp_err_t softReset();

    // Full init + reference calibration. io2v8: true for 2.8 V/3.3 V I/O
    // (almost all breakout boards). Configures GPIO1 as an active-low
    // "new sample ready" interrupt.
    esp_err_t init(bool io2v8 = true);

    // Timing budget per measurement: longer = more accurate. Min 20000 us.
    esp_err_t setTimingBudget(uint32_t budget_us);
    uint32_t timingBudget() const { return timingBudgetUs_; }

    // Line in vl53l0x.cpp where the most recent failing call returned an
    // error (0 if none). Useful for pinpointing which init step failed.
    int errorLine() const { return errorLine_; }

    // period_ms = 0: back-to-back measurements; otherwise one every period_ms.
    esp_err_t startContinuous(uint32_t period_ms);
    esp_err_t stopContinuous();

    // True once a new measurement is available (alternative to GPIO1).
    esp_err_t dataReady(bool *ready);

    // Reads the latest measurement and clears the interrupt.
    // status: 11 = valid range; other values indicate a warning/error.
    esp_err_t readRange(uint16_t *mm, uint8_t *status);

private:
    struct SequenceSteps {
        bool tcc, msrc, dss, preRange, finalRange;
    };
    struct SequenceTimeouts {
        uint16_t preRangeVcselPclks, finalRangeVcselPclks;
        uint16_t msrcDssTccMclks, preRangeMclks, finalRangeMclks;
        uint32_t msrcDssTccUs, preRangeUs, finalRangeUs;
    };

    esp_err_t write8(uint8_t reg, uint8_t value);
    esp_err_t write16(uint8_t reg, uint16_t value);
    esp_err_t write32(uint8_t reg, uint32_t value);
    esp_err_t writeMulti(uint8_t reg, const uint8_t *data, size_t len);
    esp_err_t read8(uint8_t reg, uint8_t *value);
    esp_err_t read16(uint8_t reg, uint16_t *value);
    esp_err_t readMulti(uint8_t reg, uint8_t *data, size_t len);

    esp_err_t loadTuningSettings();
    esp_err_t getSpadInfo(uint8_t *count, bool *typeIsAperture);
    esp_err_t getSequenceSteps(SequenceSteps *steps);
    esp_err_t getSequenceTimeouts(const SequenceSteps &steps, SequenceTimeouts *t);
    esp_err_t getTimingBudget(uint32_t *budget_us);
    esp_err_t performSingleRefCalibration(uint8_t vhvInitByte);
    esp_err_t waitForInterrupt();

    i2c_master_dev_handle_t dev_;
    uint8_t stopVariable_ = 0;
    uint32_t timingBudgetUs_ = 0;
    int errorLine_ = 0;
};
