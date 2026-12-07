// Minimal VL53L0X driver - see vl53l0x.h.

#include "vl53l0x.h"

#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

namespace {

// Register addresses
enum : uint8_t {
    SYSRANGE_START                              = 0x00,
    SYSTEM_SEQUENCE_CONFIG                      = 0x01,
    SYSTEM_INTERMEASUREMENT_PERIOD              = 0x04,
    SYSTEM_INTERRUPT_CONFIG_GPIO                = 0x0A,
    SYSTEM_INTERRUPT_CLEAR                      = 0x0B,
    RESULT_INTERRUPT_STATUS                     = 0x13,
    RESULT_RANGE_STATUS                         = 0x14,
    FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT = 0x44,
    MSRC_CONFIG_TIMEOUT_MACROP                  = 0x46,
    DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD         = 0x4E,
    DYNAMIC_SPAD_REF_EN_START_OFFSET            = 0x4F,
    PRE_RANGE_CONFIG_VCSEL_PERIOD               = 0x50,
    PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI          = 0x51,
    MSRC_CONFIG_CONTROL                         = 0x60,
    FINAL_RANGE_CONFIG_VCSEL_PERIOD             = 0x70,
    FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI        = 0x71,
    GPIO_HV_MUX_ACTIVE_HIGH                     = 0x84,
    VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV            = 0x89,
    GLOBAL_CONFIG_SPAD_ENABLES_REF_0            = 0xB0,
    GLOBAL_CONFIG_REF_EN_START_SELECT           = 0xB6,
    SOFT_RESET_GO2_SOFT_RESET_N                 = 0xBF,
    IDENTIFICATION_MODEL_ID                     = 0xC0,
    OSC_CALIBRATE_VAL                           = 0xF8,
};

constexpr int I2C_TIMEOUT_MS = 50;
constexpr int64_t POLL_TIMEOUT_US = 500 * 1000;

// Timing budget overheads (us), from ST's API
constexpr uint32_t START_OVERHEAD       = 1910;
constexpr uint32_t END_OVERHEAD         = 960;
constexpr uint32_t MSRC_OVERHEAD        = 660;
constexpr uint32_t TCC_OVERHEAD         = 590;
constexpr uint32_t DSS_OVERHEAD         = 690;
constexpr uint32_t PRE_RANGE_OVERHEAD   = 660;
constexpr uint32_t FINAL_RANGE_OVERHEAD = 550;
constexpr uint32_t MIN_TIMING_BUDGET    = 20000;

uint16_t decodeVcselPeriod(uint8_t reg) { return (uint16_t)((reg + 1) << 1); }

uint16_t decodeTimeout(uint16_t reg)
{
    return (uint16_t)((reg & 0x00FF) << ((reg & 0xFF00) >> 8)) + 1;
}

uint16_t encodeTimeout(uint32_t mclks)
{
    if (mclks == 0) {
        return 0;
    }
    uint32_t ls = mclks - 1;
    uint16_t ms = 0;
    while (ls & 0xFFFFFF00) {
        ls >>= 1;
        ++ms;
    }
    return (uint16_t)((ms << 8) | (ls & 0xFF));
}

uint32_t macroPeriodNs(uint16_t vcselPclks)
{
    return ((2304UL * vcselPclks * 1655UL) + 500) / 1000;
}

uint32_t mclksToUs(uint16_t mclks, uint16_t vcselPclks)
{
    uint32_t ns = macroPeriodNs(vcselPclks);
    return ((mclks * ns) + 500) / 1000;
}

uint32_t usToMclks(uint32_t us, uint16_t vcselPclks)
{
    uint32_t ns = macroPeriodNs(vcselPclks);
    return ((us * 1000) + (ns / 2)) / ns;
}

} // namespace

// Returns on error, recording the source line of the step that failed.
// Only used inside Vl53l0x member functions.
#define RETURN_ON_ERR(x)              \
    do {                              \
        esp_err_t err_ = (x);         \
        if (err_ != ESP_OK) {         \
            errorLine_ = __LINE__;    \
            return err_;              \
        }                             \
    } while (0)

// ---------------------------------------------------------------- I2C access

esp_err_t Vl53l0x::write8(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(dev_, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t Vl53l0x::write16(uint8_t reg, uint16_t value)
{
    uint8_t buf[3] = {reg, (uint8_t)(value >> 8), (uint8_t)value};
    return i2c_master_transmit(dev_, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t Vl53l0x::write32(uint8_t reg, uint32_t value)
{
    uint8_t buf[5] = {reg, (uint8_t)(value >> 24), (uint8_t)(value >> 16),
                      (uint8_t)(value >> 8), (uint8_t)value};
    return i2c_master_transmit(dev_, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t Vl53l0x::writeMulti(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t buf[8];
    if (len + 1 > sizeof(buf)) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return i2c_master_transmit(dev_, buf, len + 1, I2C_TIMEOUT_MS);
}

esp_err_t Vl53l0x::read8(uint8_t reg, uint8_t *value)
{
    return i2c_master_transmit_receive(dev_, &reg, 1, value, 1, I2C_TIMEOUT_MS);
}

esp_err_t Vl53l0x::read16(uint8_t reg, uint16_t *value)
{
    uint8_t buf[2];
    RETURN_ON_ERR(i2c_master_transmit_receive(dev_, &reg, 1, buf, 2, I2C_TIMEOUT_MS));
    *value = (uint16_t)((buf[0] << 8) | buf[1]);
    return ESP_OK;
}

esp_err_t Vl53l0x::readMulti(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev_, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

// ---------------------------------------------------------------- public API

esp_err_t Vl53l0x::readModelId(uint8_t *id)
{
    return read8(IDENTIFICATION_MODEL_ID, id);
}

esp_err_t Vl53l0x::softReset()
{
    // Sequence from ST's VL53L0X_ResetDevice()
    RETURN_ON_ERR(write8(SOFT_RESET_GO2_SOFT_RESET_N, 0x00));

    // Wait for the device to enter reset: model ID reads 0 (the sensor may
    // also not respond at all while resetting, which is fine).
    int64_t start = esp_timer_get_time();
    uint8_t id = 0xFF;
    while (read8(IDENTIFICATION_MODEL_ID, &id) == ESP_OK && id != 0) {
        if (esp_timer_get_time() - start > POLL_TIMEOUT_US) {
            errorLine_ = __LINE__;
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }

    RETURN_ON_ERR(write8(SOFT_RESET_GO2_SOFT_RESET_N, 0x01));

    // Wait for it to come back out of reset
    start = esp_timer_get_time();
    while (read8(IDENTIFICATION_MODEL_ID, &id) != ESP_OK || id == 0) {
        if (esp_timer_get_time() - start > POLL_TIMEOUT_US) {
            errorLine_ = __LINE__;
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(1);
    }
    return ESP_OK;
}

esp_err_t Vl53l0x::init(bool io2v8)
{
    uint8_t v;

    RETURN_ON_ERR(readModelId(&v));
    if (v != MODEL_ID) {
        return ESP_ERR_NOT_FOUND;
    }

    // ---- DataInit
    if (io2v8) {
        RETURN_ON_ERR(read8(VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, &v));
        RETURN_ON_ERR(write8(VHV_CONFIG_PAD_SCL_SDA_EXTSUP_HV, v | 0x01));
    }

    RETURN_ON_ERR(write8(0x88, 0x00));  // I2C standard mode

    RETURN_ON_ERR(write8(0x80, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(0x00, 0x00));
    RETURN_ON_ERR(read8(0x91, &stopVariable_));
    RETURN_ON_ERR(write8(0x00, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x00));
    RETURN_ON_ERR(write8(0x80, 0x00));

    // Disable SIGNAL_RATE_MSRC and SIGNAL_RATE_PRE_RANGE limit checks
    RETURN_ON_ERR(read8(MSRC_CONFIG_CONTROL, &v));
    RETURN_ON_ERR(write8(MSRC_CONFIG_CONTROL, v | 0x12));

    // Final range signal rate limit: 0.25 MCPS (fixed point 9.7)
    RETURN_ON_ERR(write16(FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, (uint16_t)(0.25 * (1 << 7))));

    RETURN_ON_ERR(write8(SYSTEM_SEQUENCE_CONFIG, 0xFF));

    // ---- StaticInit: reference SPAD setup
    uint8_t spadCount;
    bool spadTypeIsAperture;
    RETURN_ON_ERR(getSpadInfo(&spadCount, &spadTypeIsAperture));

    uint8_t refSpadMap[6];
    RETURN_ON_ERR(readMulti(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, refSpadMap, sizeof(refSpadMap)));

    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00));
    RETURN_ON_ERR(write8(DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C));
    RETURN_ON_ERR(write8(0xFF, 0x00));
    RETURN_ON_ERR(write8(GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4));

    uint8_t firstSpadToEnable = spadTypeIsAperture ? 12 : 0;
    uint8_t spadsEnabled = 0;
    for (uint8_t i = 0; i < 48; ++i) {
        if (i < firstSpadToEnable || spadsEnabled == spadCount) {
            refSpadMap[i / 8] &= (uint8_t)~(1 << (i % 8));
        } else if ((refSpadMap[i / 8] >> (i % 8)) & 0x1) {
            ++spadsEnabled;
        }
    }
    RETURN_ON_ERR(writeMulti(GLOBAL_CONFIG_SPAD_ENABLES_REF_0, refSpadMap, sizeof(refSpadMap)));

    RETURN_ON_ERR(loadTuningSettings());

    // GPIO1: interrupt on new sample ready, active low
    RETURN_ON_ERR(write8(SYSTEM_INTERRUPT_CONFIG_GPIO, 0x04));
    RETURN_ON_ERR(read8(GPIO_HV_MUX_ACTIVE_HIGH, &v));
    RETURN_ON_ERR(write8(GPIO_HV_MUX_ACTIVE_HIGH, v & (uint8_t)~0x10));
    RETURN_ON_ERR(write8(SYSTEM_INTERRUPT_CLEAR, 0x01));

    uint32_t budget;
    RETURN_ON_ERR(getTimingBudget(&budget));

    // Disable MSRC and TCC by default
    RETURN_ON_ERR(write8(SYSTEM_SEQUENCE_CONFIG, 0xE8));

    // Recalculate timing budget for the new sequence
    RETURN_ON_ERR(setTimingBudget(budget));

    // ---- Reference calibration
    RETURN_ON_ERR(write8(SYSTEM_SEQUENCE_CONFIG, 0x01));
    RETURN_ON_ERR(performSingleRefCalibration(0x40));  // VHV
    RETURN_ON_ERR(write8(SYSTEM_SEQUENCE_CONFIG, 0x02));
    RETURN_ON_ERR(performSingleRefCalibration(0x00));  // phase
    RETURN_ON_ERR(write8(SYSTEM_SEQUENCE_CONFIG, 0xE8));

    return ESP_OK;
}

esp_err_t Vl53l0x::setTimingBudget(uint32_t budget_us)
{
    if (budget_us < MIN_TIMING_BUDGET) {
        return ESP_ERR_INVALID_ARG;
    }

    SequenceSteps steps;
    SequenceTimeouts t;
    RETURN_ON_ERR(getSequenceSteps(&steps));
    RETURN_ON_ERR(getSequenceTimeouts(steps, &t));

    uint32_t used = START_OVERHEAD + END_OVERHEAD;
    if (steps.tcc) {
        used += t.msrcDssTccUs + TCC_OVERHEAD;
    }
    if (steps.dss) {
        used += 2 * (t.msrcDssTccUs + DSS_OVERHEAD);
    } else if (steps.msrc) {
        used += t.msrcDssTccUs + MSRC_OVERHEAD;
    }
    if (steps.preRange) {
        used += t.preRangeUs + PRE_RANGE_OVERHEAD;
    }

    if (steps.finalRange) {
        used += FINAL_RANGE_OVERHEAD;
        if (used > budget_us) {
            return ESP_ERR_INVALID_ARG;
        }
        uint32_t finalMclks = usToMclks(budget_us - used, t.finalRangeVcselPclks);
        if (steps.preRange) {
            finalMclks += t.preRangeMclks;
        }
        RETURN_ON_ERR(write16(FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, encodeTimeout(finalMclks)));
        timingBudgetUs_ = budget_us;
    }
    return ESP_OK;
}

esp_err_t Vl53l0x::startContinuous(uint32_t period_ms)
{
    RETURN_ON_ERR(write8(0x80, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(0x00, 0x00));
    RETURN_ON_ERR(write8(0x91, stopVariable_));
    RETURN_ON_ERR(write8(0x00, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x00));
    RETURN_ON_ERR(write8(0x80, 0x00));

    if (period_ms != 0) {
        uint16_t osc;
        RETURN_ON_ERR(read16(OSC_CALIBRATE_VAL, &osc));
        if (osc != 0) {
            period_ms *= osc;
        }
        RETURN_ON_ERR(write32(SYSTEM_INTERMEASUREMENT_PERIOD, period_ms));
        return write8(SYSRANGE_START, 0x04);  // timed mode
    }
    return write8(SYSRANGE_START, 0x02);  // back-to-back mode
}

esp_err_t Vl53l0x::stopContinuous()
{
    RETURN_ON_ERR(write8(SYSRANGE_START, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(0x00, 0x00));
    RETURN_ON_ERR(write8(0x91, 0x00));
    RETURN_ON_ERR(write8(0x00, 0x01));
    return write8(0xFF, 0x00);
}

esp_err_t Vl53l0x::dataReady(bool *ready)
{
    uint8_t status;
    RETURN_ON_ERR(read8(RESULT_INTERRUPT_STATUS, &status));
    *ready = (status & 0x07) != 0;
    return ESP_OK;
}

esp_err_t Vl53l0x::readRange(uint16_t *mm, uint8_t *status)
{
    uint8_t rangeStatus;
    RETURN_ON_ERR(read8(RESULT_RANGE_STATUS, &rangeStatus));
    RETURN_ON_ERR(read16(RESULT_RANGE_STATUS + 10, mm));
    *status = (rangeStatus >> 3) & 0x0F;
    return write8(SYSTEM_INTERRUPT_CLEAR, 0x01);
}

// ---------------------------------------------------------------- internals

esp_err_t Vl53l0x::loadTuningSettings()
{
    // Default tuning settings from ST's API (vl53l0x_tuning.h)
    static const uint8_t settings[][2] = {
        {0xFF, 0x01}, {0x00, 0x00}, {0xFF, 0x00}, {0x09, 0x00}, {0x10, 0x00},
        {0x11, 0x00}, {0x24, 0x01}, {0x25, 0xFF}, {0x75, 0x00}, {0xFF, 0x01},
        {0x4E, 0x2C}, {0x48, 0x00}, {0x30, 0x20}, {0xFF, 0x00}, {0x30, 0x09},
        {0x54, 0x00}, {0x31, 0x04}, {0x32, 0x03}, {0x40, 0x83}, {0x46, 0x25},
        {0x60, 0x00}, {0x27, 0x00}, {0x50, 0x06}, {0x51, 0x00}, {0x52, 0x96},
        {0x56, 0x08}, {0x57, 0x30}, {0x61, 0x00}, {0x62, 0x00}, {0x64, 0x00},
        {0x65, 0x00}, {0x66, 0xA0}, {0xFF, 0x01}, {0x22, 0x32}, {0x47, 0x14},
        {0x49, 0xFF}, {0x4A, 0x00}, {0xFF, 0x00}, {0x7A, 0x0A}, {0x7B, 0x00},
        {0x78, 0x21}, {0xFF, 0x01}, {0x23, 0x34}, {0x42, 0x00}, {0x44, 0xFF},
        {0x45, 0x26}, {0x46, 0x05}, {0x40, 0x40}, {0x0E, 0x06}, {0x20, 0x1A},
        {0x43, 0x40}, {0xFF, 0x00}, {0x34, 0x03}, {0x35, 0x44}, {0xFF, 0x01},
        {0x31, 0x04}, {0x4B, 0x09}, {0x4C, 0x05}, {0x4D, 0x04}, {0xFF, 0x00},
        {0x44, 0x00}, {0x45, 0x20}, {0x47, 0x08}, {0x48, 0x28}, {0x67, 0x00},
        {0x70, 0x04}, {0x71, 0x01}, {0x72, 0xFE}, {0x76, 0x00}, {0x77, 0x00},
        {0xFF, 0x01}, {0x0D, 0x01}, {0xFF, 0x00}, {0x80, 0x01}, {0x01, 0xF8},
        {0xFF, 0x01}, {0x8E, 0x01}, {0x00, 0x01}, {0xFF, 0x00}, {0x80, 0x00},
    };
    for (const auto &s : settings) {
        RETURN_ON_ERR(write8(s[0], s[1]));
    }
    return ESP_OK;
}

esp_err_t Vl53l0x::getSpadInfo(uint8_t *count, bool *typeIsAperture)
{
    uint8_t v;

    RETURN_ON_ERR(write8(0x80, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(0x00, 0x00));
    RETURN_ON_ERR(write8(0xFF, 0x06));
    RETURN_ON_ERR(read8(0x83, &v));
    RETURN_ON_ERR(write8(0x83, v | 0x04));
    RETURN_ON_ERR(write8(0xFF, 0x07));
    RETURN_ON_ERR(write8(0x81, 0x01));
    RETURN_ON_ERR(write8(0x80, 0x01));
    RETURN_ON_ERR(write8(0x94, 0x6B));
    RETURN_ON_ERR(write8(0x83, 0x00));

    int64_t start = esp_timer_get_time();
    do {
        RETURN_ON_ERR(read8(0x83, &v));
        if (esp_timer_get_time() - start > POLL_TIMEOUT_US) {
            errorLine_ = __LINE__;
            return ESP_ERR_TIMEOUT;
        }
    } while (v == 0x00);

    RETURN_ON_ERR(write8(0x83, 0x01));
    RETURN_ON_ERR(read8(0x92, &v));
    *count = v & 0x7F;
    *typeIsAperture = (v >> 7) & 0x01;

    RETURN_ON_ERR(write8(0x81, 0x00));
    RETURN_ON_ERR(write8(0xFF, 0x06));
    RETURN_ON_ERR(read8(0x83, &v));
    RETURN_ON_ERR(write8(0x83, v & (uint8_t)~0x04));
    RETURN_ON_ERR(write8(0xFF, 0x01));
    RETURN_ON_ERR(write8(0x00, 0x01));
    RETURN_ON_ERR(write8(0xFF, 0x00));
    return write8(0x80, 0x00);
}

esp_err_t Vl53l0x::getSequenceSteps(SequenceSteps *steps)
{
    uint8_t cfg;
    RETURN_ON_ERR(read8(SYSTEM_SEQUENCE_CONFIG, &cfg));
    steps->tcc        = (cfg >> 4) & 0x1;
    steps->dss        = (cfg >> 3) & 0x1;
    steps->msrc       = (cfg >> 2) & 0x1;
    steps->preRange   = (cfg >> 6) & 0x1;
    steps->finalRange = (cfg >> 7) & 0x1;
    return ESP_OK;
}

esp_err_t Vl53l0x::getSequenceTimeouts(const SequenceSteps &steps, SequenceTimeouts *t)
{
    uint8_t v8;
    uint16_t v16;

    RETURN_ON_ERR(read8(PRE_RANGE_CONFIG_VCSEL_PERIOD, &v8));
    t->preRangeVcselPclks = decodeVcselPeriod(v8);

    RETURN_ON_ERR(read8(MSRC_CONFIG_TIMEOUT_MACROP, &v8));
    t->msrcDssTccMclks = v8 + 1;
    t->msrcDssTccUs = mclksToUs(t->msrcDssTccMclks, t->preRangeVcselPclks);

    RETURN_ON_ERR(read16(PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v16));
    t->preRangeMclks = decodeTimeout(v16);
    t->preRangeUs = mclksToUs(t->preRangeMclks, t->preRangeVcselPclks);

    RETURN_ON_ERR(read8(FINAL_RANGE_CONFIG_VCSEL_PERIOD, &v8));
    t->finalRangeVcselPclks = decodeVcselPeriod(v8);

    RETURN_ON_ERR(read16(FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, &v16));
    t->finalRangeMclks = decodeTimeout(v16);
    if (steps.preRange) {
        t->finalRangeMclks -= t->preRangeMclks;
    }
    t->finalRangeUs = mclksToUs(t->finalRangeMclks, t->finalRangeVcselPclks);
    return ESP_OK;
}

esp_err_t Vl53l0x::getTimingBudget(uint32_t *budget_us)
{
    SequenceSteps steps;
    SequenceTimeouts t;
    RETURN_ON_ERR(getSequenceSteps(&steps));
    RETURN_ON_ERR(getSequenceTimeouts(steps, &t));

    uint32_t budget = START_OVERHEAD + END_OVERHEAD;
    if (steps.tcc) {
        budget += t.msrcDssTccUs + TCC_OVERHEAD;
    }
    if (steps.dss) {
        budget += 2 * (t.msrcDssTccUs + DSS_OVERHEAD);
    } else if (steps.msrc) {
        budget += t.msrcDssTccUs + MSRC_OVERHEAD;
    }
    if (steps.preRange) {
        budget += t.preRangeUs + PRE_RANGE_OVERHEAD;
    }
    if (steps.finalRange) {
        budget += t.finalRangeUs + FINAL_RANGE_OVERHEAD;
    }

    *budget_us = budget;
    timingBudgetUs_ = budget;
    return ESP_OK;
}

esp_err_t Vl53l0x::waitForInterrupt()
{
    int64_t start = esp_timer_get_time();
    bool ready = false;
    while (true) {
        RETURN_ON_ERR(dataReady(&ready));
        if (ready) {
            return ESP_OK;
        }
        if (esp_timer_get_time() - start > POLL_TIMEOUT_US) {
            errorLine_ = __LINE__;
            return ESP_ERR_TIMEOUT;
        }
        // Don't hammer the bus while the sensor is busy measuring
        vTaskDelay(1);
    }
}

esp_err_t Vl53l0x::performSingleRefCalibration(uint8_t vhvInitByte)
{
    RETURN_ON_ERR(write8(SYSRANGE_START, 0x01 | vhvInitByte));
    RETURN_ON_ERR(waitForInterrupt());
    RETURN_ON_ERR(write8(SYSTEM_INTERRUPT_CLEAR, 0x01));
    return write8(SYSRANGE_START, 0x00);
}
