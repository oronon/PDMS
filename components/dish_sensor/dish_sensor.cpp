// Petri dish detection - see dish_sensor.h.

#include "dish_sensor.h"

#include "driver/i2c_master.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "DISH";

constexpr uint8_t SENSOR_ADDRESS = Vl53l0x::DEFAULT_ADDRESS;  // 0x29
constexpr uint32_t I2C_SPEED_HZ = 100000;

// The VL53L0X holds SCL low (clock stretching) while busy, e.g. during
// calibration. ~13 ms is the ESP32's hardware maximum.
constexpr uint32_t SCL_WAIT_US = 13000;

constexpr uint32_t TIMING_BUDGET_US = 33000;  // per reading
constexpr uint32_t PERIOD_MS = 100;           // one reading every 100 ms

// Readings that must agree in a row before the display changes, so it
// doesn't flicker when the dish sits right at the threshold
constexpr int CONFIRM_READINGS = 3;

} // namespace

void DishSensor::init()
{
    if (!start()) {
        state_ = State::Fault;
        ESP_LOGE(TAG, "Dish sensor unavailable - continuing without it");
    }
}

bool DishSensor::start()
{
    i2c_master_bus_config_t busCfg = {};
    busCfg.i2c_port = I2C_NUM_0;
    busCfg.sda_io_num = cfg_.sda;
    busCfg.scl_io_num = cfg_.scl;
    busCfg.clk_source = I2C_CLK_SRC_DEFAULT;
    busCfg.glitch_ignore_cnt = 7;
    busCfg.flags.enable_internal_pullup = true;

    i2c_master_bus_handle_t bus;
    if (i2c_new_master_bus(&busCfg, &bus) != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus setup failed");
        return false;
    }

    if (i2c_master_probe(bus, SENSOR_ADDRESS, 50) != ESP_OK) {
        ESP_LOGE(TAG, "No VL53L0X at 0x%02X - check wiring and sensor power", SENSOR_ADDRESS);
        return false;
    }

    i2c_device_config_t devCfg = {};
    devCfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    devCfg.device_address = SENSOR_ADDRESS;
    devCfg.scl_speed_hz = I2C_SPEED_HZ;
    devCfg.scl_wait_us = SCL_WAIT_US;

    i2c_master_dev_handle_t dev;
    if (i2c_master_bus_add_device(bus, &devCfg, &dev) != ESP_OK) {
        return false;
    }
    sensor_.emplace(dev);

    uint8_t id = 0;
    if (sensor_->readModelId(&id) != ESP_OK || id != Vl53l0x::MODEL_ID) {
        ESP_LOGE(TAG, "Device at 0x%02X is not a VL53L0X (model ID 0x%02X)", SENSOR_ADDRESS, id);
        return false;
    }

    // The sensor isn't power-cycled when the ESP32 resets, so reset it to
    // start clean.
    esp_err_t err = sensor_->softReset();
    if (err == ESP_OK) {
        err = sensor_->init();
    }
    if (err == ESP_OK) {
        err = sensor_->setTimingBudget(TIMING_BUDGET_US);
    }
    if (err == ESP_OK) {
        err = sensor_->startContinuous(PERIOD_MS);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sensor start failed: %s (vl53l0x.cpp line %d)",
                 esp_err_to_name(err), sensor_->errorLine());
        return false;
    }

    ESP_LOGI(TAG, "VL53L0X ready, dish threshold %u mm", (unsigned)cfg_.detectMm);
    return true;
}

void DishSensor::poll()
{
    if (state_ == State::Fault) {
        return;
    }

    bool ready = false;
    if (sensor_->dataReady(&ready) != ESP_OK || !ready) {
        return;
    }

    uint16_t mm = 0;
    uint8_t status = 0;
    if (sensor_->readRange(&mm, &status) != ESP_OK) {
        return;
    }
    lastMm_ = mm;

    // "Nothing in range" reads as 8190+, so it never counts as near
    bool near = mm <= cfg_.detectMm;
    if (near == lastNear_) {
        if (agreeCount_ < CONFIRM_READINGS) {
            ++agreeCount_;
        }
    } else {
        lastNear_ = near;
        agreeCount_ = 1;
    }

    if (agreeCount_ >= CONFIRM_READINGS) {
        State next = near ? State::Present : State::Absent;
        if (next != state_) {
            ESP_LOGI(TAG, "%s (%u mm)", near ? "Petri dish detected" : "No dish detected",
                     (unsigned)mm);
        }
        state_ = next;
    }
}
