// VL53L0X laser range sensor test with LCD2004 + 5-button keypad (ESP-IDF C++)
//
// Confirms the sensor responds at its known I2C address (0x29) with the right
// model ID, resets it over I2C, then shows distance readings on the LCD and
// in the terminal. Pressing a keypad button shows its name on the LCD.
//
// Sensor:  SDA GPIO21, SCL GPIO22 (GPIO1 and XSHUT unconnected).
// LCD:     RS GPIO19, EN GPIO23, D4 GPIO18, D5 GPIO5, D6 GPIO26, D7 GPIO4.
// Keypad:  ADC_KEY on GPIO25 (via voltage divider).

#include "stepper_tests.h"
#include "vl53l0x.h"
#include "lcd2004.h"
#include "keypad.h"

#include <cstdint>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "TOF_TEST";

constexpr gpio_num_t SDA_PIN = GPIO_NUM_21;
constexpr gpio_num_t SCL_PIN = GPIO_NUM_22;
constexpr gpio_num_t KEYPAD_PIN = GPIO_NUM_25;

constexpr Lcd2004::Pins LCD_PINS = {
    .rs = GPIO_NUM_19,
    .en = GPIO_NUM_23,
    .d4 = GPIO_NUM_18,
    .d5 = GPIO_NUM_5,
    .d6 = GPIO_NUM_26,
    .d7 = GPIO_NUM_4,
};

constexpr uint8_t SENSOR_ADDRESS = Vl53l0x::DEFAULT_ADDRESS;  // 0x29
// 100 kHz is more tolerant of weak pull-ups and long wires than 400 kHz
constexpr uint32_t I2C_SPEED_HZ = 100000;

// Measurement settings
constexpr uint32_t TIMING_BUDGET_US = 33000;  // per reading; longer = more accurate
constexpr uint32_t PERIOD_MS = 100;           // one reading every 100 ms

// Warn if no reading arrives for this long
constexpr TickType_t READING_TIMEOUT = pdMS_TO_TICKS(500);

// A button must read the same on this many consecutive polls (one per RTOS
// tick, ~10 ms) before a press/release is accepted.
constexpr int BUTTON_STABLE_POLLS = 3;

// LCD layout
constexpr int ROW_TITLE    = 0;
constexpr int ROW_DISTANCE = 1;
constexpr int ROW_STATUS   = 2;
constexpr int ROW_BUTTON   = 3;

Lcd2004 lcd(LCD_PINS);
bool lcdReady = false;

// Never returns: used when the test can't continue. Shows `lcdMsg` on the LCD.
[[noreturn]] void halt(const char *lcdMsg)
{
    ESP_LOGE(TAG, "Test stopped. Fix the problem above and reset the board.");
    if (lcdReady) {
        lcd.writeLine(ROW_DISTANCE, "ERROR:");
        lcd.writeLine(ROW_STATUS, lcdMsg);
        lcd.writeLine(ROW_BUTTON, "See terminal");
    }
    while (true) {
        vTaskDelay(portMAX_DELAY);
    }
}

i2c_master_bus_handle_t setupBus()
{
    i2c_master_bus_config_t cfg = {};
    cfg.i2c_port = I2C_NUM_0;
    cfg.sda_io_num = SDA_PIN;
    cfg.scl_io_num = SCL_PIN;
    cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    cfg.glitch_ignore_cnt = 7;
    cfg.flags.enable_internal_pullup = true;  // breakouts usually have their own too

    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}

// Lists every device on the bus, to help when the sensor isn't where expected.
void scanBus(i2c_master_bus_handle_t bus)
{
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; ++addr) {
        if (i2c_master_probe(bus, addr, 20) == ESP_OK) {
            ESP_LOGW(TAG, "  Device found at 0x%02X", addr);
            ++found;
        }
    }
    if (found == 0) {
        ESP_LOGW(TAG, "  No devices found - check SDA/SCL wiring and sensor power.");
    }
}

// Confirms the sensor answers at its known address with the VL53L0X model ID.
i2c_master_dev_handle_t checkSensor(i2c_master_bus_handle_t bus)
{
    ESP_LOGI(TAG, "Checking for VL53L0X at address 0x%02X...", SENSOR_ADDRESS);

    if (i2c_master_probe(bus, SENSOR_ADDRESS, 50) != ESP_OK) {
        ESP_LOGE(TAG, "No response at 0x%02X. Scanning bus:", SENSOR_ADDRESS);
        scanBus(bus);
        halt("Sensor not found");
    }

    i2c_device_config_t devCfg = {};
    devCfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    devCfg.device_address = SENSOR_ADDRESS;
    devCfg.scl_speed_hz = I2C_SPEED_HZ;
    // The VL53L0X holds SCL low (clock stretching) while busy, e.g. during
    // calibration. The default timeout is far too short for this; ~13 ms is
    // the ESP32's hardware maximum (larger values are rounded down).
    devCfg.scl_wait_us = 13000;

    i2c_master_dev_handle_t dev;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &devCfg, &dev));

    Vl53l0x probe(dev);
    uint8_t id = 0;
    esp_err_t err = probe.readModelId(&id);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read model ID: %s", esp_err_to_name(err));
        halt("Sensor ID read fail");
    }
    if (id != Vl53l0x::MODEL_ID) {
        ESP_LOGE(TAG, "Device at 0x%02X has model ID 0x%02X, expected 0x%02X (VL53L0X)",
                 SENSOR_ADDRESS, id, Vl53l0x::MODEL_ID);
        halt("Wrong sensor ID");
    }

    ESP_LOGI(TAG, "VL53L0X found at 0x%02X (model ID 0x%02X)", SENSOR_ADDRESS, id);
    return dev;
}

void startSensor(Vl53l0x &sensor)
{
    // The sensor isn't power-cycled when the ESP32 resets, so it may still be
    // measuring from the last run. Reset it so every run starts clean.
    esp_err_t err = sensor.softReset();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sensor reset failed: %s", esp_err_to_name(err));
        halt("Sensor reset failed");
    }

    ESP_LOGI(TAG, "Initialising and calibrating sensor...");
    err = sensor.init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Sensor init failed: %s (at vl53l0x.cpp line %d)",
                 esp_err_to_name(err), sensor.errorLine());
        halt("Sensor init failed");
    }

    err = sensor.setTimingBudget(TIMING_BUDGET_US);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Setting timing budget failed: %s", esp_err_to_name(err));
        halt("Sensor config fail");
    }

    err = sensor.startContinuous(PERIOD_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Starting measurements failed: %s", esp_err_to_name(err));
        halt("Sensor start failed");
    }

    ESP_LOGI(TAG, "Measuring every %u ms (timing budget %u us)",
             (unsigned)PERIOD_MS, (unsigned)sensor.timingBudget());
}

// Reads the latest measurement and shows it in the terminal and on the LCD.
void showReading(Vl53l0x &sensor)
{
    uint16_t mm = 0;
    uint8_t status = 0;
    esp_err_t err = sensor.readRange(&mm, &status);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Read failed: %s", esp_err_to_name(err));
        lcd.writeLine(ROW_DISTANCE, "Distance: read error");
        lcd.writeLine(ROW_STATUS, "");
        return;
    }

    if (mm >= Vl53l0x::OUT_OF_RANGE_MM) {
        ESP_LOGI(TAG, "Distance: out of range");
        lcd.writeLine(ROW_DISTANCE, "Distance: ----");
        lcd.writeLine(ROW_STATUS, "Status: out of range");
    } else if (status != 11) {
        ESP_LOGI(TAG, "Distance: %u mm (low confidence, status %u)",
                 (unsigned)mm, (unsigned)status);
        lcd.printfLine(ROW_DISTANCE, "Distance: %u mm", (unsigned)mm);
        lcd.printfLine(ROW_STATUS, "Status: low conf %u", (unsigned)status);
    } else {
        ESP_LOGI(TAG, "Distance: %u mm", (unsigned)mm);
        lcd.printfLine(ROW_DISTANCE, "Distance: %u mm", (unsigned)mm);
        lcd.writeLine(ROW_STATUS, "Status: OK");
    }
}

// Debounces the keypad and reports presses/releases on the LCD and terminal.
class ButtonMonitor {
public:
    explicit ButtonMonitor(Keypad &keypad) : keypad_(keypad) {}

    void poll()
    {
        int raw = 0;
        if (keypad_.readRaw(&raw) != ESP_OK) {
            return;
        }

        Button b = Keypad::classify(raw);
        if (b != candidate_) {
            candidate_ = b;
            stableCount_ = 1;
            return;
        }
        if (stableCount_ < BUTTON_STABLE_POLLS) {
            ++stableCount_;
            return;
        }
        if (b == current_) {
            return;
        }

        current_ = b;
        if (b == Button::None) {
            ESP_LOGI(TAG, "Button released (raw %d)", raw);
            lcd.writeLine(ROW_BUTTON, "Button: -");
        } else {
            // Raw value is shown so the thresholds in keypad.cpp can be tuned
            ESP_LOGI(TAG, "Button %s pressed (raw %d)", Keypad::name(b), raw);
            lcd.printfLine(ROW_BUTTON, "Button: %s (%d)", Keypad::name(b), raw);
        }
    }

private:
    Keypad &keypad_;
    Button candidate_ = Button::None;
    Button current_ = Button::None;
    int stableCount_ = 0;
};

} // namespace

extern "C" void tof_sensor_test(void)
{
    esp_err_t err = lcd.init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LCD init failed: %s - continuing without it", esp_err_to_name(err));
    } else {
        lcdReady = true;
        lcd.writeLine(ROW_TITLE, "TOF + Keypad Test");
        lcd.writeLine(ROW_DISTANCE, "Starting sensor...");
        lcd.writeLine(ROW_BUTTON, "Button: -");
    }

    Keypad keypad(KEYPAD_PIN);
    err = keypad.init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Keypad ADC init failed: %s", esp_err_to_name(err));
        halt("Keypad init failed");
    }

    i2c_master_bus_handle_t bus = setupBus();
    i2c_master_dev_handle_t dev = checkSensor(bus);

    Vl53l0x sensor(dev);
    startSensor(sensor);

    ButtonMonitor buttons(keypad);
    TickType_t lastReading = xTaskGetTickCount();

    // Poll both the sensor and the keypad once per RTOS tick
    while (true) {
        bool ready = false;
        if (sensor.dataReady(&ready) == ESP_OK && ready) {
            showReading(sensor);
            lastReading = xTaskGetTickCount();
        } else if (xTaskGetTickCount() - lastReading > READING_TIMEOUT) {
            ESP_LOGW(TAG, "Timed out waiting for a reading");
            lcd.writeLine(ROW_DISTANCE, "Distance: no data");
            lcd.writeLine(ROW_STATUS, "");
            lastReading = xTaskGetTickCount();
        }

        buttons.poll();
        vTaskDelay(1);
    }
}
