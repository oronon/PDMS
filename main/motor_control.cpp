// Interactive motor control (ESP-IDF C++)
//
// Type a command into the serial monitor and press Enter:
//     0   -> home: travel in the HIGH direction until the switch is activated,
//            then set that point as position 0
//    20   -> move 20 steps away from home
//   -30   -> move 30 steps back towards home
// STEP on GPIO13, DIR on GPIO12, home switch on GPIO15 (active-low, internal pull-up).
// Console is UART0 (115200 baud).

#include "stepper_tests.h"

#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

namespace {

constexpr const char *TAG = "MOTOR_CTRL";

constexpr gpio_num_t STEP_PIN   = GPIO_NUM_13;
constexpr gpio_num_t DIR_PIN    = GPIO_NUM_12;
constexpr gpio_num_t SWITCH_PIN = GPIO_NUM_16;

// DIR level that drives towards the home switch (1 = HIGH, 0 = LOW).
// Positive step counts move away from home, so positions are >= 0.
constexpr uint32_t HOME_LEVEL = 0;
constexpr uint32_t AWAY_LEVEL = !HOME_LEVEL;

// Pulse timing (suitable for 1/16 microstepping)
constexpr uint32_t STEP_HALF_PERIOD_US = 250;
constexpr uint32_t HOME_HALF_PERIOD_US = 250;
constexpr uint32_t DIR_SETUP_US = 50;

// Largest move accepted in one command
constexpr long MAX_STEPS = 1000000;

// Homing gives up if the switch isn't reached within this many steps
constexpr uint32_t MAX_HOMING_STEPS = 1000000;

// Debounce: when the switch first reads pressed, the motor pauses and the
// switch must stay pressed for this long (checked every SWITCH_SAMPLE_US) to
// count. Any released reading in that window is treated as noise and the
// move carries on.
constexpr uint32_t SWITCH_CONFIRM_US = 15000;  // 15 ms
constexpr uint32_t SWITCH_SAMPLE_US = 100;

// Busy-wait delays starve the idle task and trip the Task Watchdog, so yield
// once every this many steps during long moves.
constexpr uint32_t STEPS_PER_YIELD = 500;

constexpr uart_port_t CONSOLE_UART = UART_NUM_0;
constexpr int UART_RX_BUF_SIZE = 256;
constexpr size_t INPUT_LINE_SIZE = 32;

bool homed = false;
long position = 0;  // steps away from home (valid once homed)

void setupPins()
{
    gpio_config_t out_conf = {};
    out_conf.pin_bit_mask = (1ULL << STEP_PIN) | (1ULL << DIR_PIN);
    out_conf.mode = GPIO_MODE_OUTPUT;
    out_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    out_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    out_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&out_conf));

    // Home switch with internal pull-up: reads 0 when activated
    gpio_config_t in_conf = {};
    in_conf.pin_bit_mask = (1ULL << SWITCH_PIN);
    in_conf.mode = GPIO_MODE_INPUT;
    in_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    in_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    in_conf.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&in_conf));

    gpio_set_level(STEP_PIN, 0);
    gpio_set_level(DIR_PIN, AWAY_LEVEL);
}

void setupConsoleInput()
{
    // UART0 is already configured for the console; installing the driver
    // gives us a buffered, blocking read for keyboard input.
    ESP_ERROR_CHECK(uart_driver_install(CONSOLE_UART, UART_RX_BUF_SIZE, 0, 0, nullptr, 0));
}

void echo(const char *s, size_t len)
{
    uart_write_bytes(CONSOLE_UART, s, len);
}

// Reads one line from the console with local echo and backspace support.
// Blocks until Enter is pressed.
void readLine(char *buf, size_t size)
{
    size_t len = 0;
    while (true) {
        char c;
        if (uart_read_bytes(CONSOLE_UART, &c, 1, portMAX_DELAY) != 1) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            if (len == 0) {
                continue;  // ignore blank lines and the \n of a \r\n pair
            }
            echo("\r\n", 2);
            buf[len] = '\0';
            return;
        }
        if (c == '\b' || c == 0x7F) {
            if (len > 0) {
                --len;
                echo("\b \b", 3);
            }
            continue;
        }
        if (len < size - 1 && c >= ' ' && c <= '~') {
            buf[len++] = c;
            echo(&c, 1);
        }
    }
}

bool parseSteps(const char *line, long *out)
{
    char *end = nullptr;
    errno = 0;
    long value = strtol(line, &end, 10);
    while (*end == ' ') {
        ++end;
    }
    if (end == line || *end != '\0' || errno != 0) {
        return false;
    }
    *out = value;
    return true;
}

bool switchActivated()
{
    return gpio_get_level(SWITCH_PIN) == 0;
}

// Returns true only if the switch reads pressed now and stays pressed for
// the whole SWITCH_CONFIRM_US window. Returns false immediately on any
// released reading, so noise costs at most a brief pause in motion.
bool switchConfirmed()
{
    if (!switchActivated()) {
        return false;  // normal case: no delay at all
    }
    for (uint32_t t = 0; t < SWITCH_CONFIRM_US; t += SWITCH_SAMPLE_US) {
        esp_rom_delay_us(SWITCH_SAMPLE_US);
        if (!switchActivated()) {
            // Noise. Yield so repeated false alarms can't starve the idle
            // task and trip the Task Watchdog.
            vTaskDelay(1);
            return false;
        }
    }
    return true;
}

void pulse(uint32_t halfPeriodUs)
{
    gpio_set_level(STEP_PIN, 1);
    esp_rom_delay_us(halfPeriodUs);
    gpio_set_level(STEP_PIN, 0);
    esp_rom_delay_us(halfPeriodUs);
}

void setDirection(uint32_t level)
{
    gpio_set_level(DIR_PIN, level);
    esp_rom_delay_us(DIR_SETUP_US);
}

// Moves by `steps` (positive = away from home). Moves towards home stop early
// if the switch is activated. Returns the number of steps actually taken.
uint32_t moveSteps(long steps)
{
    bool towardsHome = steps < 0;
    uint32_t count = (uint32_t)(towardsHome ? -steps : steps);

    setDirection(towardsHome ? HOME_LEVEL : AWAY_LEVEL);

    for (uint32_t i = 0; i < count; ++i) {
        if (towardsHome && switchConfirmed()) {
            return i;
        }
        pulse(STEP_HALF_PERIOD_US);

        if ((i + 1) % STEPS_PER_YIELD == 0) {
            vTaskDelay(1);
        }
    }
    return count;
}

// Travels towards home until the switch is activated, then zeroes position.
void home()
{
    ESP_LOGI(TAG, "Homing...");
    setDirection(HOME_LEVEL);

    for (uint32_t i = 0; i < MAX_HOMING_STEPS; ++i) {
        if (switchConfirmed()) {
            homed = true;
            position = 0;
            ESP_LOGI(TAG, "Home switch activated after %u steps. Position: 0", (unsigned)i);
            return;
        }
        pulse(HOME_HALF_PERIOD_US);

        if ((i + 1) % STEPS_PER_YIELD == 0) {
            vTaskDelay(1);
        }
    }

    homed = false;
    ESP_LOGE(TAG, "Homing failed: switch not reached within %u steps",
             (unsigned)MAX_HOMING_STEPS);
}

} // namespace

extern "C" void motor_control(void)
{
    setupPins();
    setupConsoleInput();

    ESP_LOGI(TAG, "Commands: 0 = home, N = move N steps away from home, "
                  "-N = move N steps towards home.");
    ESP_LOGW(TAG, "Not homed yet - enter 0 to home.");

    char line[INPUT_LINE_SIZE];
    while (true) {
        printf("steps> ");
        fflush(stdout);
        readLine(line, sizeof(line));

        long steps;
        if (!parseSteps(line, &steps)) {
            ESP_LOGW(TAG, "'%s' is not a whole number", line);
            continue;
        }
        if (steps == 0) {
            home();
            continue;
        }
        if (steps > MAX_STEPS || steps < -MAX_STEPS) {
            ESP_LOGW(TAG, "Limit is +/-%ld steps per command", MAX_STEPS);
            continue;
        }
        if (homed && position + steps < 0) {
            ESP_LOGW(TAG, "Would pass home (position %ld). Max towards home: -%ld",
                     position, position);
            continue;
        }

        ESP_LOGI(TAG, "Moving %ld steps %s...", steps < 0 ? -steps : steps,
                 steps < 0 ? "towards home" : "away from home");
        uint32_t taken = moveSteps(steps);
        long moved = steps < 0 ? -(long)taken : (long)taken;
        position += moved;

        if (moved != steps) {
            homed = true;
            position = 0;
            ESP_LOGW(TAG, "Home switch hit after %u steps. Position reset to 0",
                     (unsigned)taken);
        } else if (homed) {
            ESP_LOGI(TAG, "Done. Position: %ld", position);
        } else {
            ESP_LOGI(TAG, "Done. Position: %ld (not homed)", position);
        }
    }
}
