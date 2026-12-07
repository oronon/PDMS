// HD44780 20x4 LCD driver - see lcd2004.h.

#include "lcd2004.h"

#include <cstdarg>
#include <cstdio>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"

namespace {

// HD44780 commands
constexpr uint8_t CMD_CLEAR        = 0x01;
constexpr uint8_t CMD_ENTRY_MODE   = 0x06;  // increment cursor, no display shift
constexpr uint8_t CMD_DISPLAY_ON   = 0x0C;  // display on, cursor off, blink off
constexpr uint8_t CMD_FUNCTION_SET = 0x28;  // 4-bit bus, 2-line mode, 5x8 font
constexpr uint8_t CMD_SET_DDRAM    = 0x80;

// DDRAM start address of each row on a 20x4 display
constexpr uint8_t ROW_OFFSETS[Lcd2004::ROWS] = {0x00, 0x40, 0x14, 0x54};

} // namespace

esp_err_t Lcd2004::init()
{
    gpio_config_t cfg = {};
    cfg.pin_bit_mask = (1ULL << pins_.rs) | (1ULL << pins_.en) | (1ULL << pins_.d4) |
                       (1ULL << pins_.d5) | (1ULL << pins_.d6) | (1ULL << pins_.d7);
    cfg.mode = GPIO_MODE_OUTPUT;
    cfg.pull_up_en = GPIO_PULLUP_DISABLE;
    cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    cfg.intr_type = GPIO_INTR_DISABLE;
    esp_err_t err = gpio_config(&cfg);
    if (err != ESP_OK) {
        return err;
    }

    gpio_set_level(pins_.rs, 0);
    gpio_set_level(pins_.en, 0);

    // Wait for the LCD to power up (>40 ms after Vcc reaches 4.5 V)
    vTaskDelay(pdMS_TO_TICKS(50));

    resync();
    clear();
    return ESP_OK;
}

void Lcd2004::resync()
{
    // Reset into 4-bit mode (HD44780 datasheet, figure 24). Works from any
    // state, including half-way through a byte.
    gpio_set_level(pins_.rs, 0);
    write4(0x03);
    esp_rom_delay_us(4500);
    write4(0x03);
    esp_rom_delay_us(150);
    write4(0x03);
    esp_rom_delay_us(150);
    write4(0x02);

    command(CMD_FUNCTION_SET);
    command(CMD_DISPLAY_ON);
    command(CMD_ENTRY_MODE);

    // Forget what each row shows, so the next writeLine redraws it
    for (auto &row : shown_) {
        memset(row, 0, COLS + 1);
    }
}

void Lcd2004::clear()
{
    command(CMD_CLEAR);
    esp_rom_delay_us(2000);  // clear takes ~1.52 ms
    for (auto &row : shown_) {
        memset(row, ' ', COLS);
        row[COLS] = '\0';
    }
}

void Lcd2004::writeLine(int row, const char *text)
{
    if (row < 0 || row >= ROWS) {
        return;
    }

    char line[COLS + 1];
    size_t len = strnlen(text, COLS);
    memcpy(line, text, len);
    memset(line + len, ' ', COLS - len);
    line[COLS] = '\0';

    if (memcmp(line, shown_[row], COLS) == 0) {
        return;
    }

    setCursor(0, row);
    for (int i = 0; i < COLS; ++i) {
        send((uint8_t)line[i], true);
    }
    memcpy(shown_[row], line, COLS + 1);
}

void Lcd2004::printfLine(int row, const char *fmt, ...)
{
    char buf[COLS + 1];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    writeLine(row, buf);
}

void Lcd2004::setCursor(int col, int row)
{
    command(CMD_SET_DDRAM | (ROW_OFFSETS[row] + col));
}

void Lcd2004::write4(uint8_t nibble)
{
    gpio_set_level(pins_.d4, (nibble >> 0) & 1);
    gpio_set_level(pins_.d5, (nibble >> 1) & 1);
    gpio_set_level(pins_.d6, (nibble >> 2) & 1);
    gpio_set_level(pins_.d7, (nibble >> 3) & 1);

    // Data is latched on the falling edge of EN (pulse width >= 450 ns)
    gpio_set_level(pins_.en, 1);
    esp_rom_delay_us(1);
    gpio_set_level(pins_.en, 0);
    esp_rom_delay_us(50);  // most commands need > 37 us
}

void Lcd2004::send(uint8_t value, bool isData)
{
    gpio_set_level(pins_.rs, isData ? 1 : 0);
    write4(value >> 4);
    write4(value & 0x0F);
}
