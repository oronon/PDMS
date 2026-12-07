// HD44780-compatible 20x4 character LCD (LCD2004), 4-bit parallel mode,
// write-only (the LCD's RW pin must be tied to GND).

#pragma once

#include "driver/gpio.h"
#include "esp_err.h"

class Lcd2004 {
public:
    static constexpr int COLS = 20;
    static constexpr int ROWS = 4;

    struct Pins {
        gpio_num_t rs, en, d4, d5, d6, d7;
    };

    explicit constexpr Lcd2004(const Pins &pins) : pins_(pins), shown_{} {}

    // Configures the GPIOs and runs the HD44780 4-bit init sequence.
    esp_err_t init();

    void clear();

    // Re-synchronises the LCD and redraws every row on the next writeLine.
    // Electrical noise (e.g. from motor drivers) can make the LCD miss half
    // a byte, after which everything shows as garbage; this recovers it.
    // Takes ~5 ms and doesn't blank the screen.
    void resync();

    // Writes `text` to a whole row, padded with spaces / truncated to 20
    // characters. Skips the write if the row already shows that text, so it
    // can be called every loop without flicker.
    void writeLine(int row, const char *text);

    // printf-style version of writeLine.
    void printfLine(int row, const char *fmt, ...) __attribute__((format(printf, 3, 4)));

private:
    void write4(uint8_t nibble);
    void send(uint8_t value, bool isData);
    void command(uint8_t cmd) { send(cmd, false); }
    void setCursor(int col, int row);

    Pins pins_;
    char shown_[ROWS][COLS + 1];  // what each row currently displays
};
