// 5-button analog keypad - see keypad.h.

#include "keypad.h"

#include <climits>
#include <cstdlib>

namespace {

// Raw ADC reading measured for each button on this board, and for idle (no
// button pressed). A reading is matched to the closest level, so each
// button's range extends halfway to its neighbours. Idle is the highest
// level, as nothing is pulling the line down.
//
// If the wiring or divider changes, re-measure: the test prints the raw
// value of every press.
struct Level {
    int raw;
    Button button;
};
constexpr Level LEVELS[] = {
    {216,  Button::Back},   // left
    {464,  Button::Down},   // bottom
    {915,  Button::Menu},   // middle
    {1430, Button::Enter},  // right
    {1925, Button::Up},     // top
    {2700, Button::None},   // idle
};

} // namespace

esp_err_t Keypad::init()
{
    adc_unit_t unit;
    esp_err_t err = adc_oneshot_io_to_channel(pin_, &unit, &channel_);
    if (err != ESP_OK) {
        return err;  // pin has no ADC
    }

    adc_oneshot_unit_init_cfg_t unitCfg = {};
    unitCfg.unit_id = unit;
    unitCfg.ulp_mode = ADC_ULP_MODE_DISABLE;
    err = adc_oneshot_new_unit(&unitCfg, &adc_);
    if (err != ESP_OK) {
        return err;
    }

    adc_oneshot_chan_cfg_t chanCfg = {};
    chanCfg.atten = ADC_ATTEN_DB_12;  // full 0-~3.1 V input range
    chanCfg.bitwidth = ADC_BITWIDTH_12;
    return adc_oneshot_config_channel(adc_, channel_, &chanCfg);
}

Button Keypad::poll()
{
    // A reading must agree this many times in a row to count
    constexpr int STABLE_POLLS = 3;

    int raw = 0;
    if (readRaw(&raw) != ESP_OK) {
        return Button::None;
    }

    Button b = classify(raw);
    if (b != candidate_) {
        candidate_ = b;
        stableCount_ = 1;
        return Button::None;
    }
    if (stableCount_ < STABLE_POLLS) {
        ++stableCount_;
        return Button::None;
    }
    if (b == current_) {
        return Button::None;
    }

    current_ = b;
    return b;  // a new press, or None on release
}

esp_err_t Keypad::readRaw(int *raw)
{
    return adc_oneshot_read(adc_, channel_, raw);
}

Button Keypad::classify(int raw)
{
    Button best = Button::None;
    int bestDist = INT_MAX;
    for (const auto &l : LEVELS) {
        int dist = std::abs(raw - l.raw);
        if (dist < bestDist) {
            bestDist = dist;
            best = l.button;
        }
    }
    return best;
}

const char *Keypad::name(Button b)
{
    switch (b) {
    case Button::Up:    return "UP";
    case Button::Back:  return "BACK";
    case Button::Menu:  return "MENU";
    case Button::Enter: return "ENTER";
    case Button::Down:  return "DOWN";
    default:            return "none";
    }
}
