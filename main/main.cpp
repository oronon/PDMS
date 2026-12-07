// PDMS - Petri-Dish System controller
//
//   Arm      motors 3 & 4: Home, Cater, Grab, Image
//   Rollers  motors 1 & 2: Roll Forth, Roll Back, Spin
//   Auto     processes dishes continuously (see Machine::runAuto)
//   Dish     VL53L0X sensor: is a Petri dish in place?
//   Menu     LCD2004 + 5-button keypad
//
// Pins are in pins.h. Arm positions are in components/arm/include/arm.h.

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "pins.h"
#include "arm.h"
#include "dish_sensor.h"
#include "keypad.h"
#include "lcd2004.h"
#include "machine.h"
#include "menu.h"
#include "rollers.h"

namespace {

// A dish is detected when anything is this close to the sensor
constexpr uint16_t DISH_DETECT_MM = 100;

// How long the start-up instructions stay on screen
constexpr TickType_t SPLASH_TIME = pdMS_TO_TICKS(2500);

Lcd2004 lcd(pins::LCD);
Keypad keypad(pins::KEYPAD);
DishSensor dish({pins::I2C_SDA, pins::I2C_SCL, DISH_DETECT_MM});
Arm arm(pins::MOTOR3, pins::MOTOR4);
Rollers rollers(pins::ROLLERS);
Machine machine(arm, rollers, dish);
Menu menu(lcd, machine, arm, dish);

} // namespace

extern "C" void app_main(void)
{
    lcd.init();
    menu.showSplash();

    keypad.init();
    arm.init();
    rollers.init();
    dish.init();
    machine.start();
    vTaskDelay(SPLASH_TIME);

    while (true) {
        dish.poll();
        menu.handle(keypad.poll());
        menu.draw();
        vTaskDelay(1);  // ~10 ms per loop
    }
}
