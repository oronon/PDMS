// The LCD menu: lists the machine's functions, lets the keypad choose and
// run them, and shows the dish sensor on the bottom row.
//
// Buttons:  UP/DOWN  choose a function
//           ENTER    run it
//           BACK     stop it
//           MENU     switch between the Arm, Rollers and Auto pages

#pragma once

#include "freertos/FreeRTOS.h"
#include "arm.h"
#include "dish_sensor.h"
#include "keypad.h"
#include "lcd2004.h"
#include "machine.h"

class Menu {
public:
    Menu(Lcd2004 &lcd, Machine &machine, const Arm &arm, const DishSensor &dish)
        : lcd_(lcd), machine_(machine), arm_(arm), dish_(dish) {}

    // Start-up screen with the button instructions.
    void showSplash();

    // Acts on a button press (Button::None is ignored).
    void handle(Button b);

    // Refreshes the display. Call every loop; only changed rows are redrawn.
    void draw();

private:
    void drawIdle();
    void drawRunning();
    void drawDishStatus();
    void showMessage(const char *msg);

    Lcd2004 &lcd_;
    Machine &machine_;
    const Arm &arm_;
    const DishSensor &dish_;

    int page_ = 0;
    int item_ = 0;
    bool wasBusy_ = false;
    bool stopping_ = false;

    // Short message (e.g. "Done") shown in place of the item details
    const char *message_ = nullptr;
    TickType_t messageShownAt_ = 0;

    TickType_t lastResync_ = 0;  // see LCD_RESYNC_TIME in menu.cpp
};
