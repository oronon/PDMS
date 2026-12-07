// LCD menu - see menu.h.
//
// Screen layout (20 x 4):
//
//   Choosing                 Running
//   +--------------------+   +--------------------+
//   |ARM M3/M4        2/4|   |Running: Grab       |
//   |> Grab              |   |M3   1234 M4  15100 |
//   |M3 1800  M4 16000   |   |BACK = stop         |
//   |Petri Dish detected |   |Petri Dish detected |
//   +--------------------+   +--------------------+

#include "menu.h"

#include "freertos/task.h"

namespace {

constexpr int ROW_HEADER = 0;
constexpr int ROW_ITEM   = 1;
constexpr int ROW_DETAIL = 2;
constexpr int ROW_DISH   = 3;

// How long a result message ("Done", "Stopped"...) stays on screen
constexpr TickType_t MESSAGE_TIME = pdMS_TO_TICKS(3000);

// Motor drivers can corrupt the LCD with electrical noise, so it is
// re-synchronised and fully redrawn this often
constexpr TickType_t LCD_RESYNC_TIME = pdMS_TO_TICKS(1000);

struct Item {
    const char *name;
    Function function;
    const Arm::Pose *pose;  // shown as details, if set
    const char *detail;     // otherwise this is
};

constexpr Item ARM_ITEMS[] = {
    {"Home",  Function::Home,  nullptr,     "Find home switches"},
    {"Cater", Function::Cater, &Arm::CATER, nullptr},
    {"Grab",  Function::Grab,  &Arm::GRAB,  nullptr},
    {"Image", Function::Image, &Arm::IMAGE, nullptr},
};

constexpr Item ROLLER_ITEMS[] = {
    {"Roll Forth", Function::RollForth, nullptr, "M1 fwd   M2 rev"},
    {"Roll Back",  Function::RollBack,  nullptr, "M1 rev   M2 fwd"},
    {"Spin",       Function::Spin,      nullptr, "M1 fwd   M2 fwd"},
};

constexpr Item AUTO_ITEMS[] = {
    {"Auto mode", Function::Auto, nullptr, "Runs until BACK"},
};

struct Page {
    const char *title;
    const Item *items;
    int count;
};

constexpr Page PAGES[] = {
    {"ARM M3/M4",     ARM_ITEMS,    sizeof(ARM_ITEMS) / sizeof(Item)},
    {"ROLLERS M1/M2", ROLLER_ITEMS, sizeof(ROLLER_ITEMS) / sizeof(Item)},
    {"AUTO",          AUTO_ITEMS,   sizeof(AUTO_ITEMS) / sizeof(Item)},
};
constexpr int PAGE_COUNT = sizeof(PAGES) / sizeof(Page);

const Item &findItem(Function f)
{
    for (const Page &page : PAGES) {
        for (int i = 0; i < page.count; ++i) {
            if (page.items[i].function == f) {
                return page.items[i];
            }
        }
    }
    return ARM_ITEMS[0];
}

bool isArmFunction(Function f)
{
    return f == Function::Home || f == Function::Cater ||
           f == Function::Grab || f == Function::Image;
}

const char *outcomeText(Machine::Outcome o)
{
    switch (o) {
    case Machine::Outcome::Done:         return "Done";
    case Machine::Outcome::Stopped:      return "Stopped";
    case Machine::Outcome::HomeNotFound: return "No home switch found";
    case Machine::Outcome::SensorFault:  return "Dish sensor fault";
    }
    return "";
}

} // namespace

void Menu::showSplash()
{
    lcd_.writeLine(0, " Petri-Dish System");
    lcd_.writeLine(1, "UP/DOWN: choose");
    lcd_.writeLine(2, "ENTER:run BACK:stop");
    lcd_.writeLine(3, "MENU: change page");
}

void Menu::handle(Button b)
{
    if (b == Button::None) {
        return;
    }

    // While a function runs, only BACK (stop) does anything
    if (machine_.busy()) {
        if (b == Button::Back) {
            machine_.stop();
            stopping_ = true;
        }
        return;
    }

    message_ = nullptr;  // any press dismisses a result message
    const Page &page = PAGES[page_];

    switch (b) {
    case Button::Up:
        item_ = (item_ + page.count - 1) % page.count;
        break;
    case Button::Down:
        item_ = (item_ + 1) % page.count;
        break;
    case Button::Menu:
        page_ = (page_ + 1) % PAGE_COUNT;
        item_ = 0;
        break;
    case Button::Enter:
        stopping_ = false;
        machine_.run(page.items[item_].function);
        break;
    default:
        break;
    }
}

void Menu::draw()
{
    bool busy = machine_.busy();
    bool justFinished = wasBusy_ && !busy;
    if (justFinished) {
        showMessage(outcomeText(machine_.lastOutcome()));
    }
    wasBusy_ = busy;

    TickType_t now = xTaskGetTickCount();
    if (justFinished || now - lastResync_ >= LCD_RESYNC_TIME) {
        lcd_.resync();
        lastResync_ = now;
    }

    if (busy) {
        drawRunning();
    } else {
        drawIdle();
    }
    drawDishStatus();
}

void Menu::drawIdle()
{
    const Page &page = PAGES[page_];
    const Item &item = page.items[item_];

    bool armNotHomed = (page.items == ARM_ITEMS) && !arm_.homed();
    lcd_.printfLine(ROW_HEADER, "%-16s%d/%d",
                    armNotHomed ? "ARM (not homed)" : page.title, item_ + 1, page.count);
    lcd_.printfLine(ROW_ITEM, "> %s", item.name);

    if (message_ && xTaskGetTickCount() - messageShownAt_ > MESSAGE_TIME) {
        message_ = nullptr;  // expired
    }
    if (message_) {
        lcd_.writeLine(ROW_DETAIL, message_);
    } else if (item.pose) {
        lcd_.printfLine(ROW_DETAIL, "M3 %ld  M4 %ld", item.pose->m3, item.pose->m4);
    } else {
        lcd_.writeLine(ROW_DETAIL, item.detail);
    }
}

void Menu::drawRunning()
{
    Function f = machine_.current();

    if (f == Function::Auto) {
        lcd_.printfLine(ROW_HEADER, "Auto mode   done: %u", (unsigned)machine_.dishesDone());
        lcd_.printfLine(ROW_ITEM, "> %s", machine_.autoStage());
        lcd_.writeLine(ROW_DETAIL, stopping_ ? "Stopping..." : "BACK = stop");
        return;
    }

    lcd_.printfLine(ROW_HEADER, "Running: %s", findItem(f).name);

    if (!isArmFunction(f)) {
        lcd_.writeLine(ROW_ITEM, "Rolling...");
    } else if (!arm_.homed()) {
        lcd_.writeLine(ROW_ITEM, "Homing...");
    } else {
        lcd_.printfLine(ROW_ITEM, "M3 %6ld M4 %6ld", arm_.m3Position(), arm_.m4Position());
    }

    lcd_.writeLine(ROW_DETAIL, stopping_ ? "Stopping..." : "BACK = stop");
}

void Menu::drawDishStatus()
{
    switch (dish_.state()) {
    case DishSensor::State::Present:  lcd_.writeLine(ROW_DISH, "Petri Dish detected"); break;
    case DishSensor::State::Absent:   lcd_.writeLine(ROW_DISH, "No dish detected");    break;
    case DishSensor::State::Starting: lcd_.writeLine(ROW_DISH, "Dish sensor...");      break;
    case DishSensor::State::Fault:    lcd_.writeLine(ROW_DISH, "Dish sensor fault");   break;
    }
}

void Menu::showMessage(const char *msg)
{
    message_ = msg;
    messageShownAt_ = xTaskGetTickCount();
}
