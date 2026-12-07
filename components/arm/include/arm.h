// Motors 3 and 4, each with its own home switch.
//
// Both motors always step together, in unison. Positions are in steps from
// each motor's home switch.

#pragma once

#include <atomic>
#include "stepper.h"

class Arm {
public:
    // Target position of each motor, in steps from its home switch
    struct Pose {
        long m3;
        long m4;
    };

    static constexpr Pose CATER = {0, 14750};
    static constexpr Pose GRAB  = {2250, 16450};
    static constexpr Pose IMAGE = {17450, 1200};

    enum class Result { Done, Stopped, HomeNotFound };

    Arm(const Stepper::Config &m3, const Stepper::Config &m4) : m3_(m3), m4_(m4) {}

    void init();

    // Drives both motors towards their switches until each one is pressed.
    // That point becomes position 0. Gives up (HomeNotFound) if a switch
    // isn't reached within a safe number of steps.
    Result home(const std::atomic<bool> &stop);

    // Moves both motors to `pose`, homing first if needed. A motor that
    // reaches its home switch on the way is stopped and re-zeroed there.
    Result moveTo(const Pose &pose, const std::atomic<bool> &stop);

    bool homed() const { return m3_.homed() && m4_.homed(); }
    long m3Position() const { return m3_.position(); }
    long m4Position() const { return m4_.position(); }

private:
    Stepper m3_;
    Stepper m4_;
};
