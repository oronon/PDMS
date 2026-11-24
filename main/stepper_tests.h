#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Continuously steps the motor in one direction. Never returns.
void stepper_direction_test(void);

// Steps continuously; on button press, reverses for a fixed number of steps
// then resumes the original direction. Never returns.
void stepper_switch_test(void);

// Prints to the terminal whenever the button on GPIO21 is activated or
// released. Does not drive the motor. Never returns.
void switch_test(void);

#ifdef __cplusplus
}
#endif
