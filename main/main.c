#include "stepper_tests.h"

// Available tests (only one can run at a time)
#define TEST_STEPPER_DIRECTION 0
#define TEST_STEPPER_SWITCH    1
#define TEST_SWITCH            2
#define TEST_MOTOR_CONTROL     3
#define TEST_TOF_SENSOR        4

// Select which test to run
#define SELECTED_TEST 4

void app_main(void)
{
#if SELECTED_TEST == TEST_STEPPER_DIRECTION
    stepper_direction_test();
#elif SELECTED_TEST == TEST_STEPPER_SWITCH
    stepper_switch_test();
#elif SELECTED_TEST == TEST_SWITCH
    switch_test();
#elif SELECTED_TEST == TEST_MOTOR_CONTROL
    motor_control();
#elif SELECTED_TEST == TEST_TOF_SENSOR
    tof_sensor_test();
#else
#error "Unknown SELECTED_TEST"
#endif
}
