#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor.h"
#include "motor_manager.h"
#include <cassert>
#include <iostream>
#include <thread>
#include <chrono>

using namespace obot;

void test_mode_color() {
    assert(mode_color(ModeDesired::OPEN) == "azure");
    assert(mode_color((ModeDesired)200) == "red");
    assert(mode_color(ModeDesired::DRIVER_DISABLE) == "white");
}

void test_mode_name() {
    assert(MotorManager::mode_name(ModeDesired::MOTOR_TORQUE) == "motor_torque");
    assert(MotorManager::mode_name(200) == "200");
    // every mode up to the last one in a row has a name
    for (int mode = ModeDesired::OPEN; mode <= ModeDesired::MOTOR_TORQUE; mode++) {
        assert(MotorManager::mode_map.count(static_cast<ModeDesired>(mode)) == 1);
    }
}

int main() {
    test_mode_color();
    test_mode_name();
    return 0;
}