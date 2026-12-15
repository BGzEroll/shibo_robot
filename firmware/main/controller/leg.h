#ifndef LEG_H
#define LEG_H

#include "hw/leg_servo.h"

namespace leg
{
    constexpr int16_t LEG_LEFT_MAX = 2498;
    constexpr int16_t LEG_RIGHT_MAX = 1598;
    struct package
    {
        leg_servo::state left;
        leg_servo::state right;

        bool io_failed = false;
    };

    bool init();
    package get();
    void nudge_fixed_pose(int16_t delta);
    void set_mode(uint8_t mode);
}

#endif
