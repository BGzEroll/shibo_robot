#ifndef WHEEL_H
#define WHEEL_H

#include <stdint.h>

namespace wheel
{
    struct config
    {
        float phase_resistance_ohm = 12.27166f;
        float kt_Nm_A = 0.0796f;
        float ke_V_s_rad = 0.0796f;

        int8_t left_wheel_direction = -1;
        int8_t right_wheel_direction = -1;
        float torque_limit_Nm = 0.025f;
    };

    struct timing
    {
        int32_t min_margin_us = 0;
        uint32_t updates = 0;
        uint32_t late_updates = 0;
        uint32_t max_interval_us = 0;
    };

    timing get_timing();
    bool init(const config &settings = {});
    struct pair { int32_t left, right; };
    pair forward_pair(int32_t left_raw, int32_t right_raw);
    void set_target(int32_t left_uNm, int32_t right_uNm, bool enabled);
}

#endif
