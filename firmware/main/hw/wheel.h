#ifndef WHEEL_H
#define WHEEL_H

#include <stdint.h>
#include "controller/wheel_speed.h"

namespace wheel
{
    struct config
    {
        int8_t left_wheel_direction = -1;
        int8_t right_wheel_direction = -1;
        float voltage_limit_V = 8.0f;  // 用户上限，实际输出还受当帧母线调制范围限制
    };

    struct timing
    {
        int32_t min_margin_us = 0;
        uint32_t updates = 0;
        uint32_t max_cycles = 0;
        uint64_t total_cycles = 0;
        uint32_t late_updates = 0;
        uint32_t max_interval_us = 0;
        uint32_t retries = 0, stale = 0;
        uint32_t pi_updates = 0;
        int32_t min_cycles = 0;
        uint32_t cycle_late = 0;
        uint32_t min_budget = 0, max_compute = 0, entry_under_15us = 0;
        uint32_t worst_budget = 0, worst_compute = 0;
        uint64_t sync_cycles = 0;
    };

    enum fault : uint32_t { command_expired = 1, encoder_expired = 2, bus_invalid = 4 };

    struct rotor
    {
        int32_t count, speed_mrad_s;
    };

    struct feedback
    {
        uint64_t load_us;
        rotor left, right;
        drive_output voltage;
        int32_t bus_mV;
        uint32_t faults;
    };

    timing get_timing();
    bool read_feedback(feedback &out);
    void set_velocity(speed_target l, speed_target r, int32_t bus_mV);
    void wait_tick();
    bool init(const config &settings = {});
    struct pair { int32_t left, right; };
    pair forward_pair(int32_t left_raw, int32_t right_raw);
    void disable();
}

#endif
