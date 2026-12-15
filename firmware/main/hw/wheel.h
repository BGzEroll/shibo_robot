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
        uint32_t retries = 0, stale = 0, sync_cycles_max = 0;
        uint32_t p99_cycles = 0, p999_cycles = 0;
        uint32_t pi_updates = 0;
        int32_t min_cycles = 0;
        uint32_t cycle_late = 0;
        uint32_t min_budget = 0, max_compute = 0, entry_under_15us = 0;
        uint32_t worst_budget = 0, worst_compute = 0;
        uint32_t pc = 0, caller = 0, parent = 0;
        uint64_t sync_cycles = 0;
#ifdef SHIBO_SPEED_BENCH
        uint32_t gaps = 0, early = 0, near_tick = 0, short_near_tick = 0;
        uint32_t worst_tick_age = 0;
#endif
    };

    enum class mode : uint32_t { disabled, voltage, velocity };
    enum fault : uint32_t { command_expired = 1, encoder_expired = 2, bus_invalid = 4 };

    struct rotor
    {
        int32_t count, speed_mrad_s, accel_rad_s2;
        uint32_t age_us;
        uint16_t phase;
    };

    struct feedback
    {
        uint64_t load_us;
        rotor left, right;
        speed_target left_ref, right_ref;
        drive_output voltage;
        int32_t bus_mV;
        mode active;
        uint32_t faults;
    };

    struct rates { unsigned foc_khz = 10, pi_khz = wheel::pi_khz; };
    timing get_timing();
    bool read_feedback(feedback &out);
    void set_velocity(speed_target l, speed_target r, int32_t bus_mV);
    void wait_tick();
#ifdef SHIBO_SPEED_BENCH
    struct interrupt_sample
    {
        uint32_t pc, ps, tick_age, caller, parent;
        int32_t budget, compute;
    };
    unsigned bench_interrupts(interrupt_sample *out);
    void bench_rate(unsigned pi, unsigned prediction);
    bool bench_init(const config &settings, rates clock, bool shadow);
#endif
    bool init(const config &settings = {});
    struct pair { int32_t left, right; };
    pair forward_pair(int32_t left_raw, int32_t right_raw);
    void set_target(int32_t left_mV, int32_t right_mV, bool enabled, int32_t bus_mV);
}

#endif
