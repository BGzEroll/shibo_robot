#pragma once
#include "wheel.h"

namespace wheel
{
    constexpr uint32_t PWM_PEAK = 2000;
    constexpr int32_t Q15_ONE = 32768;
    constexpr int32_t OUTPUT_LIMIT = 18919;

    struct pwm_values { uint32_t phase[3]; };
    pwm_values modulate(int32_t uq, uint16_t phase);

    struct voltage_model
    {
        uint64_t voltage_time_us = 0;
        bool voltage_ready = false;
        int32_t alignment_uq = 0;
        int32_t torque_gain_q16 = 0;
        int32_t bemf_gain_q14 = 0;
        bool update(const config &settings);
        bool refresh(uint64_t now_us, const config &settings);
        int32_t q_voltage(int32_t torque_uNm, int32_t speed_mrad_s) const;
    };
}
