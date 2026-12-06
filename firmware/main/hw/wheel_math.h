#pragma once
#include "wheel.h"

namespace wheel
{
    constexpr uint32_t PWM_PEAK = 2000;
    constexpr int32_t Q15_ONE = 32768;
    constexpr int32_t OUTPUT_LIMIT = 18919;

    constexpr float max_bus_fraction = static_cast<float>(OUTPUT_LIMIT) / Q15_ONE;

    struct pwm_values { uint32_t phase[3]; };
    pwm_values modulate(int32_t uq, uint16_t phase);

    int32_t normalize_mV(int32_t requested_mV, float q15_per_mV);
}
