#include "wheel_math.h"
#include "battery.h"
#include <algorithm>
#include "esp_attr.h"

namespace wheel
{
    static int32_t IRAM_ATTR lookup_sin(uint16_t phase)
    {
        static const DRAM_ATTR uint16_t table[65] =
        {
            0, 804, 1608, 2411, 3212, 4011, 4808, 5602,
            6393, 7180, 7962, 8740, 9512, 10279, 11039, 11793,
            12540, 13279, 14010, 14733, 15447, 16151, 16846, 17531,
            18205, 18868, 19520, 20160, 20788, 21403, 22006, 22595,
            23170, 23732, 24279, 24812, 25330, 25833, 26320, 26791,
            27246, 27684, 28106, 28511, 28899, 29269, 29622, 29957,
            30274, 30572, 30853, 31114, 31357, 31581, 31786, 31972,
            32138, 32286, 32413, 32522, 32610, 32679, 32729, 32758,
            32768
        };

        const uint16_t index = phase >> 8;
        const int32_t fraction = phase & 0xFF;
        int32_t a, b;

        if(index < 64)
        {
            a = table[index];
            b = table[index + 1];
        }
        else if(index < 128)
        {
            a = table[128 - index];
            b = table[127 - index];
        }
        else if(index < 192)
        {
            a = -table[index - 128];
            b = -table[index - 127];
        }
        else
        {
            a = -table[256 - index];
            b = -table[255 - index];
        }

        return a + (((b - a) * fraction) >> 8);
    }

    pwm_values IRAM_ATTR modulate(int32_t uq, uint16_t phase)
    {
        if(uq > OUTPUT_LIMIT){uq = OUTPUT_LIMIT;}
        else if(uq < -OUTPUT_LIMIT){uq = -OUTPUT_LIMIT;}

        const int32_t alpha = -(lookup_sin(phase) * uq >> 15);
        const int32_t beta = lookup_sin(static_cast<uint16_t>(phase + 0x4000)) * uq >> 15;
        const int32_t phase_b = -(alpha >> 1) + (28378 * beta >> 15);
        const int32_t phase_c = -(alpha >> 1) - (28378 * beta >> 15);

        int32_t minimum = alpha;
        int32_t maximum = alpha;
        if(phase_b < minimum){minimum = phase_b;}
        if(phase_c < minimum){minimum = phase_c;}
        if(phase_b > maximum){maximum = phase_b;}
        if(phase_c > maximum){maximum = phase_c;}

        const int32_t offset = Q15_ONE / 2 - ((maximum + minimum) >> 1);
        const int32_t values[3] = {alpha + offset, phase_b + offset, phase_c + offset};

        pwm_values result;
        for(uint32_t i = 0; i < 3; i++)
        {
            int32_t duty = values[i];
            if(duty < 0){duty = 0;}
            else if(duty > Q15_ONE){duty = Q15_ONE;}

            // 生成器在零点置高，向上比较时置低，向下比较时置高。
            uint32_t compare = (static_cast<uint32_t>(duty) * PWM_PEAK + 16384) >> 15;
            if(compare == 0){compare = 1;}
            else if(compare == PWM_PEAK){compare = PWM_PEAK - 1;}
            result.phase[i] = compare;
        }
        return result;
    }

    bool voltage_model::refresh(uint64_t now_us, const config &settings)
    {
        if(now_us - voltage_time_us < 50000){return voltage_ready;}
        voltage_time_us = now_us;
        return update(settings);
    }

    bool voltage_model::update(const config &settings)
    {
        const battery::state voltage = battery::get();
        voltage_ready = voltage.valid && voltage.voltage_V > 0.0f;
        if(!voltage_ready){return false;}

        const float scale = Q15_ONE / voltage.voltage_V;
        alignment_uq = static_cast<int32_t>(3.0f * scale + 0.5f);
        torque_gain_q16 = static_cast<int32_t>(settings.phase_resistance_ohm /
            settings.kt_Nm_A * scale / 1000000.0f * 65536.0f + 0.5f);
        bemf_gain_q14 = static_cast<int32_t>(settings.ke_V_s_rad *
            scale / 1000.0f * 16384.0f + 0.5f);
        return true;
    }


    int32_t IRAM_ATTR voltage_model::q_voltage(int32_t torque_uNm, int32_t speed_mrad_s) const
    {
        const int64_t uq = (static_cast<int64_t>(torque_uNm) * torque_gain_q16 >> 16) +
            (static_cast<int64_t>(speed_mrad_s) * bemf_gain_q14 >> 14);
        return std::clamp<int64_t>(uq, -OUTPUT_LIMIT, OUTPUT_LIMIT);
    }
}
