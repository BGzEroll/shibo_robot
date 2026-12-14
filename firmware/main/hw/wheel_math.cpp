#include "wheel_math.h"
#include <algorithm>
#include "esp_attr.h"

namespace wheel
{
    static inline void IRAM_ATTR sin_cos(uint16_t phase, int32_t &sine, int32_t &cosine)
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

        // 第一象限内正弦递增、余弦递减，只需一次象限变换。
        const unsigned i = (phase >> 8) & 63;
        const int32_t f = phase & 255;
        const int32_t a = table[i], b = table[64 - i];
        const int32_t s = a + (((table[i + 1] - a) * f + 128) >> 8);
        const int32_t c = b + (((table[63 - i] - b) * f + 128) >> 8);
        switch(phase >> 14)
        {
            case 0: sine = s;  cosine = c;  break;
            case 1: sine = c;  cosine = -s; break;
            case 2: sine = -s; cosine = -c; break;
            default: sine = -c; cosine = s; break;
        }
    }

    pwm_values IRAM_ATTR modulate(int32_t uq, uint16_t phase)
    {
        if(uq > OUTPUT_LIMIT){uq = OUTPUT_LIMIT;}
        else if(uq < -OUTPUT_LIMIT){uq = -OUTPUT_LIMIT;}

        int32_t sine, cosine;
        sin_cos(phase, sine, cosine);
        const int32_t alpha = (-sine * uq + 16384) >> 15;
        const int32_t beta = (cosine * uq + 16384) >> 15;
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

    int32_t IRAM_ATTR normalize_mV(int32_t requested_mV, int32_t bus_mV)
    {
        if(bus_mV <= 0){return 0;}
        const int32_t half = requested_mV >= 0 ? bus_mV / 2 : -bus_mV / 2;
        return std::clamp((requested_mV * Q15_ONE + half) / bus_mV, -OUTPUT_LIMIT, OUTPUT_LIMIT);
    }
}
