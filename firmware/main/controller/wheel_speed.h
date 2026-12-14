#pragma once
#include <stdint.h>

namespace wheel
{
    // 轮端坐标以前进为正。连续轨迹可同时给出加速度，阶跃只给速度。
    struct speed_target
    {
        int32_t mrad_s;
        int32_t rad_s2 = 0;
    };

    struct speed_output
    {
        int32_t requested_mV;
        int32_t applied_mV;
    };

    enum class side { left, right };

    // 每个轮子独享一个实例。使能前清零，之后每个控制周期调用一次。
    class speed_loop
    {
    public:
        explicit speed_loop(side motor) : motor(motor) {}
        speed_output step(speed_target target, int32_t measured_mrad_s, int32_t count,
                          uint32_t dt_us, int32_t limit_mV);
        float integral_V() const {return integral_q17 * (0.001f / 131072.0f);}
        void reset(){integral_q17 = 0;}
    private:
        side motor;
        int32_t integral_q17 = 0;
    };
}
