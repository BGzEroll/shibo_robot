#pragma once
#include <stdint.h>

namespace wheel
{
    constexpr unsigned pi_khz = 2;

    struct speed_target
    {
        int32_t mrad_s;
        int32_t rad_s2 = 0;
    };

    struct speed_output
    {
        int32_t requested_mV, applied_mV, integral_mV, ripple_mV;
        bool saturated() const {return applied_mV != requested_mV;}
    };

    struct drive_output { speed_output left, right; };
    enum class side { left, right };

    // 输入均为车体前向坐标，机械相位每圈 65536。dt=0 仅刷新角度补偿和限幅。
    class speed_loop
    {
    public:
        explicit speed_loop(side motor) : motor(motor) {}
        speed_output step(speed_target target, int32_t measured_mrad_s, int32_t count,
                          uint32_t dt_us, int32_t limit_mV);
        void reset(){integral_q17 = base = error = 0;}
    private:
        friend class dual_drive;
        speed_output request(speed_target target, int32_t speed, uint16_t phase, bool update);
        void commit(speed_output &out, uint32_t dt, int32_t limit);
        side motor;
#ifdef SHIBO_SPEED_BENCH
        uint16_t pi_phase = 0;
#endif
        int32_t integral_q17 = 0, base = 0, error = 0;
    };

#ifdef SHIBO_SPEED_BENCH
    void bench_tune(unsigned selection);
#endif

    struct axis
    {
        speed_target target;
        int32_t speed;
        uint16_t phase;
    };

    class dual_drive
    {
    public:
        drive_output step(axis l, axis r, uint32_t dt_us, int32_t limit_mV);
        void reset(){left.reset(); right.reset();}
    private:
        speed_loop left{side::left}, right{side::right};
    };
}
