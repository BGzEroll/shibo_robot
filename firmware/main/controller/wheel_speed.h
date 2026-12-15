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
        void reset()
        {
            integral_q17 = base = error = 0;
#ifdef SHIBO_SPEED_BENCH
            load_mV = last_speed = last_drive = pi_phase = 0;
#endif
        }
    private:
        friend class dual_drive;
        speed_output request(speed_target target, int32_t speed, uint16_t phase, uint32_t dt);
        void commit(speed_output &out, uint32_t dt, int32_t limit);
        side motor;
#ifdef SHIBO_SPEED_BENCH
        uint16_t pi_phase = 0;
        int32_t load_mV = 0, last_speed = 0, last_drive = 0;
#endif
        int32_t integral_q17 = 0, base = 0, error = 0;
    };

#ifdef SHIBO_SPEED_BENCH
    void bench_tune(unsigned selection);
    // K 帧按字节传输，只在驱动关闭时切换。增益分母分别为 128 和 262144。
    struct experiment
    {
        uint8_t pi, kp[2], ki[2], feed, backcalc, ripple, observer, tau10, prediction, disturbance;
    };
    static_assert(sizeof(experiment) == 12);
    void bench_tune(experiment profile);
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
