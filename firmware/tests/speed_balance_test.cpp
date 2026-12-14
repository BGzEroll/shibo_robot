#include "sim_drive.h"
// 从首次实车起身中途开始，闭环运行实际控制器。只模拟纵向，不含落地接触和偏航。
#include "controller/balance.h"
#include "controller/wheel_speed.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

struct plant
{
    float gravity, motor, arm, body_accel, drag, friction;
    int imu_delay_ms;
};

static void run(plant m, float sign, float limit, int delay_ms, bool lifting, int takeover_ms)
{
    // 2026-12-14 实车 24.855680 s，后支撑起身。反号检查另一方向。
    // 另一组是固定腿行驶复测 0.150 s 时的实测状态。
    float pitch = sign * (lifting ? -0.372f : -0.304620f);
    float rate = sign * (lifting ? 3.356f : 2.832f);
    float speed = sign * (lifting ? -0.401f : -0.423f);
    float position = 0, voltage = 0, first = speed, measured = speed;
    float previous_target = 0;
    float angles[16], rates[16];
    std::fill_n(angles, 16, pitch);
    std::fill_n(rates, 16, rate);
    balance::init({});
    sim_drive sim;
    control::balance_command command;
    command.mode = control::balance_mode::BALANCE;
    float travel = 0, peak = 0, start = 0;
    float end = 0;
    int park_ms = 0;
    for(int ms = 0; ms <= 8150; ++ms)
    {
        command.linear_feedback = ms >= takeover_ms;
        command.linear_vel = ms >= 2500 && ms < 3500 ? sign * 0.40f : 0;
        angles[ms % 16] = pitch;
        rates[ms % 16] = rate;
        const int j = (ms / 5 * 5 + 16 - m.imu_delay_ms) % 16;
        if(ms == 7500)
        {
            end = position;
            command.mode = control::balance_mode::PARK;
            command.park_start_pitch = angles[j];
        }
        if(ms >= 7500 && ms % 10 == 0)
        {
            // 对应 100 Hz 动作层的中断条件与接近后支撑的停轮点。
            assert(rates[j] <= 0.9f);
            if(angles[j] <= -0.44f && rates[j] <= 0)
            {
                park_ms = ms - 7500;
                break;
            }
        }
        const int count = lroundf(position * 4096 / (0.0263f * 6.2831853f));
        const int w = lroundf(measured * 1000 / 0.0263f);
        const auto u = sim.step(0.048f, angles[j] + rates[j] * (ms % 5) * 0.001f,
            rates[j], measured, 0, 0.001f, command, limit, {count, count, w, w});
        // 假设标定的周期电压恰好抵消齿槽扰动。仅保留摩擦和反电动势。
        const auto ripple = [count](wheel::side side) {
            return wheel::speed_loop(side).step({}, 0, count, 1000, 3850).applied_mV;
        };
        const float cogging = (ripple(wheel::side::left) + ripple(wheel::side::right)) * 0.001f;
        const float target = (u.left_V + u.right_V - cogging) * 0.5f;
        // 额外验证上层发布错过当前 PI 拍、保持一个完整控制周期的情形。
        voltage += 0.4f * ((delay_ms ? previous_target : target) - voltage);
        previous_target = target;
        const float accel = m.gravity * pitch - m.motor *
            (voltage - m.drag * speed - m.friction * tanhf(speed / 0.025f));
        const float dv = m.body_accel * pitch - m.arm * accel;
        pitch += 0.001f * rate;
        rate += 0.001f * accel;
        position += 0.001f * speed;
        speed += 0.001f * dv;
        first += 0.5263f * (speed - first);
        measured += 0.5263f * (first - measured);
        if(ms >= 7500)
        {
            assert(pitch > -0.50f && rate > -3.0f);
            continue;
        }
        if(lifting && ms < 10){assert(pitch > -0.372f && rate > 0);}
        else{assert(fabsf(pitch) < 0.35f);}
        assert(fabsf(speed) < 0.80f);
        if(ms < 2500)
        {
            travel = std::max(travel, fabsf(position));
            peak = std::max(peak, fabsf(speed));
        }
        if(ms == 2500)
        {
            start = position;
            assert(travel < 0.13f && fabsf(pitch) < 0.05f && fabsf(speed) < 0.05f);
        }
        if(ms == 3400){assert(fabsf(speed - command.linear_vel) < 0.04f);}
        if(ms >= 5000){assert(fabsf(pitch) < 0.04f && fabsf(speed) < 0.03f);}
    }
    assert(park_ms > 0 && park_ms < 650);
    assert(fabsf(end - start - sign * 0.4f) < 0.03f);
    printf("模拟起身制动，%d ms 锁位，额外保持 %d ms，限幅 %.2f V，最大轮程 %.1f mm，峰值速度 %.3f m/s，行驶净位移 %.3f m，后靠 %d ms\n",
        takeover_ms, delay_ms, limit, travel * 1000, peak, end - start, park_ms);
}

int main()
{
    const plant models[] = {
        {186, 44.5f, 0.073f, 5.2f, 2.2f, 0.25f, 9},
        {186, 44.5f, 0.073f, 5.2f, 2.2f, 0.45f, 11},
        {248, 68.6f, 0.05455f, 5.43f, 2.41f, 0.20f, 9},
        {180, 30.0f, 0.075f, 5.1f, 2.4f, 0.22f, 9},
        // 悬空辨识的反电动势系数除以轮半径。车体惯量仍按原带载模型。
        {186, 44.5f, 0.073f, 5.2f, 0.057443f/0.0263f, 0.1901f, 9},
        {186, 44.5f, 0.073f, 5.2f, 0.061973f/0.0263f, 0.1458f, 11},
    };
    for(auto model : models)
    {
        for(float limit : {3.85f, 4.80f})
        {
            for(int delay : {0,1})
            for(int takeover : {0,1000})
            {
                run(model, 1, limit, delay, false, takeover);
                run(model, -1, limit, delay, false, takeover);
                run(model, 1, limit, delay, true, takeover);
            }
        }
    }
}
