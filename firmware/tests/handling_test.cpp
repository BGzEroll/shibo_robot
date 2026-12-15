#include "sim_drive.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cassert>
// 固定腿纵向扰动试验。与起身仿真使用相同的轮端 PI、编码器滤波和 500 Hz IMU 延迟。
// 输出按指令方向统一符号。扰动是合成平衡角偏移，不作为线缆拉力实测值。
struct plant
{
    float gravity, motor, arm, body_accel, drag, friction;
    int delay;
};
const plant models[] = {{186, 44.5f, .073f, 5.2f, 2.2f, .25f, 3},
                        {186, 44.5f, .073f, 5.2f, 2.2f, .45f, 5},
                        {248, 68.6f, .05455f, 5.43f, 2.41f, .20f, 3},
                        {180, 30.f, .075f, 5.1f, 2.4f, .22f, 3}};
static void run(int id, int mode, float sign, float mag, int release_ms = 2800)
{
    const plant m = models[id];
    float pitch = 0, rate = 0, speed = 0, position = 0, voltage = 0, first = 0, measured = 0;
    float angles[16] = {}, rates[16] = {};
    balance::init({});
    sim_drive sim;
    control::balance_command command;
    command.mode = control::balance_mode::BALANCE;
    float release = 0, peak = 0, retreat = 0, drift = 0, sway = 0, load = 0, maxangle = 0;
    float final_error = 0;
    for (int ms = 0; ms <= release_ms + 4000; ++ms)
    {
        bool moving = ms >= 800 && ms < release_ms;
        command.linear_vel = moving ? sign * .299f : 0;
        // 0 保持至松杆后 2.4 秒，1 松杆即开始衰减，2 随轴速变号，3 持续至试验结束。
        float set = ms >= 800 && (mode == 3 || ms < release_ms + (mode == 1 ? 0 : 2400)) ? sign * mag : 0;
        if (mode == 2)
            set = mag * tanhf(speed / .06f);
        load += .001f * (set - load) / (moving ? .22f : .32f);
        angles[ms % 16] = pitch;
        rates[ms % 16] = rate;
        const int j = (ms / 2 * 2 + 16 - m.delay) % 16;
        const int count = lroundf(position * 4096 / (.0263f * 6.2831853f)),
                  w = lroundf(measured * 1000 / .0263f);
        const auto u = sim.step(angles[j] + rates[j] * (ms % 2) * .001f, rates[j], measured, 0, .001f,
                                command, 4.7f, {count, count, w, w});
        const auto ripple = [count](wheel::side s) {
            return wheel::speed_loop(s).step({}, 0, count, 1000, 4700).applied_mV;
        };
        const float cogging = (ripple(wheel::side::left) + ripple(wheel::side::right)) * .001f;
        voltage += .4f * ((u.left_V + u.right_V - cogging) * .5f - voltage);
        // 载荷对俯仰力矩和车身加速度作用不同，力矩耦合系数取 0.45 做扰动。
        const float accel = m.gravity * (pitch - .45f * load) -
                            m.motor * (voltage - m.drag * speed - m.friction * tanhf(speed / .025f));
        const float dv = m.body_accel * (pitch - load) - m.arm * accel;
        pitch += .001f * rate;
        rate += .001f * accel;
        position += .001f * speed;
        speed += .001f * dv;
        first += .5263f * (speed - first);
        measured += .5263f * (first - measured);
        maxangle = std::max(maxangle, fabsf(pitch));
        assert(maxangle < .5f);
        if (ms == release_ms)
            release = peak = position * sign;
        if (ms >= release_ms)
        {
            peak = std::max(peak, position * sign);
            retreat = std::max(retreat, peak - position * sign);
            if (ms > release_ms + 1000)
                drift = std::max(drift, fabsf(speed));
            if (ms > release_ms + 3100)
            {
                sway = std::max(sway, fabsf(speed));
                final_error = std::max(final_error, fabsf(u.motion.position_error));
            }
        }
    }
    if (mode == 0 && mag > .15f)
        assert(retreat < .055f);
    // 持续负载下位置误差是选权重的比较量，回归检查积分边界。
    assert(final_error <= balance::config{}.linear_integral_limit_m);
    printf("%d %d %.0f %.2f %.3f %.3f %.3f %.3f %.3f %.3f %.3f %d %.3f\n", id, mode, sign, mag, release * 1000,
           peak * 1000, retreat * 1000, position * sign * 1000, drift * 1000, sway * 1000,
           maxangle * 57.29578f, release_ms - 800, final_error * 1000);
}
static void check_linear_command()
{
    balance::init({});
    control::balance_command cmd;
    cmd.mode = control::balance_mode::BALANCE;
    auto step = [&]() { return balance::step(0, 0, 0, 0, .001f, cmd, {}); };
    cmd.linear_vel = .1f;
    step();
    step();
    // 头三拍只有第一个滤波样本传到参考末级，未触及加速度上限。
    const float first = .1f / 31.f;
    assert(fabsf(step().motion.reference - first * .026f * .026f * .026f) < 1e-11f);
    for(int i = 0; i < 400; ++i) step();
    assert(step().motion.reference > .095f);
    cmd.linear_vel = 0;
    assert(step().motion.braking);
    cmd.mode = control::balance_mode::OFF;
    const auto stopped = step();
    assert(stopped.left_ref == 0 && stopped.right_ref == 0);
    cmd.mode = control::balance_mode::BALANCE;
    cmd.yaw_rate = .5f;
    for(int i = 0; i < 100; ++i)
    {
        const auto turn = step();
        assert(turn.motion.reference == 0);
        assert(turn.left_ref == -turn.right_ref && turn.left_ref != 0);
    }
}

int main(int argc, char **)
{
    check_linear_command();
    puts("模型 载荷 方向 平衡角rad 松杆轮程mm 峰值mm 最大回退mm 净轮程mm 末三秒峰速mm每秒 末段峰速mm每秒 "
         "最大俯仰度 给杆ms 末段位置误差mm");
    // 无参数保留旧版对照的 72 行，主机回归另覆盖持续负载及短脉冲。
    const bool extended = argc > 1;
    for (int m = 0; m < 4; m++)
        for (int mode = 0; mode < (extended ? 4 : 3); mode++)
            for (float sign : {-1.f, 1.f})
                for (float load : {.0f, .08f, .16f})
                {
                    run(m, mode, sign, load);
                    if (extended)
                        run(m, mode, sign, load, 1380);
                }
}
