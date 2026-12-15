#include "sim_drive.h"
#include "controller/control.h"
#include "controller/wheel_speed.h"
#include "controller/action.h"
#include "config.h"
#include "board.h"
#include "hw/sensor.h"
#include "hw/wheel.h"
#include "controller/leg.h"
#include "hw/aux_servo.h"
#include "hw/battery.h"
#include "hw/gamepad.h"
#include "controller/input.h"
#include "freertos/task.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>

namespace
{
    struct finished
    {
    };

    config::settings settings;
    uint64_t clock_us = 1000000;
    wheel::pair sampled{};
    uint32_t tick_ms = 0;
    void (*control_task)(void *) = nullptr;
    bool enabled = false;
    int32_t left_foc_mV = 0;
    int32_t right_foc_mV = 0;
    uint32_t pose_updates = 0;
    uint8_t leg_mode = 0;
    int fixed_lift = 0;
    uint32_t pose_before_trip = 0;
    control::remote_input input;
}

namespace config
{
    /**
     * @brief 提供测试配置
     *
     * @return 测试配置的只读引用
     */
    const settings &get()
    {
        return ::settings;
    }
}

namespace sys_time
{
    /**
     * @brief 获取测试时钟
     *
     * @return 测试时钟，单位 us
     */
    uint64_t get_us_tick()
    {
        return clock_us;
    }
}

namespace sensor
{
    /**
     * @brief 提供传感器快照并在指定时段注入超时、倾倒和异常角速度
     *
     * @param[out] out 传感器快照
     *
     * @return true 快照已生成
     */
    bool get_package(package &out)
    {
        out = {};
        out.imu.timestamp_us = clock_us;
        if((tick_ms >= 3500 && tick_ms < 3510) || tick_ms == 5050){out.imu.angle[1] = settings.trip_pitch_rad + 0.01f;}
        if(!board::drive_servos && tick_ms >= 6650){out.imu.angle[1] = -0.51f;}
        if(!board::drive_servos && settings.motor.left_wheel_direction == 1 && tick_ms >= 6830)
        {
            const uint32_t elapsed = std::min(128U, tick_ms - 6830);
            out.imu.angle[1] = -0.51f + elapsed * 0.004f;
            if(elapsed < 128){out.imu.rate[1] = 4.0f;}
            if(elapsed >= 40 && elapsed <= 50){out.left_encoder.speed_mrad_s = -53000;}
        }
        // 两侧越过实际倒伏角；在边界以内的快速摆动与轮速峰值不能判倒。
        if(!board::drive_servos && settings.motor.left_wheel_direction == -1 && tick_ms >= 6960)
        {
            out.imu.angle[1] = -0.70f;
        }
        if(!board::drive_servos && tick_ms >= 3850 && tick_ms < 3980)
        {
            out.imu.angle[1] = 0.51f;
            out.imu.rate[1] = tick_ms < 3910 ? 5.f : -5.f;
            out.left_encoder.speed_mrad_s = settings.motor.left_wheel_direction * 40000;
            out.right_encoder.speed_mrad_s = -settings.motor.right_wheel_direction * 40000;
        }
        if(!board::drive_servos && tick_ms >= 6650 && settings.motor.right_wheel_direction == 1)
        {
            out.imu.angle[1] = -out.imu.angle[1];
            out.imu.rate[1] = -out.imu.rate[1];
            out.left_encoder.speed_mrad_s = -out.left_encoder.speed_mrad_s;
        }
        if(!board::drive_servos && tick_ms >= 7230 && tick_ms < 7260)
        {
            out.left_encoder.speed_mrad_s = settings.motor.left_wheel_direction * 6000;
            out.right_encoder.speed_mrad_s = -settings.motor.right_wheel_direction * 6000;
        }
        if(!board::drive_servos && tick_ms >= 7280 && settings.motor.right_wheel_direction == -1)
        {
            out.imu.angle[1] = tick_ms < 7300 ? -0.23f : -0.45f;
            out.imu.rate[1] = -2.0f;
        }
        if(tick_ms >= 740 && tick_ms < 760){out.imu.timestamp_us -= 15001;}
        if(tick_ms == 4690){out.imu.rate[1] = NAN;}
        // Core 1 completes an encoder read after the cycle starts on core 0.
        if(tick_ms == 710){++clock_us;}
        out.left_encoder.timestamp_us = clock_us;
        out.right_encoder.timestamp_us = clock_us;
        if(tick_ms == 4000)
        {
            out.imu.rate[1] = 0.1f;
            out.left_encoder.speed_mrad_s = settings.motor.left_wheel_direction * 1000;
            out.right_encoder.speed_mrad_s = -settings.motor.right_wheel_direction * 2000;
        }
        sampled=wheel::forward_pair(out.left_encoder.speed_mrad_s,out.right_encoder.speed_mrad_s);
        return true;
    }
}

namespace wheel
{
    dual_drive drive;
    feedback last{};
    bool read_feedback(feedback &f)
    {
        f=last;
        f.load_us=clock_us;
        f.left.speed_mrad_s=sampled.left;
        f.right.speed_mrad_s=sampled.right;
        return true;
    }
    void wait_tick(){vTaskDelayUntil(nullptr,1);}
    void set_velocity(speed_target l, speed_target r, int32_t bus)
    {
        if(tick_ms >= 6770 && tick_ms < 6790)
        {
            assert(l.mrad_s >= 0 && l.mrad_s <= 2200 && r.mrad_s >= 0 && r.mrad_s <= 2200);
            if(tick_ms < 6780){assert(r.mrad_s == 0);}
            else{assert(l.mrad_s == 0);}
        }
        enabled=true;
        left_foc_mV=::settings.motor.left_wheel_direction*last.voltage.left.applied_mV;
        right_foc_mV=::settings.motor.right_wheel_direction*last.voltage.right.applied_mV;
        for(unsigned i=0; i<wheel::pi_khz; ++i)
        {
            last.voltage=drive.step({l,sampled.left,0},{r,sampled.right,0},1000/wheel::pi_khz,bus*18919/32768);
        }
    }
    /**
     * @brief 提供测试用的左右电机方向
     *
     * @return 左轮为正向、右轮为反向
     */
    pair forward_pair(int32_t left_raw, int32_t right_raw)
    {
        return {::settings.motor.left_wheel_direction * left_raw, -::settings.motor.right_wheel_direction * right_raw};
    }

    /**
     * @brief 记录控制任务的电机使能状态
     *
     * @param[in] left_mV 左轮目标电压，单位 mV
     * @param[in] right_mV 右轮目标电压，单位 mV
     * @param[in] active 是否使能输出
     */
    void set_target(int32_t left_mV, int32_t right_mV, bool active, int32_t)
    {
        assert(std::abs(left_mV) <= 4618 && std::abs(right_mV) <= 4618);
        drive.reset(); last={};
        enabled = active;
        left_foc_mV = ::settings.motor.left_wheel_direction * left_mV;
        right_foc_mV = ::settings.motor.right_wheel_direction * right_mV;
    }
}

namespace leg
{
    /**
     * @brief 提供有效的左右腿反馈
     *
     * @return 测试用腿部反馈
     */
    package get()
    {
        assert(board::drive_servos);
        package out;
        out.left.valid = true;
        out.right.valid = true;
        out.left.timestamp_us = clock_us;
        out.right.timestamp_us = clock_us;
        out.left.position_rad = 2088 * (6.28318530718f / 4096);
        out.right.position_rad = 2008 * (6.28318530718f / 4096);
        return out;
    }

    /**
     * @brief 替代测试中无需执行的舵机位置输出
     */
    void set_pose(int16_t, int16_t, uint16_t, uint8_t)
    {
        assert(board::drive_servos);
        pose_updates++;
    }

    /**
     * @brief 替代测试中的腿部 PID 状态复位
     */
    void reset()
    {
        assert(board::drive_servos);
    }

    /**
     * @brief 记录动作是否提交了腿部更新
     */
    void update(float, int8_t, int8_t, bool, uint32_t)
    {
        assert(board::drive_servos);
        pose_updates++;
    }

    /**
     * @brief 替代测试中无需执行的舵机模式切换
     */
    void nudge_fixed_pose(int16_t delta)
    {
        assert(!board::drive_servos);
        if(delta){assert(leg_mode == 1);}
        fixed_lift = delta ? fixed_lift + delta : 0;
        leg_mode = 1;
    }

    void set_mode(uint8_t mode)
    {
        assert(board::drive_servos || mode <= 1);
        leg_mode = mode;
    }

    /**
     * @brief 替代测试中无需执行的舵机中位校准
     */
    void calibrate_middle()
    {
        assert(board::drive_servos);
    }
}

namespace aux_servo
{
    /**
     * @brief 替代测试中无需执行的摄像头输出
     */
    void set_camera(uint16_t)
    {
        assert(board::drive_servos);
    }


}

namespace battery
{
    /**
     * @brief 提供电压正常的电池状态
     *
     * @return 有效且未低电的电池状态
     */
    state get()
    {
        return {8.0f, true, !board::drive_servos && tick_ms >= 6600 && tick_ms < 6640, 8000};
    }
}

namespace gamepad
{
    /**
     * @brief 提供测试用手柄连接状态
     *
     * @return true 已连接；false 未连接
     */
    bool connected()
    {
        return tick_ms < 6500;
    }

    /**
     * @brief 提供测试用遥控输入
     *
     * @param[out] out 遥控输入快照
     *
     * @return true 输入有效；false 输入无效
     */
    bool get(control::remote_input &out)
    {
        input.valid = tick_ms < 2600 || tick_ms >= 2920;
        input.stream_id = 1;
        input.timestamp_us = static_cast<uint32_t>(clock_us);
        out = input;
        return true;
    }
}

namespace host
{
    /**
     * @brief 模拟测试中没有上位机遥控输入
     *
     * @param[out] out 遥控输入快照
     *
     * @return false 无有效输入
     */
    bool get_input(control::remote_input &out)
    {
        out = {};
        out.valid = true;
        out.timestamp_us = clock_us;
        out.stream_id = 1;
        out.buttons = control::buttons::LB;
        if(tick_ms >= 6770)
        {
            out.press_count[12]=1;
            if(tick_ms < 6790)
            {
                out.buttons=control::buttons::SELECT | control::buttons::UP;
                out.axes[2] = tick_ms < 6780 ? 1.f : -1.f;
            }
        }
        if(tick_ms >= 7240)
        {
            out.press_count[9] = 1;
            out.buttons = tick_ms < 7260 ? control::buttons::RB : 0;
        }
        out.press_count[8] = tick_ms < 6550 ? 1 : tick_ms < 6800 ? 2 : 3;
        return true;
    }


}

/**
 * @brief 获取模拟的 RTOS 时钟
 *
 * @return 模拟时钟，单位 ms
 */
TickType_t xTaskGetTickCount()
{
    return tick_ms;
}

/**
 * @brief 记录控制任务入口供测试直接执行
 *
 * @param[in] task 控制任务入口
 * @param[in] priority 任务优先级
 * @param[in] core 任务核心
 *
 * @return pdPASS
 */
BaseType_t xTaskCreatePinnedToCore(
    void (*task)(void *), const char *, uint32_t, void *, int32_t priority, TaskHandle_t *, int32_t core)
{
    assert(priority == 24 && core == 0);
    control_task = task;
    return pdPASS;
}

/**
 * @brief 推进模拟时钟，注入按键和失联，并检查控制状态
 */
void vTaskDelayUntil(TickType_t *, TickType_t)
{
    const control::status current = control::get_status();
    assert(left_foc_mV == settings.motor.left_wheel_direction *
        static_cast<int32_t>(roundf(current.left_voltage_V * 1000)));
    assert(right_foc_mV == settings.motor.right_wheel_direction *
        static_cast<int32_t>(roundf(current.right_voltage_V * 1000)));

    tick_ms++;
    clock_us += tick_ms <= 100 ? 2000 : 1000;
    if(tick_ms == 20){assert(control::get_status().upright_ms >= 30);}
    if(tick_ms == 80){assert(control::get_status().upright_ms == 100);}
    if(tick_ms == 140)
    {
        assert(!enabled);
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 150){input.buttons = 0;}
    if(tick_ms == 400 && !board::drive_servos)
    {
        assert(enabled && current.mode == control::mode::BALANCE);
        assert(current.measured.avg_leg_height == settings.balance.model_height_m);
        input.press_count[3]++;
        input.buttons = control::buttons::Y | control::buttons::SELECT | control::buttons::UP;
    }
    if(tick_ms == 420 && !board::drive_servos)
    {
        assert(enabled && current.mode == control::mode::BALANCE);
        input.buttons = 0;
    }
    if(tick_ms == 700){assert(enabled);}
    if(tick_ms == 711){assert(enabled);}
    if(tick_ms == 741)
    {
        assert(!enabled && current.state == control::arm_state::tripped_sensor && current.stale_sensors == 1);
    }
    if(tick_ms == 940)
    {
        assert(!enabled); // 反馈恢复后不自动启动。
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 950){input.buttons = 0;}
    if(tick_ms == 1500)
    {
        assert(enabled);
        input.press_count[5]++;
        input.buttons = control::buttons::START;
    }
    if(tick_ms == 1510){input.buttons = 0;}
    if(tick_ms == 1520){assert(!enabled && control::begin_configuration());}
    if(tick_ms == 1540)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 1550){input.buttons = 0;}
    if(tick_ms == 1900)
    {
        assert(!enabled);
        control::end_configuration();
    }
    if(tick_ms == 1910)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 1920){input.buttons = 0;}
    if(tick_ms == 2500){assert(enabled);}
    // 只更新控制任务的时钟，模拟手柄长时间无新报告。
    if(tick_ms >= 2600){input.valid = false;}
    if(tick_ms == 2900){assert(!enabled);}
    if(tick_ms == 2930)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 2940){input.buttons = 0;}
    if(tick_ms == 3500)
    {
        assert(enabled);
        pose_before_trip = pose_updates;
        input.press_count[3]++;
        input.buttons = control::buttons::Y;
    }
    if(tick_ms == 3501)
    {
        assert(!enabled && pose_updates == pose_before_trip);
        const control::status state = control::get_status();
        assert(state.state == control::arm_state::tripped_pitch);
        assert(state.mode == control::mode::STOP && state.phase == 0);
    }
    if(tick_ms == 3510){input.buttons = 0;}
    if(tick_ms == 3540)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 3550){input.buttons = 0;}
    if(tick_ms == 3560){assert(!enabled && control::get_status().mode == control::mode::STOP);}
    if(tick_ms == 3630)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 3640){input.buttons = 0;}
    if(tick_ms == 3970 && !board::drive_servos)
    {
        assert(enabled && fabsf(current.measured.speed_m_s)>1.f);
    }
    if(tick_ms == 4100){assert(enabled);}
    if(tick_ms == 4001)
    {
        assert(fabsf(current.measured.speed_m_s - settings.balance.wheel_radius_m * 1.5f) < 1e-7f);
        assert(current.left_voltage_V != 0 && current.right_voltage_V != 0);
    }
    if(tick_ms == 4110)
    {
        clock_us += 7000;
        pose_before_trip = pose_updates;
    }
    if(tick_ms == 4111)
    {
        assert(!enabled && pose_updates == pose_before_trip);
        assert(control::get_status().state == control::arm_state::tripped_sensor);
    }
    if(tick_ms == 4200){assert(!enabled);}
    if(tick_ms == 4240)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 4250){input.buttons = 0;}
    if(tick_ms == 4690){assert(enabled);}
    if(tick_ms == 4691)
    {
        const control::status state = control::get_status();
        assert(!enabled && state.state == control::arm_state::tripped_sensor);
        assert(state.mode == control::mode::STOP && state.phase == 0);
        assert(state.left_voltage_V == 0 && state.right_voltage_V == 0);
    }
    if(tick_ms == 5000)
    {
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 5010){input.buttons = 0;}
    if(tick_ms == 5050){assert(current.mode == control::mode::BOOT && enabled == !board::drive_servos);}
    if(tick_ms == 5051){assert(control::get_status().state == control::arm_state::tripped_pitch);}
    if(tick_ms == 5700)
    {
        assert(!enabled && current.mode == control::mode::STOP && current.can_arm);
        input.press_count[8]++;
        input.buttons = control::buttons::LB;
    }
    if(tick_ms == 5710){input.buttons = 0;}
    if(tick_ms == 6490){assert(enabled && !current.can_arm);}
    if(tick_ms == 6530)
    {
        assert(!enabled && current.mode == control::mode::STOP && current.can_arm);
        assert(current.source == control::input_source::HOST);
        if(board::drive_servos){throw finished{};}
    }
    if(tick_ms == 6599){assert(enabled && current.mode == control::mode::BOOT);}
    if(tick_ms == 6620)
    {
        assert(!enabled && current.mode == control::mode::STOP && !current.can_arm);
        assert(current.state == control::arm_state::low_battery);
    }
    if(tick_ms == 6680){assert(!current.can_arm);}
    if(tick_ms == 6770){assert(current.can_arm && !current.enabled && !current.upright_ms);}
    if(tick_ms == 6785)
    {
        // 只允许后支撑，前支撑不能点动。挪车期间不能起身或写配置。
        assert(enabled == (settings.motor.right_wheel_direction == -1));
        if(enabled){assert(!current.can_arm && !control::begin_configuration());}
    }
    if(tick_ms == 6799){assert(!enabled);}
    if(tick_ms == 6850)
    {
        assert(enabled && current.phase == 2 && current.mode == control::mode::BOOT);
        assert(fabsf(current.left_voltage_V) <= settings.motor.voltage_limit_V);
    }
    if(tick_ms == 6970)
    {
        if(settings.motor.left_wheel_direction == 1){assert(enabled && current.mode == control::mode::BOOT);}
        else
        {
            assert(!enabled && current.mode == control::mode::STOP && current.state == control::arm_state::tripped_pitch);
            throw finished{};
        }
    }
    if(tick_ms == 7240)
    {
        assert(enabled && current.mode == control::mode::BALANCE);
        input.buttons = 0;
    }
    if(tick_ms == 7259)
    {
        assert(enabled && current.mode == control::mode::SIT && current.phase == 0);
    }
    if(tick_ms == 7272)
    {
        assert(enabled && current.mode == control::mode::SIT);
        assert(fabsf(current.left_voltage_V - 1.85f) < 1e-6f);
        assert(current.left_voltage_V == current.right_voltage_V);
    }
    if(tick_ms == 7295 && settings.motor.right_wheel_direction == -1)
    {
        assert(enabled && current.left_voltage_V < 0 && current.right_voltage_V < 0);
    }
    if(tick_ms == 7320 && settings.motor.right_wheel_direction == -1)
    {
        assert(!enabled && current.mode == control::mode::STOP);
        throw finished{};
    }
    if(tick_ms == 7920)
    {
        assert(enabled && current.mode == control::mode::BALANCE);
        throw finished{};
    }
}

/**
 * @brief 验证真实控制任务的故障停机、手动重启和配置锁定
 *
 * @return 0 全部断言通过
 */
int32_t main()
{
    if(!board::drive_servos)
    {
        balance::init(settings.balance);
        sim_drive sim;
        control::balance_command hold;
        hold.mode = control::balance_mode::BALANCE;
        hold.yaw_feedback = true;
        const auto at = [&](int32_t left, int32_t right) {
            return sim.step(0.048f, 0, 0, 0, 0, 0.001f, hold, 3.85f, {left, right});
        };
        const auto ripple = [](wheel::side side, int32_t count) {
            return wheel::speed_loop(side).step({0}, 0, count, 1000, 3850).applied_mV;
        };
        auto output = at(8500, -4200);
        assert(lroundf(output.left_V * 1000) == ripple(wheel::side::left, 8500));
        assert(lroundf(output.right_V * 1000) == ripple(wheel::side::right, -4200));
        output = at(7500, -5200);
        assert(lroundf(output.left_V * 1000) < ripple(wheel::side::left, 7500));
        assert(lroundf(output.right_V * 1000) < ripple(wheel::side::right, -5200));
        sim.reset();
        at(8500, -4200);
        output = at(8200, -3900);
        assert(lroundf(output.left_V * 1000) > ripple(wheel::side::left, 8200));
        assert(lroundf(output.right_V * 1000) < ripple(wheel::side::right, -3900));

        // 验证起身交接前后的偏航阻尼方向，以及俯仰饱和时仍有两轮压差。
        for(float yaw : {-1.0f, 1.0f})
        {
            hold.mode = control::balance_mode::RECOVER;
            sim.reset();
            output = sim.step(0.048f, 0, 0, 0, yaw, 0.001f, hold, 3.85f);
            assert((output.left_V - output.right_V) * yaw > 0);
            hold.mode = control::balance_mode::BALANCE;
            output = sim.step(0.048f, 0.42f, 1.8f, 0, yaw, 0.001f, hold, 3.85f);
            assert((output.left_V - output.right_V) * yaw > 0);
            assert(fabsf(output.left_V) <= 3.85f && fabsf(output.right_V) <= 3.85f);
        }
        sim.reset();
        output = at(12, 34);
        assert(lroundf(output.left_V * 1000) == ripple(wheel::side::left, 12));
        assert(lroundf(output.right_V * 1000) == ripple(wheel::side::right, 34));
        output = sim.step(0.048f, 0, 0, 0, 0, 0.001f, hold, 3.85f, {12, 34, 3000, -3000});
        assert(output.left_V < -0.3f && output.right_V > 0.3f);

        // 取实测后支撑离地过程，前支撑镜像。只在首次进入稳态时开放摇杆。
        for(float sign : {-1.0f, 1.0f})
        {
            using namespace control;
            action::init();
            control_input input{};
            input.pressed = buttons::LB;
            action::step(input, {}, {}, false, 10);
            assert(leg_mode == 1 && fixed_lift == 0);
            feedback sample{};
            sample.pitch_rad = sign * 0.419f;
            sample.pitch_rate = -sign * 3.238f;
            sample.speed_m_s = sign * 0.440f;
            auto step = action::step({}, sample, {}, false, 10);
            assert(step.command.mode == balance_mode::RECOVER);
            sample.pitch_rad = sign * 0.372f;
            sample.pitch_rate = -sign * 2.5f;
            step = action::step({}, sample, {}, false, 10);
            assert(step.command.mode == balance_mode::RECOVER);
            sample.pitch_rad = sign * 0.40f;
            sample.pitch_rate = -sign * 3.356f;
            step = action::step({}, sample, {}, false, 10);
            assert(step.current_mode == mode::BOOT);
            assert(step.command.mode == (sign < 0 ? balance_mode::BALANCE : balance_mode::RECOVER));
            sample.pitch_rad = sign * 0.305f;
            step = action::step({}, sample, {}, false, 10);
            assert(step.current_mode == mode::BOOT && step.command.mode == balance_mode::BALANCE);
            assert(!step.command.linear_feedback);
            sample = {};
            sample.speed_m_s = sign * 0.4f;
            for(int i = 0; i < 22; ++i){step = action::step({}, sample, {}, false, 10);}
            assert(step.current_mode == mode::BOOT && fixed_lift == 90);
            for(int i = 0; i < 20; ++i){step = action::step({}, {}, {}, false, 10);}
            assert(step.current_mode == mode::BALANCE && !step.command.reset_reference);
            assert(step.command.linear_feedback);
            assert(fixed_lift == 90);
            action::stop();
            assert(leg_mode == 0);

            action::step(input, {}, {}, false, 10);
            // 过中位后轮速可以二次增大。只能在真正收住后交接位置。
            for(int i = 0; i < 65; ++i)
            {
                sample.pitch_rad = sign * (i<20 ? -0.12f : -0.25f);
                sample.speed_m_s = sign * (i<20 ? 0.54f : i<50 ? 0.72f : 0.43f);
                step = action::step({}, sample, {}, false, 10);
                assert(step.current_mode == mode::BOOT && !step.command.linear_feedback);
            }
            for(int i = 0; i < 15; ++i){step = action::step({}, {}, {}, false, 10);}
            assert(step.current_mode == mode::BALANCE);
            action::stop();
        }
    }
    assert(!control::begin_configuration()); // 启动校准期间不能重启保存。
    settings.balance.model_height_m = 0.050f;
    const int8_t directions[] = {-1, 1};
    for(int8_t left : directions)
    {
        for(int8_t right : directions)
        {
            settings.motor.left_wheel_direction = left;
            settings.motor.right_wheel_direction = right;
            clock_us = 1000000;
            tick_ms = 0;
            pose_updates = 0;
            pose_before_trip = 0;
            input = {};

            assert(control::init());
            try
            {
                control_task(nullptr);
            }
            catch(const finished &)
            {
            }
            assert(!enabled || (!board::drive_servos && left == 1 && tick_ms == 7920));
        }
    }
    puts("safety tests passed: wheel directions, elapsed time, stale IMU, rearm, config lock, input loss, pitch, deadline, voltage limit");
}
