#include "control.h"

#include "action.h"
#include "balance.h"
#include "input.h"
#include "config.h"
#include "board.h"
#include "hw/wheel.h"
#include "hw/wheel_math.h"
#include "hw/sensor.h"
#include "leg.h"
#include "hw/battery.h"
#include "sys_time.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cmath>

namespace control
{
    namespace
    {
        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        status latest;
        bool maintenance = false;

        /**
         * @brief 检查反馈时间戳是否处于有效窗口
         *
         * @param[in] timestamp 反馈时间戳，单位 us
         * @param[in] now 当前时间，单位 us
         * @param[in] timeout 允许的反馈间隔，单位 us
         *
         * @return true 反馈有效且未超时
         * @return false 时间戳无效或反馈超时
         */
        bool fresh(uint64_t timestamp, uint64_t now, uint64_t timeout)
        {
            return timestamp != 0 && now >= timestamp && now - timestamp <= timeout;
        }

        /**
         * @brief 执行 1 ms 平衡循环和 10 ms 输入、动作更新
         */
        void task(void *)
        {
            const config::settings &settings = config::get();

            action::init();
            input_router::init();
            action::output actions;
            control_input input;

            uint32_t max_period_us = 0;
            uint64_t previous_us = sys_time::get_us_tick();
            uint64_t action_time_us = previous_us;
            uint64_t upright_since_us = 0;
            uint64_t supported_since_us = 0;
            uint64_t departure_us = 0, roll_start = 0;
            float departure_pitch = 0.0f;
            float toward_upright = 1.0f;
            uint64_t overspeed_since_us = 0;

            bool faulted = false;
            uint8_t stale_at_trip = 0;
            arm_state fault_reason = arm_state::tripped_sensor;
            bool was_enabled = false;
            wheel::feedback actuator{};

            while(true)
            {
                const uint64_t now = sys_time::get_us_tick();
                const uint32_t period_us = now - previous_us;
                max_period_us = std::max(max_period_us, period_us);
                const float dt = period_us * 1.0e-6f;
                previous_us = now;
                const bool timed_out = dt <= 0.0f || dt > 0.005f;
                const bool action_due = now - action_time_us >= 10000;
                if(action_due)
                {
                    const auto previous_source = input.source;
                    input_router::update(input);
                    if(previous_source != input.source && actions.current_mode != mode::STOP)
                    {
                        actions = action::stop();
                        was_enabled = false;
                    }
                }

                sensor::package snapshot;
                const bool imu_ready = sensor::get_package(snapshot);
                wheel::read_feedback(actuator);
                const leg::package legs = board::drive_servos ? leg::get() : leg::package{};
                const battery::state battery = battery::get();
                const uint64_t sampled_us = sys_time::get_us_tick();

                status next;
                next.timestamp_us = now;
                next.source = input.fresh ? input.source : input_source::NONE;
                next.max_period_us = max_period_us;
                feedback &measured = next.measured;
                measured.pitch_rad = snapshot.imu.angle[1];
                measured.pitch_rate = snapshot.imu.rate[1];
                measured.yaw_angle = snapshot.imu.angle[2];
                measured.yaw_rate = snapshot.imu.rate[2];
                measured.roll_angle = snapshot.imu.angle[0];
                // 与平均积分取同一装载帧。独立的 IMU/编码器看门狗仍检查原始完成时间。
                const bool coherent = actuator.load_us && actuator.load_us <= sampled_us+50 &&
                    sampled_us <= actuator.load_us+1500 && !actuator.faults;
                const auto speed = coherent ?
                    wheel::pair{actuator.left.speed_mrad_s,actuator.right.speed_mrad_s} :
                    wheel::forward_pair(snapshot.left_encoder.speed_mrad_s,snapshot.right_encoder.speed_mrad_s);
                const auto counts = coherent ? wheel::pair{actuator.left.count,actuator.right.count} :
                    wheel::forward_pair(snapshot.left_encoder.full_count,snapshot.right_encoder.full_count);
                measured.speed_m_s = (speed.left + speed.right) * 0.0005f * settings.balance.wheel_radius_m;
                measured.left_count = counts.left;
                measured.right_count = counts.right;
                measured.avg_leg_height = board::drive_servos ? legs.height_m : settings.balance.model_height_m;

                const uint8_t stale = (!imu_ready || !fresh(snapshot.imu.timestamp_us, sampled_us, 15000)) |
                    (!fresh(snapshot.left_encoder.timestamp_us, sampled_us, 5000) << 1) |
                    (!fresh(snapshot.right_encoder.timestamp_us, sampled_us, 5000) << 2);
                // 进入定点速度环前检查 IMU，浮点异常经取整后会丢失。
                const bool sensors_ready = stale == 0 && std::isfinite(measured.pitch_rad) &&
                    std::isfinite(measured.pitch_rate) && std::isfinite(measured.yaw_rate);

                const bool leg_ready = !board::drive_servos || (legs.left.valid && legs.right.valid &&
                    fresh(legs.left.timestamp_us, sampled_us, 100000) && fresh(legs.right.timestamp_us, sampled_us, 100000) &&
                    !legs.io_failed && legs.left.status_bits == 0 && legs.right.status_bits == 0);
                const bool input_ready = input.fresh &&
                    (sampled_us - input.timestamp_us) <= 250000;

                const bool upright_now = sensors_ready && !timed_out &&
                    fabsf(measured.pitch_rad - settings.balance.pitch_offset_rad) < settings.arm_pitch_rad;
                if(!upright_now){upright_since_us = 0;}
                else if(upright_since_us == 0){upright_since_us = now;}
                next.upright_ms = upright_now ?
                    std::min<uint64_t>((now - upright_since_us) / 1000, 100) : 0;
                // Fixed front plate and folded rear legs both support the body at about 29 degrees.
                const float pitch = measured.pitch_rad - settings.balance.pitch_offset_rad;
                const bool resting = !board::drive_servos && actions.current_mode == mode::STOP &&
                    sensors_ready && fabsf(pitch) >= 0.42f && fabsf(pitch) <= 0.57f &&
                    fabsf(measured.roll_angle) < 0.20f && fabsf(measured.pitch_rate) < 0.15f &&
                    fabsf(measured.speed_m_s) < 0.06f;
                if(!resting){supported_since_us = 0;}
                else if(!supported_since_us){supported_since_us = now;}
                const bool support_ready = supported_since_us && now - supported_since_us >= 100000;
                if(actions.current_mode != mode::BOOT){departure_us = 0;}
                if(departure_us)
                {
                    // Wheel acceleration biases accelerometer pitch while leaving the support.
                    departure_pitch += toward_upright * measured.pitch_rate * dt;
                    if(upright_now && fabsf(departure_pitch) < settings.arm_pitch_rad){departure_us = 0;}
                }
                // On lift-off the wheels can briefly exceed the stationary-support speed
                // while the gyro measures the body rotating back towards upright.
                const float departure_speed_limit = toward_upright * measured.pitch_rate > 1.0f ? 0.85f : 0.65f;
                const bool pitch_trip = departure_us ?
                    (departure_pitch < -0.61f || departure_pitch > settings.trip_pitch_rad || fabsf(measured.roll_angle) > 0.30f ||
                     fabsf(measured.speed_m_s) > departure_speed_limit || now - departure_us > 350000 ||
                     (now - departure_us > 150000 && departure_pitch < -0.44f)) :
                    fabsf(pitch) > settings.trip_pitch_rad;

                portENTER_CRITICAL(&lock);
                const bool configuring = maintenance;
                portEXIT_CRITICAL(&lock);
                const bool monitoring_pitch = was_enabled || actions.current_mode == mode::BOOT;
                const bool overspeed = !board::drive_servos && was_enabled &&
                    fabsf(actions.command.linear_vel) < 0.01f && fabsf(measured.speed_m_s) > 0.85f;
                if(!overspeed){overspeed_since_us = 0;}
                else if(!overspeed_since_us){overspeed_since_us = now;}
                const bool speed_trip = overspeed_since_us && now - overspeed_since_us >= 60000;
                const bool ready = !speed_trip && !configuring && input_ready && sensors_ready && leg_ready &&
                    battery.valid && !timed_out && !(monitoring_pitch && pitch_trip);
                next.can_arm = actions.current_mode == mode::STOP && ready && !battery.low && (next.upright_ms == 100 || support_ready);
                if(!ready && monitoring_pitch)
                {
                    stale_at_trip = stale;
                    faulted = true;
                    fault_reason = pitch_trip ? arm_state::tripped_pitch : arm_state::tripped_sensor;
                }

                // 后支撑挪车只接受上位机组合键。每段需重新按下，松开即撤使能。
                const bool roll_key = input.source == input_source::HOST &&
                    input.held == (buttons::SELECT | buttons::UP) && sampled_us-input.timestamp_us < 90000;
                if(action_due && roll_key && (input.pressed & buttons::UP) && support_ready && next.can_arm && !faulted)
                {
                    roll_start = now;
                }
                if(roll_start && (!roll_key || !ready || battery.low || pitch >= -0.42f || pitch <= -0.57f ||
                    fabsf(measured.roll_angle) >= 0.20f || fabsf(measured.pitch_rate) >= 0.50f ||
                    fabsf(measured.speed_m_s) >= 0.13f || now-roll_start >= 1600000))
                {
                    roll_start = 0;
                }
                if(action_due)
                {
                    const uint32_t tick_ms = (now - action_time_us) / 1000;
                    action_time_us = now;
                    if(actions.current_mode == mode::STOP && (input.pressed & buttons::LB))
                    {
                        // 启动预留和配置锁定共用锁，避免停止检查与起身请求交错。
                        portENTER_CRITICAL(&lock);
                        const bool can_start = next.can_arm && !maintenance && !(input.pressed & (buttons::START | buttons::RB));
                        if(can_start)
                        {
                            if(support_ready)
                            {
                                departure_us = now;
                                toward_upright = pitch < 0.0f ? 1.0f : -1.0f;
                                departure_pitch = -fabsf(pitch);
                            }
                            faulted = false;
                            latest.mode = mode::BOOT;
                        }
                        else{input.pressed &= ~buttons::LB;}
                        portEXIT_CRITICAL(&lock);
                    }
                    if(ready && !faulted)
                    {
                        actions = action::step(input, measured, legs, battery.low, tick_ms);
                    }
                }

                if(!ready || faulted)
                {
                    if(actions.current_mode != mode::STOP){actions = action::stop();}
                    actions.command = {};
                }

                const bool enable = ready && !faulted && !pitch_trip &&
                    actions.command.mode != balance_mode::OFF && (was_enabled || next.upright_ms == 100 || departure_us);
                balance::output voltage;
                if(enable)
                {
                    if(!board::drive_servos){actions.command.feedback_scale = departure_us ? 1.0f : 0.40f;}
                    // Advance the last 200 Hz pitch sample to this 1 kHz control tick.
                    const float age_s = std::min<uint64_t>(sampled_us - snapshot.imu.timestamp_us, 5000) * 1e-6f;
                    const float pitch_now = measured.pitch_rad + measured.pitch_rate * age_s;
                    const float limit_V = std::min(settings.motor.voltage_limit_V,
                        wheel::linear_limit_mV(battery.bus_mV) * 0.001f);
                    voltage = balance::step(measured.avg_leg_height, pitch_now, measured.pitch_rate,
                        measured.speed_m_s, measured.yaw_rate, dt, actions.command, limit_V,
                        {measured.left_count, measured.right_count, speed.left, speed.right, coherent ? actuator.voltage : wheel::drive_output{}});
                    actions.command.reset_reference = false;
                    if(!std::isfinite(voltage.requested_left_V) || !std::isfinite(voltage.requested_right_V))
                    {
                        faulted = true;
                        fault_reason = arm_state::tripped_sensor;
                        actions = action::stop();
                        balance::reset();
                        voltage = {};
                    }
                }
                else{balance::reset();}

                next.stale_sensors = faulted ? stale_at_trip : stale;
                if(roll_start)
                {
                    const auto &u=actuator.voltage;
                    const int32_t target=std::min<int32_t>(2200,(now-roll_start)/60);
                    // 后支撑挪车仅减慢弯内轮，满舵时内轮零速，外轮仍按原斜坡限速。
                    const int turn = lroundf(target * std::clamp(input.yaw / settings.max_yaw_rad_s, -1.0f, 1.0f));
                    voltage={u.left.applied_mV*.001f,u.right.applied_mV*.001f,
                             u.left.requested_mV*.001f,u.right.requested_mV*.001f,true,
                             target-std::max(0,turn),target+std::min(0,turn)};
                    next.can_arm=false;
                }
                next.enabled = (enable || roll_start) && !faulted;
                next.motion = voltage.motion;
                next.target_speed_m_s = (voltage.left_ref + voltage.right_ref) * 0.0005f * settings.balance.wheel_radius_m;
                next.command_linear_m_s = actions.command.linear_vel;
                next.command_yaw_rad_s = actions.command.yaw_rate;
                // 速度模式上报的是上一装载拍的实际分配，母线也取同一帧。
                next.bus_V = voltage.velocity && coherent && actuator.bus_mV > 0 ?
                    actuator.bus_mV * 0.001f : battery.voltage_V;
                next.requested_left_V = voltage.requested_left_V;
                next.requested_right_V = voltage.requested_right_V;
                next.left_voltage_V = voltage.left_V;
                next.right_voltage_V = voltage.right_V;
                next.mode = actions.current_mode;
                next.phase = departure_us && next.mode == mode::BOOT ? 2 : actions.phase;
                next.calibration_sent = legs.calibration_sent;

                if(faulted){next.state = fault_reason;}
                else if(!input_ready){next.state = arm_state::wait_input;}
                else if(!sensors_ready || !leg_ready){next.state = arm_state::wait_sensor;}
                else if(!battery.valid || battery.low){next.state = arm_state::low_battery;}
                else if(next.enabled){next.state = arm_state::active;}
                else if(actions.current_mode == mode::STOP){next.state = arm_state::stopped;}
                else if(!upright_now){next.state = arm_state::wait_pitch;}
                else{next.state = arm_state::arming;}

                // 将浮点转换移出屏蔽中断的配置互锁区，保留使能和状态发布的一致性。
                const bool velocity = voltage.velocity;
                const int32_t l = velocity ? voltage.left_ref : lroundf(voltage.left_V * 1000);
                const int32_t r = velocity ? voltage.right_ref : lroundf(voltage.right_V * 1000);
                portENTER_CRITICAL(&lock);
                next.can_arm = next.can_arm && next.mode == mode::STOP && !maintenance;
                if(maintenance){next.enabled = false;}
                if(next.enabled && velocity)
                {
                    wheel::set_velocity({l},{r},battery.bus_mV);
                }
                else wheel::set_target(l, r, next.enabled, battery.bus_mV);
                latest = next;
                portEXIT_CRITICAL(&lock);

                was_enabled = next.enabled && !roll_start;
                wheel::wait_tick();
            }
        }
    }

    /**
     * @brief 初始化平衡控制并启动控制任务
     *
     * @param[in] hardware_ready 控制所需硬件是否初始化成功
     *
     * @return true 控制任务已启动
     * @return false 硬件未就绪或任务创建失败
     */
    bool init(bool hardware_ready)
    {
        if(!hardware_ready)
        {
            latest.state = arm_state::init_failed;
            return false;
        }

        balance::init(config::get().balance);
        const bool started = xTaskCreatePinnedToCore(task, "control", 6144, nullptr, 24, nullptr, 0) == pdPASS;
        if(!started){latest.state = arm_state::init_failed;}
        return started;
    }

    /**
     * @brief 获取最新控制状态
     *
     * @return 控制任务最近一次发布的状态
     */
    status get_status()
    {
        portENTER_CRITICAL(&lock);
        const status snapshot = latest;
        portEXIT_CRITICAL(&lock);
        return snapshot;
    }

    /**
     * @brief 在小车停止时锁定控制，供参数保存和重启使用
     *
     * @return true 小车已停止并进入配置状态
     * @return false 小车尚未停止或仍在初始化
     */
    bool begin_configuration()
    {
        portENTER_CRITICAL(&lock);
        const bool stopped = latest.state != arm_state::preparing && !latest.enabled &&
            latest.mode == mode::STOP;
        if(stopped){maintenance = true;}
        portEXIT_CRITICAL(&lock);
        return stopped;
    }

    /**
     * @brief 解除配置锁定，允许响应新的启动请求
     */
    void end_configuration()
    {
        portENTER_CRITICAL(&lock);
        maintenance = false;
        portEXIT_CRITICAL(&lock);
    }
}
