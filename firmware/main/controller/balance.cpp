#include "balance.h"
#include "wheel_speed.h"
#include "board.h"

#include <algorithm>
#include <cmath>
#include <stdint.h>

namespace balance
{
    namespace
    {
        config settings;
        float gain[2][6] = {};
        float linear_integral_m = 0.0f;
        float yaw_integral_rad = 0.0f;
        float linear_reference = 0.0f;
        float yaw_reference = 0.0f;

        // 500 Hz 采样及片内低通相对轮速的对齐时间。
        constexpr unsigned rate_ticks = 4;
        constexpr float rate_delay = rate_ticks * 0.001f;

        struct ground_state
        {
            wheel_feedback origin{};
            bool initialized = false;
            float position_target = 0.0f;
            float heading_error = 0.0f;
            bool braking = false;
            float speed_history[rate_ticks]{};
            unsigned history_index = 0;
            float body_speed = 0.0f;
            float equilibrium = 0.0f;
            float first_speed = 0.0f, second_speed = 0.0f;
            float last_wheel_yaw = 0.0f;
        };
        ground_state ground;

        /**
         * @brief 在模型的有效质心高度范围内计算反馈增益
         *
         * @param[in] height_m 质心到轮轴的距离，单位 m
         */
        void update_gain(float height_m)
        {
            const float height = std::clamp(height_m, settings.height_min_m, settings.height_max_m);
            for(uint32_t side = 0; side < 2; side++)
            {
                for(uint32_t i = 0; i < 6; i++)
                {
                    const float *poly = settings.gain_poly[side][i];
                    gain[side][i] = ((poly[0] * height + poly[1]) * height + poly[2]) *
                        height + poly[3];
                }
            }
        }

        // 固定腿姿的地面模型中，轴速加上 0.073 m × 俯仰角速度近似为车身速度。
        float estimate_pitch_rate(float tilt, float rate, float speed, float dt, wheel_feedback counts)
        {
            auto &g = ground;
            if(!g.initialized)
            {
                g.origin = counts;
                g.body_speed = speed + 0.073f * rate;
                std::fill_n(g.speed_history, rate_ticks, speed);
                g.braking = true;
                g.initialized = true;
            }

            const float past_speed = g.speed_history[g.history_index];
            g.speed_history[g.history_index] = speed;
            g.history_index = (g.history_index + 1) % rate_ticks;
            // v' = 5.2 (倾角 - 平衡角)，把拖线、姿态偏差等慢扰动并入平衡角。
            // 用相位对齐后的车身速度校正两个状态，误差极点均为 -9 rad/s。
            const float body_accel = 5.2f * (tilt - g.equilibrium);
            const float measured_speed = past_speed + 0.073f * rate + rate_delay * body_accel;
            const float innovation = measured_speed - g.body_speed;
            constexpr float pole = 9.0f;
            g.body_speed += dt * (body_accel + 2.0f * pole * innovation);
            g.equilibrium = std::clamp(g.equilibrium - dt * (pole*pole/5.2f) * innovation, -0.21f, 0.21f);
            // 延迟轮速只参与低带宽状态校正。由当前轮速重建角速度，去掉快环里的 12 ms 回授。
            return (g.body_speed - speed) / 0.073f;
        }

        struct motion_reference { float pitch, rate, wheel_speed; };

        // 由同一条车身速度曲线求倾角、角速度和轮速，保留起步与制动时的反向轮程。
        motion_reference reference_for(float target, float dt)
        {
            auto &g = ground;
            // 同一参考曲线给出车身速度、角度与角速度，避免摇杆阶跃直接产生轮速尖峰。
            constexpr float w=26.f;
            const float first=std::clamp(w*(target-g.first_speed),-1.40f,1.40f);
            const float second=w*(g.first_speed-g.second_speed);
            const float acceleration=w*(g.second_speed-linear_reference);
            const float rate=w*(second-acceleration)/5.2f;
            const float wheel=linear_reference-.073f*rate;
            g.first_speed+=first*dt;
            g.second_speed+=second*dt;
            linear_reference+=acceleration*dt;
            return {acceleration/5.2f,rate,wheel};
        }

        output ground_step(float pitch, float rate, float speed, float yaw_rate, float dt,
            const control::balance_command &command, wheel_feedback counts)
        {
            auto &g = ground;
            const float tilt = pitch - settings.pitch_offset_rad;
            const auto &u = counts.voltage;
            const float pitch_rate = estimate_pitch_rate(tilt, rate, speed, dt, counts);
            const float angle = tilt - (command.linear_feedback ? 1.f : .90f)*g.equilibrium + 0.003f*pitch_rate;
            const float target = command.linear_vel;
            const auto ref = reference_for(target, dt);
            const float metres_per_count = settings.wheel_radius_m * (6.28318530718f / 4096.0f);
            const float left = (counts.left - g.origin.left) * metres_per_count;
            const float right = (counts.right - g.origin.right) * metres_per_count;
            const float distance = (left + right) * 0.5f;
            // 位置误差就是 LQI 的速度误差积分。停车后参考速度自然归零，
            // 不再按多组阈值重复重设位置原点。
            const float pos_limit = settings.linear_integral_limit_m;
            const bool saturated = u.left.saturated() || u.right.saturated();
            if(!command.linear_feedback){g.position_target = distance;}
            else if(!saturated || (g.position_target-distance)*ref.wheel_speed < 0)
            {
                g.position_target += dt*ref.wheel_speed;
            }
            const float position_error = std::clamp(g.position_target-distance,-pos_limit,pos_limit);
            g.position_target = distance+position_error;
            g.braking = target == 0.f && fabsf(linear_reference) > .01f;
            // 固定腿姿，含轮速 PI 积分电压的五状态反馈，输出轮缘线速度 (m/s)。
            const float integral = (u.left.integral_mV + u.right.integral_mV) * 0.0005f;
            // 车身低频速度补偿摩擦引起的往复运动，起身时额外轮速限制在 ±0.06 m/s。
            const float damping = 1.20f * std::clamp(g.body_speed - linear_reference, -0.05f, 0.05f);
            const float common = ref.wheel_speed + damping + wheel::pitch_gain * (angle - ref.pitch) +
                wheel::rate_gain * (pitch_rate - ref.rate) + wheel::speed_gain * (speed - ref.wheel_speed) -
                wheel::position_gain * position_error + wheel::integral_gain * integral;

            // 以航向误差积分消除两轮差动偏置，静止时不积分陀螺零偏。
            const float wheel_yaw = (right-left)/0.1142f;
            const float dyaw = wheel_yaw-g.last_wheel_yaw;
            g.last_wheel_yaw = wheel_yaw;
            const float yaw = command.yaw_feedback ? command.yaw_rate : 0.f;
            const float blend = .75f*std::min(1.f, 12.f*(fabsf(yaw)+fabsf(yaw_rate)));
            const float delta = yaw*dt - dyaw - blend*(yaw_rate*dt-dyaw);
            if(!saturated || g.heading_error*delta<0)
            {
                const float limit = settings.yaw_integral_limit_rad;
                g.heading_error = std::clamp(g.heading_error+delta,-limit,limit);
            }
            const float turn = command.yaw_feedback ?
                .0571f*yaw + .035f*(yaw-yaw_rate) + .16f*g.heading_error : 0.f;
            const float to_mrad_s = 1000.0f / settings.wheel_radius_m;
            const float forward = std::clamp(common, -0.85f, 0.85f);
            output result{u.left.applied_mV * 0.001f, u.right.applied_mV * 0.001f,
                u.left.requested_mV * 0.001f, u.right.requested_mV * 0.001f, true,
                int32_t(lroundf(std::clamp(forward-turn,-0.95f,0.95f)*to_mrad_s)),
                int32_t(lroundf(std::clamp(forward+turn,-0.95f,0.95f)*to_mrad_s))};
            result.motion = {g.body_speed, g.equilibrium, position_error, linear_reference, integral, g.braking};
            return result;
        }

    }

    /**
     * @brief 初始化平衡配置、参考值和积分状态
     *
     * @param[in] next_settings 平衡配置
     */
    void init(const config &next_settings)
    {
        settings = next_settings;
        reset();
    }

    /**
     * @brief 清空线速度与偏航角速度参考值及误差积分
     */
    void reset()
    {
        linear_integral_m = 0.0f;
        yaw_integral_rad = 0.0f;
        ground = {};
        linear_reference = yaw_reference = 0.0f;
    }

    /**
     * @brief 固定腿平衡使用双轮速度环，轮腿与起身恢复使用电压反馈
     *
     * @param[in] height_m 质心到轮轴的距离，单位 m
     * @param[in] pitch_rad 俯仰角，单位 rad
     * @param[in] pitch_rate_rad_s 俯仰角速度，单位 rad/s
     * @param[in] linear_speed_m_s 平均轮线速度，单位 m/s
     * @param[in] yaw_rate_rad_s 偏航角速度，单位 rad/s
     * @param[in] dt_s 控制周期，单位 s
     * @param[in] command 本周期平衡指令
     * @param[in] voltage_limit_V 单轮电压上限，单位 V
     * @param[in] counts 车体前向为正的绝对计数与轮速
     *
     * @return 各轮的限幅电压和原始请求，单位 V
     */
    output step(float height_m, float pitch_rad, float pitch_rate_rad_s,
        float linear_speed_m_s, float yaw_rate_rad_s, float dt_s,
        const control::balance_command &command, float voltage_limit_V, wheel_feedback counts)
    {
        if(command.mode == control::balance_mode::OFF)
        {
            reset();
            return {};
        }

        if(command.reset_reference){reset();}

        if(!board::drive_servos && (command.mode == control::balance_mode::RECOVER || command.mode == control::balance_mode::PARK))
        {
            // 轮速反馈克服电机拖曳，积分状态用于避免离地预加载。共模与差动均为 m/s。
            const auto &u=counts.voltage;
            const float integral=(u.left.integral_mV+u.right.integral_mV)*.0005f;
            float common, turn;
            if(command.mode==control::balance_mode::RECOVER)
            {
                const float pitch=pitch_rad-settings.pitch_offset_rad;
                common=.862f*linear_speed_m_s-.061f*integral+
                    command.recover_blend*command.feedback_scale*(2.124f*pitch+.144f*pitch_rate_rad_s);
                turn=.046f*command.recover_blend*yaw_rate_rad_s;
            }
            else
            {
                const float rear_rate=std::clamp(6.f*(pitch_rad+.46f),.7f,2.1f);
                common=.788f*linear_speed_m_s-.061f*integral+
                    .282f*(pitch_rad-command.park_start_pitch)+.055f*(pitch_rate_rad_s+rear_rate);
                turn=.047f*yaw_rate_rad_s;
            }
            const float scale=1000.f/settings.wheel_radius_m;
            return {u.left.applied_mV*.001f,u.right.applied_mV*.001f,
                u.left.requested_mV*.001f,u.right.requested_mV*.001f,true,
                int32_t(lroundf(scale*(common+turn))),int32_t(lroundf(scale*(common-turn)))};
        }
        if(command.mode == control::balance_mode::PARK)
        {
            // 1 kHz 跟踪后靠角速度，接近支撑时减速。动作层负责接触判定和撤使能。
            const float rear_rate = std::clamp(6.0f * (pitch_rad + 0.46f), 0.7f, 2.1f);
            const float gravity = 4.62f * (pitch_rad - command.park_start_pitch);
            const float braking = 0.90f * (pitch_rate_rad_s + rear_rate) - 1.20f * linear_speed_m_s;
            const float common = std::clamp(gravity + braking, -3.54f, 1.85f);
            const float yaw = std::clamp(0.77f * yaw_rate_rad_s, -0.92f, 0.92f);
            return {std::clamp(common + yaw, -voltage_limit_V, voltage_limit_V),
                std::clamp(common - yaw, -voltage_limit_V, voltage_limit_V), common + yaw, common - yaw};
        }

        if(command.mode == control::balance_mode::DIRECT)
        {
            reset();
            return {std::clamp(command.direct_left_V, -voltage_limit_V, voltage_limit_V),
                std::clamp(command.direct_right_V, -voltage_limit_V, voltage_limit_V),
                command.direct_left_V, command.direct_right_V};
        }

        if(!board::drive_servos && command.mode == control::balance_mode::BALANCE)
        {
            return ground_step(pitch_rad, pitch_rate_rad_s, linear_speed_m_s, yaw_rate_rad_s,
                dt_s, command, counts);
        }
        update_gain(height_m);
        const float alpha = dt_s / (settings.reference_filter_s + dt_s);
        linear_reference += alpha * (command.linear_vel - linear_reference);
        yaw_reference += alpha * (command.yaw_rate - yaw_reference);

        const bool recovering = command.mode == control::balance_mode::RECOVER;
        float linear_error = command.linear_feedback && !recovering ?
            linear_speed_m_s - linear_reference : 0.0f;
        float yaw_error = command.yaw_feedback && !recovering ?
            yaw_rate_rad_s - yaw_reference : 0.0f;

        const float old_linear = linear_integral_m;
        const float old_yaw = yaw_integral_rad;
        if(recovering)
        {
            linear_integral_m = 0.0f;
            yaw_integral_rad = 0.0f;
        }
        else
        {
            linear_integral_m = std::clamp(old_linear - linear_error * dt_s,
                -settings.linear_integral_limit_m, settings.linear_integral_limit_m);
            yaw_integral_rad = command.yaw_feedback ? std::clamp(old_yaw - yaw_error * dt_s,
                -settings.yaw_integral_limit_rad, settings.yaw_integral_limit_rad) : 0.0f;
        }
        const float feedback[6] =
        {
            pitch_rad - settings.pitch_offset_rad, pitch_rate_rad_s, linear_error, yaw_error,
            command.linear_feedback ? linear_integral_m : 0.0f,
            command.yaw_feedback ? yaw_integral_rad : 0.0f
        };

        float requested[2] = {};
        float volts[2] = {};
        const float scale = settings.voltage_scale * command.feedback_scale *
            (recovering ? command.recover_blend : 1.0f);
        bool saturated = false;
        for(uint32_t side = 0; side < 2; side++)
        {
            for(uint32_t i = 0; i < 6; i++){volts[side] += gain[side][i] * feedback[i];}
            volts[side] *= scale;
            requested[side] = volts[side];
            saturated = saturated || fabsf(volts[side]) > voltage_limit_V;
            volts[side] = std::clamp(volts[side], -voltage_limit_V, voltage_limit_V);
        }

        if(!board::drive_servos && recovering)
        {
            const float damping = std::clamp(0.75f * yaw_rate_rad_s, -0.65f, 0.65f) * command.recover_blend;
            requested[0] += damping;
            requested[1] -= damping;
            volts[0] = std::clamp(volts[0] + damping, -voltage_limit_V, voltage_limit_V);
            volts[1] = std::clamp(volts[1] - damping, -voltage_limit_V, voltage_limit_V);
        }

        // 饱和时只接受减少饱和程度的积分，避免长期积累恢复冲击。
        if(board::drive_servos && saturated)
        {
            if(fabsf(linear_integral_m) > fabsf(old_linear)){linear_integral_m = old_linear;}
            if(fabsf(yaw_integral_rad) > fabsf(old_yaw)){yaw_integral_rad = old_yaw;}
        }

        return {volts[0], volts[1], requested[0], requested[1]};
    }
}
