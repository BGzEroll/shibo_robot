#include "balance.h"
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

        struct ground_state
        {
            wheel_counts origin{};
            bool initialized = false;
            float position_target = 0.0f;
            float heading_target = 0.0f;
            float previous_command = 0.0f;
            bool braking = false;
            float speed_history[10]{};
            unsigned history_index = 0;
            float common_voltage = 0.0f;
            float pitch_acceleration = 0.0f;
            float body_speed = 0.0f;
            float pitch_dc = 0.0f;
            float first_speed = 0.0f, second_speed = 0.0f, filtered_stick = 0.0f;
            float rest_weight = 0.0f, quiet_time = 0.0f;
            float heading = 0.0f, last_wheel_yaw = 0.0f;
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
        float estimate_pitch_rate(float tilt, float rate, float speed, float dt, wheel_counts counts)
        {
            auto &g = ground;
            if(!g.initialized)
            {
                g.origin = counts;
                g.body_speed = speed + 0.073f * rate;
                // 起身交接时，两轮通常仍在后退，按当下姿态接入参考曲线。
                constexpr float bandwidth = 26.0f;
                linear_reference = g.body_speed;
                const float acceleration = 5.2f * tilt;
                g.second_speed = linear_reference + acceleration / bandwidth;
                g.first_speed = g.second_speed + (acceleration + 5.2f * rate / bandwidth) / bandwidth;
                g.pitch_dc = tilt;
                std::fill_n(g.speed_history, 10, speed);
                g.braking = true;
                g.initialized = true;
            }

            const float past_speed = g.speed_history[g.history_index];
            g.speed_history[g.history_index] = speed;
            g.history_index = (g.history_index + 1) % 10;
            const float accel = 186.0f * tilt - 44.5f * (g.common_voltage - 2.2f * speed);
            g.pitch_acceleration += dt / (0.0045f + dt) * (accel - g.pitch_acceleration);
            g.pitch_dc += dt / (0.80f + dt) * (tilt - g.pitch_dc);
            const float body_accel = 5.2f * (tilt - g.pitch_dc);
            const float measured_speed = past_speed + 0.073f * rate + 0.010f * body_accel;
            g.body_speed += dt * (body_accel + (measured_speed - g.body_speed) / 0.060f);
            const float model_rate = rate + 0.0095f * g.pitch_acceleration;
            const float encoder_rate = rate + (0.010f * body_accel + past_speed - speed) / 0.083f;
            return 0.60f * model_rate + 0.40f * encoder_rate;
        }

        struct motion_reference { float pitch, rate, wheel_speed, voltage; };

        // 由同一条车身速度曲线求倾角、角速度和轮速，保留起步与制动时的反向轮程。
        motion_reference reference_for(float target, float dt)
        {
            auto &g = ground;
            const float stick_rate = (target - g.filtered_stick) / 0.042f;
            g.filtered_stick += dt * stick_rate;
            const float preview = target == 0.0f ? 0.0f : std::clamp(0.115f * stick_rate, -0.14f, 0.14f);
            const float slew = std::min(1.80f, 1.00f + 2.4f * std::max(fabsf(target), fabsf(linear_reference)));
            constexpr float bandwidth = 26.0f;
            const float first = std::clamp(bandwidth * (target + preview - g.first_speed), -slew, slew);
            const float second = bandwidth * (g.first_speed - g.second_speed);
            const float acceleration = bandwidth * (g.second_speed - linear_reference);
            const float jerk = bandwidth * (second - acceleration);
            const float snap = bandwidth * (bandwidth * (first - second) - jerk);
            g.first_speed += dt * first;
            g.second_speed += dt * second;
            const float target_pitch = acceleration / 5.2f;
            const float target_rate = jerk / 5.2f;
            const float wheel_speed = linear_reference - 0.066f * target_rate;
            linear_reference += dt * acceleration;
            return {target_pitch, target_rate, wheel_speed,
                2.2f * wheel_speed + (186.0f * target_pitch - snap / 5.2f) / 44.5f};
        }

        output ground_step(float pitch, float rate, float speed, float yaw_rate, float dt,
            const control::balance_command &command, float limit, wheel_counts counts)
        {
            auto &g = ground;
            const float tilt = pitch - settings.pitch_offset_rad;
            const float pitch_rate = estimate_pitch_rate(tilt, rate, speed, dt, counts);
            const float angle = tilt + 0.0075f * pitch_rate;
            const float target = command.linear_vel;
            const auto ref = reference_for(target, dt);
            const float metres_per_count = settings.wheel_radius_m * (6.28318530718f / 4096.0f);
            const float left = (counts.left - g.origin.left) * metres_per_count;
            const float right = (counts.right - g.origin.right) * metres_per_count;
            const float distance = (left + right) * 0.5f;
            const float old_target = g.position_target;
            const float pos_limit = settings.linear_integral_limit_m;
            g.position_target = std::clamp(g.position_target, distance - pos_limit, distance + pos_limit);
            g.position_target += ref.wheel_speed * dt;
            if(target != 0.0f)
            {
                g.braking = false;
                g.position_target += 2.0f * dt * (distance - g.position_target);
            }
            else if(g.previous_command != 0.0f)
            {
                g.braking = true;
                g.quiet_time = 0.0f;
            }
            g.previous_command = target;
            if(g.braking)
            {
                const bool settled = fabsf(linear_reference) < 0.015f && fabsf(g.body_speed) < 0.045f &&
                    fabsf(pitch_rate) < 0.60f && fabsf(angle) < 0.10f;
                g.quiet_time = settled ? g.quiet_time + dt : 0.0f;
                if(g.quiet_time >= 0.040f)
                {
                    g.position_target = distance;
                    g.braking = false;
                }
            }
            const float position_error = std::clamp(g.position_target - distance, -pos_limit, pos_limit);
            const float rest_target = target == 0.0f && fabsf(linear_reference) < 0.04f ? 1.0f : 0.0f;
            const float transition = rest_target > g.rest_weight ? 0.030f : 0.012f;
            g.rest_weight += dt / (transition + dt) * (rest_target - g.rest_weight);
            const float damping = 10.0f * (g.body_speed + 0.26f * angle) - 9.0f * position_error;
            const float common = 19.42f * (angle - ref.pitch) + 2.09f * (pitch_rate - ref.rate) +
                14.0f * (speed - ref.wheel_speed) - 14.29f * position_error + ref.voltage + g.rest_weight * damping;

            yaw_reference += std::clamp(command.yaw_rate - yaw_reference, -10.0f * dt, 10.0f * dt);
            const float wheel_yaw = (right - left) / 0.1142f;
            const bool moving = fabsf(yaw_reference) > 0.025f || fabsf(yaw_rate) > 0.055f || fabsf(g.body_speed) > 0.030f;
            const float gyro_weight = moving ? 0.75f : 0.0f;
            g.heading += gyro_weight * yaw_rate * dt + (1.0f - gyro_weight) * (wheel_yaw - g.last_wheel_yaw);
            g.last_wheel_yaw = wheel_yaw;
            const float old_heading = g.heading_target;
            g.heading_target += yaw_reference * dt;
            const float yaw_limit = settings.yaw_integral_limit_rad;
            const float heading_error = std::clamp(g.heading_target - g.heading, -yaw_limit, yaw_limit);
            const float turn = command.yaw_feedback ? 0.84f * (yaw_reference - yaw_rate) + 4.5f * heading_error +
                0.12f * yaw_reference + 0.36f * yaw_reference / (0.10f + fabsf(yaw_reference)) : 0.0f;

            const float scale = settings.voltage_scale;
            const float left_voltage = (common - turn) * scale;
            const float right_voltage = (common + turn) * scale;
            // 大幅扶正时两轮可能同时饱和，留出最多 0.4 V 平均电压用于压住意外自转。
            const float steering = std::clamp(turn * scale, -limit, limit);
            const float common_limit = limit - std::min(fabsf(steering), 0.40f);
            const float available = std::clamp(common * scale, -common_limit, common_limit);
            output result{std::clamp(available - steering, -limit, limit),
                std::clamp(available + steering, -limit, limit), left_voltage, right_voltage};
            if(fabsf(left_voltage) > limit || fabsf(right_voltage) > limit)
            {
                if((g.position_target - old_target) * position_error > 0.0f){g.position_target = old_target;}
                if((g.heading_target - old_heading) * heading_error > 0.0f){g.heading_target = old_heading;}
            }
            g.common_voltage = (result.left_V + result.right_V) * 0.5f;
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
     * @brief 根据速度参考、六状态反馈和输出饱和约束计算双轮电压
     *
     * @param[in] height_m 质心到轮轴的距离，单位 m
     * @param[in] pitch_rad 俯仰角，单位 rad
     * @param[in] pitch_rate_rad_s 俯仰角速度，单位 rad/s
     * @param[in] linear_speed_m_s 平均轮线速度，单位 m/s
     * @param[in] yaw_rate_rad_s 偏航角速度，单位 rad/s
     * @param[in] dt_s 控制周期，单位 s
     * @param[in] command 本周期平衡指令
     * @param[in] voltage_limit_V 单轮电压上限，单位 V
     *
     * @return 各轮的限幅电压和原始请求，单位 V
     */
    output step(float height_m, float pitch_rad, float pitch_rate_rad_s,
        float linear_speed_m_s, float yaw_rate_rad_s, float dt_s,
        const control::balance_command &command, float voltage_limit_V, wheel_counts counts)
    {
        if(command.mode == control::balance_mode::OFF)
        {
            reset();
            return {};
        }

        if(command.reset_reference){reset();}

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
                dt_s, command, voltage_limit_V, counts);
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
