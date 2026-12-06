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
        float slow_speed_error = 0.0f;
        float command_lowpass = 0.0f;
        float command_rate = 0.0f;
        float lean_reference = 0.0f;
        float yaw_reference = 0.0f;
        wheel_counts origin{};
        bool have_origin = false;
        float distance_target_m = 0.0f, heading_target_rad = 0.0f;
        float pitch_trim_rad = 0.0f;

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
        have_origin = false;
        distance_target_m = heading_target_rad = pitch_trim_rad = 0.0f;
        linear_reference = 0.0f;
        yaw_reference = 0.0f;
        slow_speed_error = 0.0f;
        lean_reference = 0.0f;
        command_lowpass = command_rate = 0.0f;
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

        update_gain(height_m);
        const float alpha = dt_s / (settings.reference_filter_s + dt_s);
        const float linear_filter_s = settings.reference_filter_s * (board::drive_servos ? 1.0f : 2.0f);
        float linear_command = command.linear_vel;
        if(!board::drive_servos && command.mode == control::balance_mode::BALANCE)
        {
            // 实测 0.6–0.8 Hz 快速换向会激起速度振荡。衰减这段指令，保留稳态速度与里程。
            command_rate += dt_s * (14.44f * (linear_command - command_lowpass) - 3.95f * command_rate);
            command_lowpass += dt_s * command_rate;
            const float correction = 0.30f * (linear_command - command_lowpass) - 0.266f * command_rate;
            linear_command += std::clamp(correction, -0.28f, 0.28f);
        }
        linear_reference += dt_s / (linear_filter_s + dt_s) * (linear_command - linear_reference);
        yaw_reference += alpha * (command.yaw_rate - yaw_reference);

        const bool recovering = command.mode == control::balance_mode::RECOVER;
        float linear_error = command.linear_feedback && !recovering ?
            linear_speed_m_s - linear_reference : 0.0f;
        float yaw_error = command.yaw_feedback && !recovering ?
            yaw_rate_rad_s - yaw_reference : 0.0f;

        const float old_distance_target = distance_target_m, old_heading_target = heading_target_rad;
        const float old_trim = pitch_trim_rad;
        const float old_linear = linear_integral_m;
        const float old_yaw = yaw_integral_rad;
        if(recovering)
        {
            linear_integral_m = 0.0f;
            yaw_integral_rad = 0.0f;
        }
        else if(board::drive_servos)
        {
            linear_integral_m = std::clamp(old_linear - linear_error * dt_s,
                -settings.linear_integral_limit_m, settings.linear_integral_limit_m);
            yaw_integral_rad = command.yaw_feedback ? std::clamp(old_yaw - yaw_error * dt_s,
                -settings.yaw_integral_limit_rad, settings.yaw_integral_limit_rad) : 0.0f;
        }
        else
        {
            if(!have_origin){origin = counts; have_origin = true;}
            const float metres_per_count = settings.wheel_radius_m * (6.28318530718f / 4096.0f);
            const float left_m = (counts.left - origin.left) * metres_per_count;
            const float right_m = (counts.right - origin.right) * metres_per_count;
            // 约束目标里程本身，避免松杆后继续追赶此前未走完的距离。
            const float distance_m = (left_m + right_m) * 0.5f;
            distance_target_m = std::clamp(distance_target_m,
                distance_m - settings.linear_integral_limit_m, distance_m + settings.linear_integral_limit_m);
            distance_target_m += linear_reference * dt_s;
            heading_target_rad += yaw_reference * dt_s;
            const float distance_error = distance_target_m - distance_m;
            const float heading_error = heading_target_rad - (right_m - left_m) / 0.1142f;
            linear_integral_m = std::clamp(distance_error, -settings.linear_integral_limit_m, settings.linear_integral_limit_m);
            yaw_integral_rad = std::clamp(heading_error, -settings.yaw_integral_limit_rad, settings.yaw_integral_limit_rad);
            // 静摩擦能让车停在目标附近，此时继续积累倾角会让车再次滚动。
            if(command.linear_vel == 0.0f && command.yaw_rate == 0.0f && fabsf(distance_error) > 0.005f)
            {
                pitch_trim_rad = std::clamp(pitch_trim_rad + 0.30f * linear_integral_m * dt_s, -0.10f, 0.10f);
            }
        }

        const float pitch_target = settings.pitch_offset_rad + pitch_trim_rad;
        float pitch_error = pitch_rad - pitch_target;
        float pitch_rate = pitch_rate_rad_s;
        float position = linear_integral_m;
        float heading = yaw_integral_rad;
        if(!board::drive_servos && !recovering)
        {
            // 用慢速轮速分量抑制停车后的纵向往复，保留快速扶正时的原始速度反馈。
            slow_speed_error += dt_s / (0.16f + dt_s) * (linear_error - slow_speed_error);
            linear_error += 0.65f * std::clamp(slow_speed_error, -0.06f, 0.06f);
            linear_error *= 1.10f;
            const float acceleration = (linear_command - linear_reference) / linear_filter_s;
            // 用目标加速度给出倾角，同时跟踪进入和退出该倾角的速度。
            const float speed_gap = linear_reference - linear_speed_m_s;
            const float lean = std::clamp(1.30f * acceleration / 9.81f + 0.06f * speed_gap, -0.13f, 0.13f);
            const float lean_rate = (lean - lean_reference) / (0.12f + dt_s);
            lean_reference += lean_rate * dt_s;
            pitch_error = 1.40f * (pitch_error - lean_reference);
            pitch_rate = 1.75f * (pitch_rate - 1.25f * lean_rate);
            position *= 1.15f;
            if(command.yaw_feedback){yaw_error = 1.15f * yaw_error - 0.35f * command.yaw_rate;}
            heading *= 1.55f;
        }
        const float feedback[6] =
        {
            pitch_error, pitch_rate, linear_error, yaw_error,
            command.linear_feedback ? position : 0.0f,
            command.yaw_feedback ? heading : 0.0f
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

        // 饱和时只接受减少饱和程度的积分，避免长期积累恢复冲击。
        if(board::drive_servos && saturated)
        {
            if(fabsf(linear_integral_m) > fabsf(old_linear)){linear_integral_m = old_linear;}
            if(fabsf(yaw_integral_rad) > fabsf(old_yaw)){yaw_integral_rad = old_yaw;}
        }

        if(!board::drive_servos && saturated)
        {
            // 饱和时暂停继续拉大误差的参考位移，实测位移仍在下一拍计入。
            if((distance_target_m - old_distance_target) * linear_integral_m > 0.0f){distance_target_m = old_distance_target;}
            if((heading_target_rad - old_heading_target) * yaw_integral_rad > 0.0f){heading_target_rad = old_heading_target;}
            pitch_trim_rad = old_trim;
        }
        return {volts[0], volts[1], requested[0], requested[1]};
    }
}
