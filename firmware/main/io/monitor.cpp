#include "monitor.h"
#include "board.h"

#include "controller/control.h"
#include "hw/sensor.h"
#include "hw/battery.h"
#include "hw/wheel.h"
#include "hw/leg_servo.h"
#include "controller/leg.h"
#include "esp_log.h"
#include "driver/uart.h"
#include "esp_rom_crc.h"
#include "sys_time.h"
#include <cmath>
#include <cstddef>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>

namespace monitor
{
    namespace
    {
        constexpr const char *TAG = "monitor";
        constexpr uint32_t PRINT_PERIOD_MS = 100;
        constexpr const char *ARM_STATES[] =
        {
            "PREPARING", "INIT_FAILED", "WAIT_SENSOR", "WAIT_PITCH",
            "ARMING", "ACTIVE", "TRIP_SENSOR", "TRIP_PITCH", "STOPPED", "WAIT_INPUT", "LOW_BATTERY"
        };

        // Little-endian UART record. Keep the checksum last for stream resynchronization.
        struct __attribute__((packed)) sample
        {
            char sync[2] = {'S', 'W'};
            uint64_t time_us;
            int32_t pitch_urad;
            int16_t pitch_rate_mrad_s, speed_mm_s, yaw_rate_mrad_s;
            int16_t left_mV, right_mV, requested_left_mV, requested_right_mV;
            int32_t left_count, right_count;
            int16_t left_leg_count, right_leg_count;
            uint16_t bus_mV;
            uint8_t upright_ms;
            uint32_t wheel_late, control_max_us;
            uint8_t state, mode, phase, flags;
            int16_t left_leg_permille, right_leg_permille;
            uint8_t left_leg_c, right_leg_c;
            int16_t command_mm_s, reference_mm_s, body_mm_s, target_mm_s;
            int16_t equilibrium_mrad, error_mm, integral_mV;
            uint8_t braking;
            uint32_t crc;
        };
        static_assert(sizeof(sample) == 80);

        void transmit(const control::status &ctrl, const leg::package &legs, const wheel::timing &pwm)
        {
            sample s{};
            s.time_us = ctrl.timestamp_us;
            s.pitch_urad = lroundf(ctrl.measured.pitch_rad * 1e6f);
            s.pitch_rate_mrad_s = lroundf(ctrl.measured.pitch_rate * 1000);
            s.speed_mm_s = lroundf(ctrl.measured.speed_m_s * 1000);
            s.yaw_rate_mrad_s = lroundf(ctrl.measured.yaw_rate * 1000);
            s.left_mV = lroundf(ctrl.left_voltage_V * 1000);
            s.right_mV = lroundf(ctrl.right_voltage_V * 1000);
            s.requested_left_mV = lroundf(ctrl.requested_left_V * 1000);
            s.requested_right_mV = lroundf(ctrl.requested_right_V * 1000);
            constexpr float counts_per_rad = 4096.0f / 6.28318530718f;
            s.left_leg_count = lroundf(legs.left.position_rad * counts_per_rad);
            s.right_leg_count = lroundf(legs.right.position_rad * counts_per_rad);
            s.bus_mV = lroundf(ctrl.bus_V * 1000);
            s.left_count = ctrl.measured.left_count;
            s.right_count = ctrl.measured.right_count;
            s.upright_ms = ctrl.upright_ms;
            s.wheel_late = pwm.late_updates;
            s.control_max_us = ctrl.max_period_us;
            s.state = static_cast<uint8_t>(ctrl.state);
            s.mode = static_cast<uint8_t>(ctrl.mode);
            s.phase = ctrl.phase;
            s.flags = ctrl.enabled | (legs.left.valid << 1) | (legs.right.valid << 2) |
                ((ctrl.source == control::input_source::HOST) << 3) | (ctrl.can_arm << 4) | (ctrl.stale_sensors << 5);
            s.left_leg_permille = lroundf(legs.left.drive_duty * 1000);
            s.right_leg_permille = lroundf(legs.right.drive_duty * 1000);
            s.left_leg_c = legs.left.temperature_c;
            s.right_leg_c = legs.right.temperature_c;
            s.command_mm_s = lroundf(ctrl.command_linear_m_s * 1000);
            s.reference_mm_s = lroundf(ctrl.motion.reference * 1000);
            s.body_mm_s = lroundf(ctrl.motion.body_speed * 1000);
            s.target_mm_s = lroundf(ctrl.target_speed_m_s * 1000);
            s.equilibrium_mrad = lroundf(ctrl.motion.equilibrium * 1000);
            s.error_mm = lroundf(ctrl.motion.position_error * 1000);
            s.integral_mV = lroundf(ctrl.motion.integral_V * 1000);
            s.braking = ctrl.motion.braking;
            s.crc = esp_rom_crc32_le(0, reinterpret_cast<const uint8_t *>(&s), offsetof(sample, crc));
            // IDF 在临界区内逐字节填 FIFO，限制单次屏蔽 PWM 中断的长度。
            constexpr size_t chunk = 16;
            static_assert(sizeof(s) % chunk == 0);
            for(size_t offset = 0; offset < sizeof(s); offset += chunk)
            {
                uart_write_bytes(UART_NUM_0, reinterpret_cast<const uint8_t *>(&s) + offset, chunk);
            }
        }

        void task(void *)
        {
            sensor::package snapshot{};
            leg_servo::state left_servo{};
            leg_servo::state right_servo{};
            TickType_t last_wake = xTaskGetTickCount();

            while(true)
            {
                const leg::package servos = leg::get();
                left_servo = servos.left;
                right_servo = servos.right;
                auto control_status = control::get_status();
                // 未执行上电对齐时没有控制快照，仍报告真实姿态供移车判断。
                if(control_status.state == control::arm_state::init_failed && sensor::get_package(snapshot))
                {
                    control_status.measured.pitch_rad = snapshot.imu.angle[1];
                    control_status.measured.pitch_rate = snapshot.imu.rate[1];
                    control_status.measured.yaw_rate = snapshot.imu.rate[2];
                    control_status.timestamp_us = snapshot.imu.timestamp_us;
                    control_status.bus_V = battery::get().voltage_V;
                }
                const auto pwm = wheel::get_timing();
                control::remote_input remote;
                if(host::get_input(remote) && sys_time::get_us_tick() - remote.timestamp_us <= 250000)
                {
                    transmit(control_status, servos, pwm);
                    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
                    continue;
                }

                sensor::get_package(snapshot);
                const auto events = sensor::get_counters();
                ESP_LOGI(
                        TAG,
                        "\033[2J\033[H"
                        "BALANCE MONITOR\n"
                        "CTRL %-11s pitch=%+6.3f rad v=%+6.3f m/s cmd_v=%+6.3f m/s cmd_yaw=%+6.3f rad/s hold=%3" PRIu32 " ms\n"
                        "VIN=%.3f V pwm_updates=%" PRIu32 " late=%" PRIu32 " margin=%" PRId32
                        " us pwm_gap=%" PRIu32 " us right_gap=%" PRIu32 " us ctrl_max=%" PRIu32 " us\n"
                        "PWM cycles late=%" PRIu32 " margin=%" PRId32 " max=%" PRIu32
                        " stale=%" PRIu32 " pi=%" PRIu32 " retries=%" PRIu32 "\n"
                        "TEZ budget=%" PRIu32 " compute=%" PRIu32 " short=%" PRIu32
                        " worst=%" PRIu32 "/%" PRIu32 " sum=%" PRIu64 " sync=%" PRIu64 "\n"
                        "EPC %08lx %08lx %08lx\n"
                        "I2C l=%" PRIu32 " r=%" PRIu32 " imu=%" PRIu32 " retry=%" PRIu32
                        " lmax=%" PRIu32 " imax=%" PRIu32 " pub=%" PRIu32 "\n"
                        "IMU t=%12" PRIu64 " rateY=%+7.3f rateZ=%+7.3f rad/s\n"
                        "L t=%12" PRIu64 " c=%+10" PRId32 " w=%+8" PRId32 " mrad/s\n"
                        "R t=%12" PRIu64 " c=%+10" PRId32 " w=%+8" PRId32 " mrad/s\n"
                        "LEG ok  rad  rad/s duty     V   C mov err\n"
                        "  L %2" PRIu32 " %5.2f %+6.2f %+5.2f %5.2f %3" PRIu32
                        "  %" PRIu32 "  %02" PRIX32 "\n"
                        "  R %2" PRIu32 " %5.2f %+6.2f %+5.2f %5.2f %3" PRIu32
                        "  %" PRIu32 "  %02" PRIX32 "\n"
                        "last_us L=%12" PRIu64 " R=%12" PRIu64 "\033[J",
                        ARM_STATES[static_cast<uint8_t>(control_status.state)],
                        control_status.measured.pitch_rad,
                        control_status.measured.speed_m_s,
                        control_status.command_linear_m_s, control_status.command_yaw_rad_s,
                        control_status.upright_ms,
                        battery::get().voltage_V, pwm.updates, pwm.late_updates, pwm.min_margin_us, pwm.max_interval_us,
                        sensor::right_max_interval_us(), control_status.max_period_us,
                        pwm.cycle_late, pwm.min_cycles, pwm.max_cycles, pwm.stale, pwm.pi_updates, pwm.retries,
                        pwm.min_budget, pwm.max_compute, pwm.entry_under_15us,
                        pwm.worst_budget, pwm.worst_compute, pwm.total_cycles, pwm.sync_cycles,
                        pwm.pc, pwm.caller, pwm.parent,
                        events.left, events.right, events.imu, events.retries,
                        events.left_max_us, events.imu_max_us, events.publish_max_us,
                        snapshot.imu.timestamp_us,
                        snapshot.imu.rate[1],
                        snapshot.imu.rate[2],
                        snapshot.left_encoder.timestamp_us,
                        snapshot.left_encoder.full_count,
                        snapshot.left_encoder.speed_mrad_s,
                        snapshot.right_encoder.timestamp_us,
                        snapshot.right_encoder.full_count,
                        snapshot.right_encoder.speed_mrad_s,
                        static_cast<uint32_t>(left_servo.valid),
                        left_servo.position_rad,
                        left_servo.speed_rad_s,
                        left_servo.drive_duty,
                        left_servo.voltage_v,
                        static_cast<uint32_t>(left_servo.temperature_c),
                        static_cast<uint32_t>(left_servo.moving),
                        static_cast<uint32_t>(left_servo.status_bits),
                        static_cast<uint32_t>(right_servo.valid),
                        right_servo.position_rad,
                        right_servo.speed_rad_s,
                        right_servo.drive_duty,
                        right_servo.voltage_v,
                        static_cast<uint32_t>(right_servo.temperature_c),
                        static_cast<uint32_t>(right_servo.moving),
                        static_cast<uint32_t>(right_servo.status_bits),
                        left_servo.timestamp_us,
                        right_servo.timestamp_us);

                vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(PRINT_PERIOD_MS));
            }
        }
    }

    bool init()
    {
        static bool started = false;

        if(started){return true;}

        if(xTaskCreatePinnedToCore(
            task,
            "monitor",
            4096,
            nullptr,
            3,
            nullptr,
            0) != pdPASS)
        {
            return false;
        }

        started = true;
        return true;
    }
}
