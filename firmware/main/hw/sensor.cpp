#include "sensor.h"
#include "mpu6050_image.h"
#include <algorithm>
#include <cstring>
#include <cstdio>
#include "board.h"

#include "sys_time.h"
#include <math.h>
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_attr.h"
#include "soc/i2c_struct.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace mpu6050
{
    constexpr uint16_t ADDRESS = 0x68;
    constexpr uint32_t PERIOD_US = 5000;

    // Complete each upload write before reusing its stack buffer or changing address.
    bool init(i2c_master_dev_handle_t dev, uint32_t done_bit)
    {
        auto write = [dev, done_bit](const uint8_t *bytes, size_t n) {
            uint32_t bits = 0;
            return i2c_master_transmit(dev, bytes, n, 50) == ESP_OK &&
                xTaskNotifyWait(0, done_bit, &bits, pdMS_TO_TICKS(50)) == pdTRUE && (bits & done_bit);
        };
        const uint8_t reset[] = {0x6b, 0x80};
        if(!write(reset, sizeof reset)){return false;}
        vTaskDelay(pdMS_TO_TICKS(110));
        const uint8_t wake[] = {0x6b, 1};
        // 1 kHz / 5, 188 Hz DLPF, 2000 deg/s, 2 g.
        const uint8_t sensors[] = {0x19, 4, 1, 0x18, 0};
        if(!write(wake, sizeof wake) || !write(sensors, sizeof sensors)){return false;}
        for(size_t offset = 0; offset < sizeof dmp_image; offset += 16)
        {
            const uint8_t address[] = {0x6d, uint8_t(offset >> 8), uint8_t(offset)};
            uint8_t block[17] = {0x6f};
            const size_t n = std::min(size_t(16), sizeof dmp_image - offset);
            memcpy(block + 1, dmp_image + offset, n);
            if(!write(address, sizeof address) || !write(block, n + 1)){return false;}
        }
        const uint8_t entry[] = {0x70, 4, 0}, clear[] = {0x6a, 0x0c}, enable[] = {0x6a, 0xc0};
        if(!write(entry, sizeof entry) || !write(clear, sizeof clear)){return false;}
        vTaskDelay(pdMS_TO_TICKS(5));
        return write(enable, sizeof enable);
    }
}

namespace i2c
{
    constexpr uint32_t LEFT_DONE = (1U << 0);
    constexpr uint32_t RIGHT_DONE = (1U << 1);

    struct context
    {
        i2c_master_dev_handle_t dev = nullptr;
        i2c_dev_t *hardware;
        uint32_t notify_bit;
        volatile bool pending = false;
        uint64_t submit_time_us = 0;
        volatile uint64_t completion_time_us = 0;
    };

    context left{nullptr, &I2C0, LEFT_DONE};
    context right{nullptr, &I2C1, RIGHT_DONE};
    TaskHandle_t task_handle;

    bool done_callback(i2c_master_dev_handle_t, const i2c_master_event_data_t *event, void *arg)
    {
        if(event->event != I2C_EVENT_DONE){return false;}
        auto &bus = *static_cast<context *>(arg);
        bus.completion_time_us = sys_time::get_us_tick();
        bus.pending = false;
        BaseType_t woken = pdFALSE;
        xTaskNotifyFromISR(task_handle, bus.notify_bit, eSetBits, &woken);
        if(woken){portYIELD_FROM_ISR();}
        return woken == pdTRUE;
    }

    bool init_bus(context &bus, i2c_port_num_t port, gpio_num_t sda, gpio_num_t scl)
    {
        // The ESP can reset in the middle of a read while the sensors remain powered.
        // Clock out that byte with SDA released (NACK), then generate STOP.
        gpio_set_level(sda, 1);
        gpio_set_level(scl, 1);
        gpio_config_t pins{};
        pins.pin_bit_mask = (1ULL << sda) | (1ULL << scl);
        pins.mode = GPIO_MODE_INPUT_OUTPUT_OD;
        ESP_ERROR_CHECK(gpio_config(&pins));
        for(unsigned i = 0; i < 9; ++i)
        {
            gpio_set_level(scl, 0);
            sys_time::delay_us(5);
            gpio_set_level(scl, 1);
            sys_time::delay_us(5);
        }
        gpio_set_level(scl, 0);
        gpio_set_level(sda, 0);
        sys_time::delay_us(5);
        gpio_set_level(scl, 1);
        sys_time::delay_us(5);
        gpio_set_level(sda, 1);
        sys_time::delay_us(5);

        gpio_reset_pin(sda);
        gpio_reset_pin(scl);

        i2c_master_bus_config_t cfg{};
        cfg.i2c_port = port;
        cfg.sda_io_num = sda;
        cfg.scl_io_num = scl;
        cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        cfg.glitch_ignore_cnt = 7;
        cfg.trans_queue_depth = 1;
        i2c_master_bus_handle_t handle;
        ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &handle));

        i2c_device_config_t device{};
        device.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        device.device_address = 0x36;
        device.scl_speed_hz = 400000;
        ESP_ERROR_CHECK(i2c_master_bus_add_device(handle, &device, &bus.dev));
        i2c_master_event_callbacks_t callbacks{};
        callbacks.on_trans_done = done_callback;
        ESP_ERROR_CHECK(i2c_master_register_event_callbacks(bus.dev, &callbacks, &bus));
        if(port == 1)
        {
            ESP_ERROR_CHECK(i2c_master_device_change_address(bus.dev, mpu6050::ADDRESS, -1));
            if(!mpu6050::init(bus.dev, bus.notify_bit)){return false;}
            ESP_ERROR_CHECK(i2c_master_device_change_address(bus.dev, 0x36, -1));
        }
        return true;
    }

    bool init(TaskHandle_t owner)
    {
        task_handle = owner;
        return init_bus(left, 0, board::left_sda, board::left_scl) &&
            init_bus(right, 1, board::right_sda, board::right_scl);
    }

    void set_right_address(uint16_t address)
    {
        ESP_ERROR_CHECK(i2c_master_device_change_address(right.dev, address, -1));
    }

    void begin(context &bus)
    {
        bus.submit_time_us = sys_time::get_us_tick();
        bus.pending = true;
    }

    void read(context &bus, const uint8_t *reg, uint8_t *data, size_t size)
    {
        begin(bus);
        ESP_ERROR_CHECK(i2c_master_transmit_receive(bus.dev, reg, 1, data, size, -1));
    }

    // The IDF async driver can finish a NACK without calling on_trans_done.
    // Retry only once the peripheral is idle and its interrupt has been serviced.
    bool stalled(const context &bus, uint64_t now)
    {
        return now - bus.submit_time_us >= 1000 && !bus.hardware->status_reg.bus_busy &&
            !bus.hardware->int_status.val && bus.pending;
    }


}

namespace as5600
{
    constexpr uint16_t ADDRESS = 0x36;

    namespace
    {
        constexpr uint8_t REG_RAW_ANGLE = 0x0C;

        constexpr int32_t RESOLUTION = 4096;
        constexpr int32_t HALF_RESOLUTION = RESOLUTION / 2;

        /*
         * count/us -> mrad/s
         *
         * 2π / 4096 * 1000 * 1000000
         * ≈ 1533980.788
         */
        constexpr int32_t SPEED_SCALE = 1533981;
        constexpr int32_t SPEED_FILTER_US = 3000;       // 速度低通时间常数：3 ms

        struct state
        {
            uint8_t reg = REG_RAW_ANGLE;
            uint8_t raw[2] = {};

            bool first_sample = true;

            uint16_t last_raw = 0;
            uint64_t last_time_us = 0;

            int32_t full_count = 0;
            int32_t speed_mrad_s = 0;
        };

        state left;
        state right;

        /**
         * @brief 处理一次 AS5600 采样
         *
         * @param[in, out] encoder 编码器状态
         * @param[in] now_us 采样完成时间
         *
         * @return 编码器数据
         */
        sensor::encoder_data process(state &encoder, uint64_t now_us)
        {
            const uint16_t raw =
                static_cast<uint16_t>(
                    ((static_cast<uint16_t>(encoder.raw[0]) & 0x0F) << 8) |
                    encoder.raw[1]);

            if(encoder.first_sample)
            {
                encoder.first_sample = false;

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;

                encoder.full_count = raw;
                encoder.speed_mrad_s = 0;
            }
            else
            {
                int32_t delta =
                    static_cast<int32_t>(raw) -
                    static_cast<int32_t>(encoder.last_raw);

                if(delta > HALF_RESOLUTION)
                {
                    delta -= RESOLUTION;
                }
                else if(delta < -HALF_RESOLUTION)
                {
                    delta += RESOLUTION;
                }

                encoder.full_count += delta;

                const uint64_t dt_us =
                    now_us -
                    encoder.last_time_us;

                if(dt_us != 0)
                {
                    const int64_t numerator =
                        static_cast<int64_t>(encoder.speed_mrad_s) *
                        SPEED_FILTER_US +
                        static_cast<int64_t>(delta) *
                        SPEED_SCALE;

                    encoder.speed_mrad_s =
                        static_cast<int32_t>(numerator /
                            (SPEED_FILTER_US +
                            static_cast<int64_t>(dt_us)));
                }

                encoder.last_raw = raw;
                encoder.last_time_us = now_us;
            }

            sensor::encoder_data data;
            data.timestamp_us = now_us;
            data.full_count = encoder.full_count;
            data.speed_mrad_s = encoder.speed_mrad_s;

            return data;
        }
    }

    void start_read(i2c::context &bus, state &encoder, bool select_register = false)
    {
        if(encoder.first_sample || select_register)
        {
            i2c::read(bus, &encoder.reg, encoder.raw, sizeof(encoder.raw));
            return;
        }
        i2c::begin(bus);
        ESP_ERROR_CHECK(i2c_master_receive(bus.dev, encoder.raw, sizeof(encoder.raw), -1));
    }

}

namespace mpu6050
{
    enum class transfer { count, packet, reset, enable };
    transfer next = transfer::count;
    constexpr uint8_t count_reg = 0x72, fifo_reg = 0x74;
    constexpr uint8_t fifo_reset[] = {0x6a, 0x04}, fifo_enable[] = {0x6a, 0xc0};
    uint8_t count[2], packet[16];
    uint64_t deadline = 0, anchor = 0, first_sample = 0;
    unsigned group_index = 0;
    bool discard = false, have_previous = false;
    float previous[4]{};
    unsigned reads = 0, counts = 0, discarded = 0, resets = 0;

    void start_transfer()
    {
        switch(next)
        {
            case transfer::count: ++counts; i2c::read(i2c::right, &count_reg, count, sizeof count); break;
            case transfer::packet: ++reads; i2c::read(i2c::right, &fifo_reg, packet, sizeof packet); break;
            case transfer::reset:
            case transfer::enable:
                i2c::begin(i2c::right);
                ESP_ERROR_CHECK(i2c_master_transmit(i2c::right.dev,
                    next == transfer::reset ? fifo_reset : fifo_enable, 2, -1));
                break;
        }
    }

    void resync()
    {
        next = transfer::reset;
        deadline = 0;
        have_previous = false;
        ++resets;
    }

    bool decode(uint64_t now, sensor::imu_data &out)
    {
        float q[4], norm = 0, dot = 0;
        for(unsigned i = 0; i < 4; ++i)
        {
            const uint8_t *p = packet + 4*i;
            const uint32_t word = (uint32_t(p[0]) << 24) | (uint32_t(p[1]) << 16) |
                (uint32_t(p[2]) << 8) | p[3];
            q[i] = int32_t(word) * (1.0f / 1073741824.0f);
            norm += q[i]*q[i];
            dot += previous[i]*q[i];
        }
        if(fabsf(norm - 1) > 0.02f){resync(); return false;}
        const float w=q[0], x=q[1], y=q[2], z=q[3];
        // Vector part of conjugate(previous) * current gives body-axis rates.
        // The MPU samples every 5 ms irrespective of I²C scheduling jitter.
        const float scale = dot < 0 ? -400.0f : 400.0f;
        const float a=previous[0], b=previous[1], c=previous[2], d=previous[3];
        out.rate[0] = scale * (a*x - b*w - c*z + d*y);
        out.rate[1] = scale * (a*y + b*z - c*w - d*x);
        out.rate[2] = scale * (a*z - b*y + c*x - d*w);
        out.angle[0] = atan2f(2*(w*x+y*z), 1-2*(x*x+y*y));
        out.angle[1] = asinf(std::clamp(2*(w*y-z*x), -1.0f, 1.0f));
        out.angle[2] = atan2f(2*(w*z+x*y), 1-2*(y*y+z*z));
        memcpy(previous, q, sizeof q);
        if(!first_sample){first_sample = now;}
        static bool reported = false;
        if(!reported && now - first_sample >= 18000000)
        {
            std::printf("DMP 16B: %u FIFO reads, %u count reads, %u discarded, %u resets in %llu us\n",
                reads, counts, discarded, resets, (unsigned long long)(now - first_sample));
            reported = true;
        }
        const bool ready = have_previous && now-first_sample >= 18000000;
        have_previous = true;
        out.timestamp_us = now;
        return ready;
    }

    bool complete(uint64_t now, sensor::imu_data &data)
    {
        if(next == transfer::reset){next = transfer::enable; deadline = now + 1500; return false;}
        if(next == transfer::enable){next = transfer::count; deadline = now + PERIOD_US; return false;}
        if(next == transfer::count)
        {
            const unsigned bytes = (unsigned(count[0]) << 8) | count[1];
            if(bytes >= 1024){resync(); return false;}
            if(bytes < sizeof packet){deadline = now + 350; return false;}
            discard = bytes >= 2 * sizeof packet;
            group_index = 0;
            anchor = now;
            next = transfer::packet;
            deadline = now;
            return false;
        }
        if(discard)
        {
            ++discarded;
            have_previous = false;
            next = transfer::count;
            deadline = now;
            return false;
        }
        // Recheck FIFO depth every eighth packet. The extra 150 us per blind
        // interval covers this board's measured clock difference from the ESP.
        ++group_index;
        if(group_index == 8 || now > anchor + group_index * PERIOD_US)
        {
            next = transfer::count;
            deadline = anchor + group_index * PERIOD_US - 700;
        }
        else {deadline = anchor + group_index * (PERIOD_US + 150);}
        return decode(now, data);
    }
}

namespace sensor
{
    namespace
    {


        portMUX_TYPE package_lock = portMUX_INITIALIZER_UNLOCKED;

        package latest_package;
        uint32_t max_right_gap_us = 0;
        bool right_reading_imu = false;
        bool select_right_register = true;

        bool started = false;

        /**
         * @brief 发布左编码器数据
         *
         * @param[in] data 左编码器数据
         */
        void publish_left(const encoder_data &data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.left_encoder = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 发布右编码器数据
         *
         * @param[in] data 右编码器数据
         */
        void publish_right(const encoder_data &data)
        {
            portENTER_CRITICAL(&package_lock);
            if(latest_package.right_encoder.timestamp_us)
            {
                const uint32_t gap = data.timestamp_us - latest_package.right_encoder.timestamp_us;
                if(gap > max_right_gap_us){max_right_gap_us = gap;}
            }
            latest_package.right_encoder = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 发布 IMU 数据
         *
         * @param[in] data IMU 数据
         */
        void publish_imu(const imu_data &data)
        {
            portENTER_CRITICAL(&package_lock);
            latest_package.imu = data;
            portEXIT_CRITICAL(&package_lock);
        }

        /**
         * @brief 处理左编码器事务完成
         */
        void handle_left_encoder()
        {
            publish_left(as5600::process(as5600::left, i2c::left.completion_time_us));
            as5600::start_read(i2c::left, as5600::left);
        }

        /**
         * @brief 在右总线安排下一次编码器或 IMU 事务
         */
        void schedule_right(uint64_t now_us)
        {
            // MPU6050 到时间后插队一次
            if(now_us >= mpu6050::deadline)
            {
                if(mpu6050::next == mpu6050::transfer::packet && now_us > mpu6050::deadline + 2000)
                {
                    mpu6050::next = mpu6050::transfer::count;
                }
                right_reading_imu = true;
                i2c::set_right_address(mpu6050::ADDRESS);
                mpu6050::start_transfer();
                return;
            }

            as5600::start_read(i2c::right, as5600::right, select_right_register);
        }

        /**
         * @brief 将右总线交还编码器
         */
        void resume_right_encoder()
        {
            i2c::set_right_address(as5600::ADDRESS);
            right_reading_imu = false;
            as5600::start_read(i2c::right, as5600::right, select_right_register);
        }

        void handle_imu()
        {
            const uint64_t completed_us = i2c::right.completion_time_us;
            resume_right_encoder();
            imu_data data;
            if(mpu6050::complete(completed_us, data)){publish_imu(data);}

        }

        /**
         * @brief Sensor 任务入口
         */
        void task(void *)
        {
            if(!i2c::init(xTaskGetCurrentTaskHandle()))
            {
                std::puts("MPU6050 DMP initialization failed");
                vTaskDelete(nullptr);
                return;
            }
            mpu6050::deadline = sys_time::get_us_tick() + mpu6050::PERIOD_US;

            as5600::start_read(i2c::left, as5600::left);
            as5600::start_read(i2c::right, as5600::right);

            while(true)
            {
                uint32_t notification = 0;

                xTaskNotifyWait(
                    0,
                    UINT32_MAX,
                    &notification,
                    pdMS_TO_TICKS(1));

                if(notification & i2c::LEFT_DONE)
                {
                    handle_left_encoder();
                }

                if(notification & i2c::RIGHT_DONE)
                {
                    if(right_reading_imu)
                    {
                        handle_imu();
                    }
                    else
                    {
                        select_right_register = false;
                        const auto completed = i2c::right.completion_time_us;
                        publish_right(as5600::process(as5600::right, completed));
                        schedule_right(completed);
                    }
                }

                const uint64_t now_us = sys_time::get_us_tick();

                if(i2c::stalled(i2c::left, now_us))
                {
                    as5600::start_read(i2c::left, as5600::left, true);
                }

                if(i2c::stalled(i2c::right, now_us))
                {
                    if(right_reading_imu)
                    {
                        mpu6050::resync();
                        resume_right_encoder();
                    }
                    else
                    {
                        select_right_register = true;
                        schedule_right(now_us);
                    }
                }
            }
        }
    }

    /**
     * @brief 初始化传感器模块
     *
     * @return true 初始化成功
     * @return false Sensor 任务创建失败
     */
    bool init()
    {
        if(started){return true;}

        if(xTaskCreatePinnedToCore(
            task,
            "sensor",
            4096,
            nullptr,
            5,
            nullptr,
            1) != pdPASS)
        {
            return false;
        }

        started = true;
        return true;
    }

    /**
     * @brief 获取最新传感器数据
     *
     * @param[out] snapshot 传感器数据快照
     *
     * @return true 数据有效
     * @return false IMU 尚未完成校准
     */
    bool get_package(package &snapshot)
    {
        portENTER_CRITICAL(&package_lock);
        snapshot = latest_package;
        portEXIT_CRITICAL(&package_lock);
        return snapshot.imu.timestamp_us != 0;
    }
    encoders IRAM_ATTR get_encoders()
    {
        portENTER_CRITICAL_SAFE(&package_lock);
        encoders result{latest_package.left_encoder, latest_package.right_encoder};
        portEXIT_CRITICAL_SAFE(&package_lock);
        return result;
    }

    uint32_t right_max_interval_us()
    {
        portENTER_CRITICAL(&package_lock);
        const uint32_t result = max_right_gap_us;
        portEXIT_CRITICAL(&package_lock);
        return result;
    }

}
