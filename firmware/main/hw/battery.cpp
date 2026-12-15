#include "battery.h"
#include "board.h"
#include "config.h"
#include "sys_time.h"
#include "esp_adc/adc_continuous.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <atomic>

namespace battery
{
    namespace
    {
        constexpr unsigned samples = 20;
        constexpr unsigned bytes = samples*sizeof(adc_digi_output_data_t);
        static_assert(bytes == 40);
        adc_cali_handle_t calibration;
        portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
        state latest;
        std::atomic<uint32_t> frames{}, completed{}, overflow{};

        bool IRAM_ATTR done(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *)
        {
            completed.store(sys_time::get_us_tick(),std::memory_order_relaxed);
            frames.fetch_add(1,std::memory_order_release);
            return false;
        }

        bool IRAM_ATTR lost(adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *)
        {
            overflow.fetch_add(1,std::memory_order_relaxed);
            return false;
        }

        void task(void *)
        {
            // 由 core 1 注册 I2S0 DMA 中断，避免和 MCPWM 争用同一个核。
            adc_continuous_handle_cfg_t cfg{};
            cfg.max_store_buf_size = 8*bytes;
            cfg.conv_frame_size = bytes;
            adc_continuous_handle_t adc;
            ESP_ERROR_CHECK(adc_continuous_new_handle(&cfg,&adc));
            adc_digi_pattern_config_t pattern{};
            pattern.atten = ADC_ATTEN_DB_12;
            pattern.channel = ADC_CHANNEL_7;
            pattern.unit = ADC_UNIT_1;
            pattern.bit_width = ADC_BITWIDTH_12;
            adc_continuous_config_t dig{};
            dig.sample_freq_hz = 20000;
            dig.conv_mode = ADC_CONV_SINGLE_UNIT_1;
            dig.pattern_num = 1;
            dig.adc_pattern = &pattern;
            ESP_ERROR_CHECK(adc_continuous_config(adc,&dig));
            adc_continuous_evt_cbs_t cb{};
            cb.on_conv_done = done;
            cb.on_pool_ovf = lost;
            ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc,&cb,nullptr));
            ESP_ERROR_CHECK(adc_continuous_start(adc));

            state s;
            uint32_t normal = 0, low = 0, check = 0;
            int32_t slow = 0, fast = 0;
            while(true)
            {
                alignas(4) adc_digi_output_data_t raw[samples];
                uint32_t n = 0;
                const auto status = adc_continuous_read(adc,reinterpret_cast<uint8_t *>(raw),bytes,&n,10);
                const auto faults = overflow.load();
                if(status != ESP_OK || n!=bytes || faults!=s.overflows)
                {
                    ESP_ERROR_CHECK(adc_continuous_stop(adc));
                    ESP_ERROR_CHECK(adc_continuous_flush_pool(adc));
                    s.overflows = faults;
                    s.valid=false;
                    s.low=true;
                    s.frames=frames.load();
                    ESP_ERROR_CHECK(adc_continuous_start(adc));
                    low=normal=0;
                    fast=slow=0;
                }
                else
                {
                    ++s.frames;
                    // 旧帧不套用最新一帧的时间戳。
                    if(s.frames!=frames.load(std::memory_order_acquire)){continue;}
                    s.timestamp_us = completed.load(std::memory_order_relaxed);
                    int sum=0;
                    for(auto value:raw){sum+=value.type1.data;}
                    int mv=0;
                    ESP_ERROR_CHECK(adc_cali_raw_to_voltage(calibration,(sum+10)/20,&mv));
                    const int32_t bus=int32_t(mv*board::bus_voltage_ratio+0.5f);
#ifdef SHIBO_SPEED_BENCH
                    s.frame_mV=bus;
#endif
                    // Q8，调制用两帧平滑，低压判定单独约 32 ms。
                    if(!fast){fast=slow=bus<<8;}
                    fast+=((bus<<8)-fast)/2;
                    slow+=((bus<<8)-slow)/32;
                    s.bus_mV=(fast+128)>>8;
                    s.voltage_V=s.bus_mV*0.001f;
                    if(s.timestamp_us-check>=50000)
                    {
                        check=s.timestamp_us;
                        const float v=slow*(0.001f/256);
                        if(v<config::get().battery_low_V)
                        {
                            normal=0;
                            if(++low>=5){s.valid=true; s.low=true;}
                        }
                        else if(!s.valid || v>=config::get().battery_recover_V)
                        {
                            low=0;
                            if(++normal>=(s.valid?10U:5U)){s.valid=true; s.low=false;}
                        }
                        else{normal=low=0;}
                    }
                }
                portENTER_CRITICAL(&lock);
                latest=s;
                portEXIT_CRITICAL(&lock);
            }
        }
    }

    bool init()
    {
        adc_cali_line_fitting_config_t cal{};
        cal.unit_id=ADC_UNIT_1;
        cal.atten=ADC_ATTEN_DB_12;
        cal.bitwidth=ADC_BITWIDTH_12;
        cal.default_vref=1100;
        if(adc_cali_create_scheme_line_fitting(&cal,&calibration)!=ESP_OK){return false;}
        return xTaskCreatePinnedToCore(task,"battery",3584,nullptr,24,nullptr,1)==pdPASS;
    }

    state get()
    {
        portENTER_CRITICAL(&lock);
        state s=latest;
        portEXIT_CRITICAL(&lock);
        if(uint32_t(sys_time::get_us_tick())-s.timestamp_us>5000){s.valid=false; s.low=true;}
        if(!s.valid){s.bus_mV=0;}
        return s;
    }
}
