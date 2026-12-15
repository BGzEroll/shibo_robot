// 双轮悬空。收到 RUN 后对齐，每条单字节指令只采一段，关驱动后再传数据。
#include "config.h"
#include "controller/leg.h"
#include "controller/wheel_speed.h"
#include "hw/battery.h"
#include "hw/sensor.h"
#include "hw/wheel_math.h"
#include "sys_time.h"
#include "driver/uart.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_random.h"
#include "soc/i2c_struct.h"
#include "esp_event.h"
#include "freertos/idf_additions.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace
{
    struct sample
    {
        uint32_t time_us;
        int32_t left_count, right_count;
        int16_t left_speed, right_speed, left_ref, right_ref;
        int16_t left_mV, right_mV, left_request, right_request;
        uint16_t bus_mV, limit_mV;
    };
    static_assert(sizeof(sample) == 32);
    constexpr int samples = 1500;
    sample trace[samples];
    constexpr int block_size = 480;
    uint32_t left_age_us, right_age_us;
    int16_t multisine[200];

    void prepare_multisine()
    {
        constexpr int tones[]={5,10,20,30,40,50,60,80,100};
        for(int i=0; i<200; ++i)
        {
            float value=8000;
            for(int j=0; j<9; ++j)
            {
                value+=1200*sinf(0.0062831853f*tones[j]*i+0.34906585f*j*(j-1));
            }
            multisine[i]=int16_t(lroundf(value));
        }
    }

    wheel::speed_target reference(char test, int ms, bool right)
    {
        if(ms < 100 || ms >= 1200){return {};}
        switch(test)
        {
            case 'm': return {multisine[(ms-100)%200]};
            case 'l': return {ms < 650 ? 1000 : -1000};
            case 'x': return {(right ? -1 : 1) * (ms < 650 ? 2500 : -12000)};
            case 's': return {ms < 650 ? 5000 : -5000};
            case 'f': return {ms < 650 ? 15000 : -15000};
            case 'd': return {(right ? -1 : 1) * (ms < 650 ? -8000 : 8000)};
            case 'r':
            {
                const int t = ms - 100;
                if(t < 250){return {t * 60, 60};}
                if(t < 750){return {(500 - t) * 60, -60};}
                if(t < 1000){return {(t - 1000) * 60, 60};}
                return {};
            }
            default:
            {
                // 在 8 rad/s 工作点注入正弦，单独测量纯轮速指令的闭环响应。
                const int hz = test == 'a' ? 5 : test == 'b' ? 10 : test == 'c' ? 20 : test == 'e' ? 40 : test == 'j' ? 50 : test == 'g' ? 60 : test == 'h' ? 80 : 100;
                return {8000 + int32_t(lroundf(3000 * sinf(0.0062831853f * hz * (ms - 100))))};
            }
        }
    }

    int16_t milli(float value){return static_cast<int16_t>(lroundf(1000.0f * value));}

    bool traffic = false;
    bool run(char test)
    {
        wheel::feedback feedback{};
        const int32_t ceiling = milli(config::get().motor.voltage_limit_V);
        uint64_t last = sys_time::get_us_tick();
        left_age_us = right_age_us = 0;
        const int periods = test=='z' ? 80 : 1;
        for(int k=0; k<periods*samples; ++k)
        {
            const int i=k%samples;
            const char trajectory=(test=='v' || test=='y') ? 'f' : test=='z' ? "lsfre"[k/samples%5] : test;
            wheel::wait_tick();
            const auto enc = sensor::get_encoders();
            const auto bus = battery::get();
            const auto now = sys_time::get_us_tick();
            if(!bus.valid || bus.low || now - last > 5000 ||
               now - enc.left_encoder.timestamp_us > 5000 || now - enc.right_encoder.timestamp_us > 5000)
            {
                wheel::set_target(0,0,false,0);
                const uint32_t right_status = I2C1.status_reg.val;
                const uint32_t right_irq = I2C1.int_status.val;
                printf("STOP dt=%lu left=%lu right=%lu adc=%lu valid=%d low=%d mv=%ld\n",
                    uint32_t(now-last),uint32_t(now-enc.left_encoder.timestamp_us),
                    uint32_t(now-enc.right_encoder.timestamp_us),uint32_t(now)-bus.timestamp_us,
                    int(bus.valid),int(bus.low),bus.bus_mV);
                vTaskDelay(pdMS_TO_TICKS(20));
                const auto recovered = sensor::get_encoders();
                printf("BUS status=%lx irq=%lx right_progress=%lu\n",right_status,right_irq,
                    uint32_t(recovered.right_encoder.timestamp_us-enc.right_encoder.timestamp_us));
                return false;
            }
            left_age_us = std::max<uint32_t>(left_age_us, now - enc.left_encoder.timestamp_us);
            right_age_us = std::max<uint32_t>(right_age_us, now - enc.right_encoder.timestamp_us);
            wheel::read_feedback(feedback);
            last = now;
            const auto count = wheel::forward_pair(enc.left_encoder.full_count, enc.right_encoder.full_count);
            const auto speed = wheel::forward_pair(enc.left_encoder.speed_mrad_s, enc.right_encoder.speed_mrad_s);
            const auto l = reference(trajectory, i, false);
            const auto r = reference(trajectory, i, true);
            const auto &u = feedback.voltage.left, &v = feedback.voltage.right;
            wheel::set_velocity(l, r, bus.bus_mV);
            if(traffic && k%10==0)
            {
                // 禁能测算模式，100 Hz、每帧 96 字节，UART 线路占用约 83%。
                static constexpr char payload[] =
                    "012345678901234567890123456789012345678901234567"
                    "01234567890123456789012345678901234567890123456\n";
                uart_write_bytes(UART_NUM_0,payload,sizeof(payload)-1);
            }
            const auto supply=feedback.bus_mV>0 ? feedback.bus_mV : bus.bus_mV;
            trace[i] = {static_cast<uint32_t>(now), count.left, count.right,
                static_cast<int16_t>(speed.left), static_cast<int16_t>(speed.right), int16_t(feedback.left_ref.mrad_s), int16_t(feedback.right_ref.mrad_s),
                int16_t(u.applied_mV), int16_t(v.applied_mV), int16_t(u.requested_mV), int16_t(v.requested_mV),
                uint16_t(supply), uint16_t(std::min(ceiling,wheel::linear_limit_mV(supply)))};
            if(test=='y')
            {
                sensor::package p;
                sensor::get_package(p);
                const auto &imu=p.imu;
                const auto t=sys_time::get_us_tick();
                trace[i] = {uint32_t(t), count.left, count.right,
                    imu.acceleration[0], imu.acceleration[1], imu.acceleration[2],
                    milli(imu.rate[0]), milli(imu.rate[1]), milli(imu.rate[2]),
                    int16_t(lroundf(imu.angle[1]*10000)),
                    int16_t(imu.timestamp_us ? t-imu.timestamp_us : -1),
                    uint16_t(bus.bus_mV), uint16_t(p.right_encoder.interval_us)};
            }
            if(test=='v')
            {
                trace[i].left_request = bus.frame_mV;
                trace[i].right_request = uint32_t(now)-bus.timestamp_us;
                trace[i].bus_mV = bus.bus_mV;
                trace[i].limit_mV = uint16_t(bus.frames);
            }
        }
        return true;
    }

    // 禁能采集。沿用 32 字节分块协议，不涉及电机初始化和对齐。
    bool stationary()
    {
        TickType_t wake = xTaskGetTickCount();
        sensor::package p;
        for(auto &row : trace)
        {
            vTaskDelayUntil(&wake, 1);
            sensor::get_package(p);
            const auto bus = battery::get();
            const auto now = sys_time::get_us_tick();
            const auto &l = p.left_encoder, &r = p.right_encoder;
            if(!l.timestamp_us || !r.timestamp_us){return false;}
            row = {uint32_t(now), l.full_count, r.full_count,
                int16_t(l.speed_mrad_s), int16_t(r.speed_mrad_s),
                int16_t(now-l.timestamp_us), int16_t(now-r.timestamp_us),
                int16_t(l.interval_us), int16_t(r.interval_us),
                int16_t(p.imu.timestamp_us ? now-p.imu.timestamp_us : -1),
                int16_t(lroundf(p.imu.rate[1]*10000)),
                uint16_t(bus.bus_mV), uint16_t(int16_t(lroundf(p.imu.angle[1]*10000)))};
        }
        return true;
    }

    uint32_t idle_time(int core)
    {
#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS && CONFIG_FREERTOS_USE_TRACE_FACILITY
        TaskStatus_t task;
        vTaskGetInfo(xTaskGetIdleTaskHandleForCore(core), &task, pdFALSE, eInvalid);
        return task.ulRunTimeCounter;
#else
        return 0;
#endif
    }

    bool enable_radio()
    {
        wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
        // 台架仅发信标，不启动 Web 写接口、不接入用户网络。
        wifi_config_t ap{};
        std::strcpy(reinterpret_cast<char *>(ap.ap.ssid),"shibo-timing");
        ap.ap.ssid_hidden=1;
        ap.ap.authmode=WIFI_AUTH_WPA2_PSK;
        std::snprintf(reinterpret_cast<char *>(ap.ap.password),sizeof ap.ap.password,"%08lx%08lx",esp_random(),esp_random());
        ap.ap.max_connection=1;
        return esp_event_loop_create_default()==ESP_OK && esp_wifi_init(&init)==ESP_OK &&
            esp_wifi_set_storage(WIFI_STORAGE_RAM)==ESP_OK &&
            esp_wifi_set_mode(WIFI_MODE_AP)==ESP_OK && esp_wifi_set_config(WIFI_IF_AP,&ap)==ESP_OK &&
            esp_wifi_start()==ESP_OK;
    }

    uint8_t receive()
    {
        uint8_t c;
        uart_read_bytes(UART_NUM_0, &c, 1, portMAX_DELAY);
        return c;
    }
}

extern "C" void app_main()
{
    if(!config::init() || !battery::init()){return;}
    if(uart_driver_install(UART_NUM_0, 256, 0, 0, nullptr, 0) != ESP_OK){return;}
    vTaskDelay(pdMS_TO_TICKS(150));
    puts("SPEED READY");
    const char mode = receive();
    if(mode != 'D' && mode != 'R' && mode != 'S'){return;}
    const bool idle = mode=='D';
    if(receive() != 'U' || receive() != 'N' || receive() != '\n'){return;}
    const uint8_t sf = receive(), fth = receive(), tau = receive();
    const uint8_t foc = receive(), pi = receive();
    if((foc!=10 && foc!=20) || (pi!=1 && pi!=2 && pi!=5 && pi!=10)){return;}
    if(receive() && !enable_radio()){puts("RADIO FAILED"); return;}
    const uint8_t imu = receive(), ab = receive();
    if(sf>3 || fth>7 || !tau || imu>2 || !sensor::init({sf,fth,tau*10,uint16_t(imu*500),bool(ab)})){return;}
    vTaskDelay(pdMS_TO_TICKS(1500));
    // 悬空时腿已自然展开。先以实际读数校中，锁定当前间距，避免叠加多次相对抬升。
    if(mode=='R')
    {
        if(!leg::init()){puts("LEG FAILED");return;}
        vTaskDelay(pdMS_TO_TICKS(100));
        const auto legs=leg::get();
        if(!legs.left.valid || !legs.right.valid){puts("LEG FAILED");return;}
        leg::nudge_fixed_pose(0);
        vTaskDelay(pdMS_TO_TICKS(150));
    }
    prepare_multisine();
    if(!idle && !wheel::bench_init(config::get().motor,{foc,pi},mode=='S'))
    {
        if(mode=='R'){leg::set_mode(0);}
        puts("ALIGN FAILED");
        return;
    }
    vTaskPrioritySet(nullptr, 24);
    printf("SPEED READY2 %.3f V\n", battery::get().voltage_V);
    char header[160]{};
    bool started=false;
    for(;;)
    {
        const auto test = receive();
        // USB/IP 下长传输会丢字节。按块读取同一段静态记录，不重复执行动作。
        if(test >= 128 && test < 128 + sizeof(trace) / block_size)
        {
            const auto block = reinterpret_cast<const uint8_t *>(trace) + (test - 128) * block_size;
            const uint32_t crc = esp_rom_crc32_le(0, block, block_size);
            uart_write_bytes(UART_NUM_0, block, block_size);
            uart_write_bytes(UART_NUM_0, &crc, sizeof(crc));
            continue;
        }
        if(test=='U' && mode=='S'){traffic=true;puts("UART ON");continue;}
        if(test=='K' && !idle)
        {
            // 每次只在上一段已撤使能后改参数。分频器和积分在下一次进入速度模式时复位。
            wheel::experiment cfg;
            auto raw = reinterpret_cast<uint8_t *>(&cfg);
            for(size_t i=0; i<sizeof(cfg); ++i){raw[i]=receive();}
            uint32_t crc=0;
            for(unsigned i=0; i<4; ++i){crc |= uint32_t(receive())<<(8*i);}
            if(crc!=esp_rom_crc32_le(0,raw,sizeof(cfg)) ||
                (cfg.pi!=1 && cfg.pi!=2 && cfg.pi!=5 && cfg.pi!=10) ||
                cfg.kp[0]>60 || cfg.kp[1]>60 || cfg.ki[0]>6 || cfg.ki[1]>6 ||
                cfg.tau10<30 || cfg.observer>5){puts("CONFIG FAILED");break;}
            wheel::bench_rate(cfg.pi,cfg.prediction);
            wheel::bench_tune(cfg);
            sensor::bench_observer(cfg.observer,10*cfg.tau10);
            vTaskDelay(pdMS_TO_TICKS(80));
            printf("CONFIG %lu\n",static_cast<unsigned long>(crc));
            continue;
        }
        if(test=='P' && !started)
        {
            const unsigned selection=receive();
            if(selection<13)
            {
                wheel::bench_tune(selection);
                printf("TUNE %u\n",selection);
            }
            continue;
        }
        if(test=='?'){puts(header);continue;}
        if(test == 'q'){break;}
        if(test=='z' && mode!='S'){break;}
        if(!test || !std::strchr("lsfdrabcexghijzmvy",test)){continue;}
        started=true;
        const auto before=sensor::get_counters();
        const auto adc_start = battery::get();
        uint32_t t = sys_time::get_us_tick(), a = idle_time(0), b = idle_time(1);
        const bool done = idle ? stationary() : run(test);
        wheel::set_target(0, 0, false, 0);
        t = uint32_t(sys_time::get_us_tick())-t;
        const auto adc = battery::get();
        printf("ADC frames=%lu overflows=%lu age=%lu\n",adc.frames-adc_start.frames,
            adc.overflows,uint32_t(sys_time::get_us_tick())-adc.timestamp_us);
        const auto after=sensor::get_counters();
        const auto i0=idle_time(0)-a, i1=idle_time(1)-b;
        vTaskDelay(pdMS_TO_TICKS(10));
        printf("SENSOR l=%lu r=%lu imu=%lu retry=%lu leftmax=%lu imumax=%lu pub=%lu\n",
            after.left-before.left,after.right-before.right,after.imu-before.imu,after.retries-before.retries,
            after.left_max_us,after.imu_max_us,after.publish_max_us);
        vTaskDelay(pdMS_TO_TICKS(10));
        printf("CPU elapsed=%lu idle0=%lu idle1=%lu\n",t,i0,i1);
        if(!done){puts("SAMPLE FAILED");break;}
        vTaskDelay(pdMS_TO_TICKS(1));
        const auto stats = wheel::get_timing();
        if(stats.updates)
        {
            vTaskDelay(pdMS_TO_TICKS(8));
            wheel::interrupt_sample samples[8];
            const auto count=wheel::bench_interrupts(samples);
            for(unsigned i=0;i<count;++i)
            {
                const auto &s=samples[i];
                printf("EPC %08lx %08lx %lu %ld %ld %08lx %08lx\n",s.pc,s.ps,s.tick_age,
                    s.budget,s.compute,s.caller,s.parent);
                vTaskDelay(pdMS_TO_TICKS(8));
            }
            printf("LATCH gap=%lu early=%lu tick=%lu near=%lu worst_age=%lu\n",
                stats.gaps,stats.early,stats.near_tick,stats.short_near_tick,stats.worst_tick_age);
            vTaskDelay(pdMS_TO_TICKS(12));
            printf("ENTRY min=%lu short=%lu worst=%lu/%lu compute=%lu sync_total=%llu\n",
                stats.min_budget,stats.entry_under_15us,stats.worst_budget,stats.worst_compute,
                stats.max_compute,stats.sync_cycles);
            vTaskDelay(pdMS_TO_TICKS(12));
            printf("SLACK cycles=%ld late=%lu\n",stats.min_cycles,stats.cycle_late);
            vTaskDelay(pdMS_TO_TICKS(16));
            printf("PROFILE p99=%lu p999=%lu sync=%lu sync_max=%lu missed=%lu stale=%lu pi=%lu heap=%lu stack=%u\n",
                stats.p99_cycles,stats.p999_cycles,uint32_t(stats.sync_cycles/stats.updates),
                stats.sync_cycles_max,stats.retries,stats.stale,stats.pi_updates,
                esp_get_minimum_free_heap_size(),unsigned(uxTaskGetStackHighWaterMark(nullptr)));
        }
        const auto data = reinterpret_cast<const uint8_t *>(trace);
        vTaskDelay(pdMS_TO_TICKS(30));
        snprintf(header,sizeof header,"DATA %u %lu %lu %lu %ld %lu %lu %lu %lu %lu %lu", unsigned(sizeof(trace)),
            static_cast<unsigned long>(esp_rom_crc32_le(0, data, sizeof(trace))),
            static_cast<unsigned long>(stats.updates), static_cast<unsigned long>(stats.late_updates),
            static_cast<long>(stats.min_margin_us),
            static_cast<unsigned long>(stats.max_interval_us),
            static_cast<unsigned long>(stats.updates ? stats.total_cycles / stats.updates : 0),
            static_cast<unsigned long>(stats.max_cycles),
            static_cast<unsigned long>(sensor::right_max_interval_us()),
            static_cast<unsigned long>(left_age_us), static_cast<unsigned long>(right_age_us));
        puts(header);
    }
    if(mode=='R'){leg::set_mode(0);}
    puts("SPEED DONE");
}
