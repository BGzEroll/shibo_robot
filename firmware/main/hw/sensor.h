#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>
#include "rotor.h"

namespace sensor
{
    struct options
    {
        uint8_t slow_filter = 3;
        uint8_t fast_threshold = 0;
        int32_t tau_us = 900;
        uint16_t raw_hz = 0;
        bool alpha_beta = false;
    };

    struct imu_data
    {
        uint64_t timestamp_us = 0;

        float rate[3] = {}; // body angular velocity from the DMP FIFO gyro fields, rad/s
        float angle[3] = {};
#ifdef SHIBO_SPEED_BENCH
        int16_t acceleration[3] = {};
#endif
    };

    struct encoders
    {
        encoder_data left_encoder, right_encoder;
    };

    struct package
    {
        encoder_data left_encoder;
        encoder_data right_encoder;
        imu_data imu;
    };

    struct counters
    {
        uint32_t left, right, imu, retries, left_max_us, imu_max_us, publish_max_us;
    };
    counters get_counters();
#ifdef SHIBO_SPEED_BENCH
    void bench_observer(unsigned mode, unsigned tau_us);
#endif
    bool init(options settings = {});
    bool read_encoders(encoders &out);
    encoders get_encoders();
    uint32_t right_max_interval_us();
    bool get_package(package &snapshot);
}

#endif
