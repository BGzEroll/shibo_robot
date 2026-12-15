#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>
#include "rotor.h"

namespace sensor
{
    struct imu_data
    {
        uint64_t timestamp_us = 0;

        float rate[3] = {}; // rad/s
        float angle[3] = {};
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
        uint32_t left, right, imu, retries, left_max_us, right_max_us, imu_max_us, publish_max_us;
    };
    counters get_counters();
    bool init();
    bool read_encoders(encoders &out);
    encoders get_encoders();
    uint32_t right_max_interval_us();
    bool get_package(package &snapshot);
}

#endif
