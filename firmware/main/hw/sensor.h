#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>

namespace sensor
{
    struct encoder_data
    {
        uint64_t timestamp_us = 0;

        int32_t full_count = 0;
        int32_t speed_mrad_s = 0;
    };

    struct imu_data
    {
        uint64_t timestamp_us = 0;

        float rate[3] = {}; // body angular velocity from consecutive DMP quaternions, rad/s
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

    bool init();
    encoders get_encoders();
    uint32_t right_max_interval_us();
    bool get_package(package &snapshot);
}

#endif
