#ifndef SENSOR_H
#define SENSOR_H

#include <stdint.h>
#include "rotor.h"

namespace sensor
{
    struct options
    {
        uint8_t slow_filter = 0;
        uint8_t fast_threshold = 0;
        int32_t tau_us = 900;
    };

    struct imu_data
    {
        uint64_t timestamp_us = 0;

        float rate[3] = {}; // body angular velocity from the DMP FIFO gyro fields, rad/s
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

    bool init(options settings = {});
    bool read_encoders(encoders &out);
    encoders get_encoders();
    uint32_t right_max_interval_us();
    bool get_package(package &snapshot);
}

#endif
