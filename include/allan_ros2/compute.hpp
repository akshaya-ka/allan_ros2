#pragma once
#include <Eigen/Core>
#include <vector>
#include "allan_ros2/write.hpp"


namespace imu{
    struct SampleFormat {
        uint64_t time_stamp;
        Eigen::Vector3d linear_accel;
        Eigen::Vector3d angular_vel;
    };
    inline std::vector<SampleFormat> sample_buffer;
}

namespace compute{
    // Block sizes (in samples) log-spaced over [tau_min, tau_max] seconds, duplicates removed.
    std::vector<int> block_sizes(double sample_rate, double tau_min, double tau_max, int taus_per_decade);

    // Writes one row per block size; tau = block size / sample_rate.
    void allan_variance(double sample_rate, const std::vector<int>& block_sizes);
}
