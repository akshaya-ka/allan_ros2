#include <cmath>
#include <algorithm>
#include "allan_ros2/compute.hpp"

using namespace imu;

namespace compute {

    std::vector<int> block_sizes(double sample_rate, double tau_min, double tau_max, int taus_per_decade) {
        std::vector<int> sizes;
        const double first = std::max(1.0, std::round(tau_min * sample_rate));
        const double last = std::floor(tau_max * sample_rate);

        for (int k = 0; ; k++) {
            const double size = std::round(first * std::pow(10.0, double(k) / taus_per_decade));
            if (size > last) {
                break;
            }
            if (sizes.empty() || size > sizes.back()) {
                sizes.push_back(int(size));
            }
        }
        return sizes;
    }

    void allan_variance(double sample_rate, const std::vector<int>& block_sizes) {

        if ((int)sample_buffer.size() <= 0) {
            return;
        }

        struct Result {
            int num_averages = 0;
            std::vector<double> allan_deviation;
        };
        std::vector<Result> results(block_sizes.size());

        #pragma omp parallel for
        for (int s = 0; s < (int)block_sizes.size(); s++) {

            const int bag_size = block_sizes[s];
            std::vector<double> current_average = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            std::vector<double> previous_average;
            std::vector<double> variance = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            int num_averages = 0;

            for (int j = 0; j <= ((int)sample_buffer.size() - bag_size); j += bag_size) {

                for (int m = 0; m < bag_size; m++) {

                    // compute mean - linear acceleration
                    current_average[0] += sample_buffer[j + m].linear_accel[0];
                    current_average[1] += sample_buffer[j + m].linear_accel[1];
                    current_average[2] += sample_buffer[j + m].linear_accel[2];

                    // compute mean - angular velocity
                    current_average[3] += sample_buffer[j + m].angular_vel[0] * 180 / M_PI;
                    current_average[4] += sample_buffer[j + m].angular_vel[1] * 180 / M_PI;
                    current_average[5] += sample_buffer[j + m].angular_vel[2] * 180 / M_PI;
                }

                current_average[0] /= bag_size;
                current_average[1] /= bag_size;
                current_average[2] /= bag_size;
                current_average[3] /= bag_size;
                current_average[4] /= bag_size;
                current_average[5] /= bag_size;

                // compute variance: same terms, in the same order, as summing over all stored averages afterwards
                if (num_averages > 0) {
                    variance[0] += std::pow(current_average[0] - previous_average[0], 2);
                    variance[1] += std::pow(current_average[1] - previous_average[1], 2);
                    variance[2] += std::pow(current_average[2] - previous_average[2], 2);
                    variance[3] += std::pow(current_average[3] - previous_average[3], 2);
                    variance[4] += std::pow(current_average[4] - previous_average[4], 2);
                    variance[5] += std::pow(current_average[5] - previous_average[5], 2);
                }

                previous_average = current_average;
                num_averages++;
                current_average = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            }

            if (num_averages < 2) {
                continue;
            }

            const std::vector<double> avar = {
                variance[0] / (2 * (num_averages - 1)), variance[1] / (2 * (num_averages - 1)),
                variance[2] / (2 * (num_averages - 1)), variance[3] / (2 * (num_averages - 1)),
                variance[4] / (2 * (num_averages - 1)), variance[5] / (2 * (num_averages - 1))
            };

            // compute deviation
            results[s].num_averages = num_averages;
            results[s].allan_deviation = {std::sqrt(avar[0]), std::sqrt(avar[1]), std::sqrt(avar[2]),
                                          std::sqrt(avar[3]), std::sqrt(avar[4]), std::sqrt(avar[5])};
        }

        for (int s = 0; s < (int)block_sizes.size(); s++) {
            if (results[s].num_averages < 2) {
                continue;
            }
            allan_write::allan_deviation(results[s].allan_deviation, block_sizes[s] / sample_rate, results[s].num_averages);
        }
    }
}
