#include <iostream>
#include "allan_ros2/write.hpp"

namespace allan_write {
    void allan_deviation(std::vector<double> deviation, double period, int num_averages) {
        AllanDeviationFormat deviation_format;
        deviation_format.period = period; 
        deviation_format.acc_x = deviation[0];
        deviation_format.acc_y = deviation[1];
        deviation_format.acc_z = deviation[2];
        deviation_format.gyro_x = deviation[3];
        deviation_format.gyro_y = deviation[4];
        deviation_format.gyro_z = deviation[5];

        file_writer << std::setprecision(19) << period << std::setprecision(7) << "," << deviation_format.acc_x << "," << deviation_format.acc_y << "," << deviation_format.acc_z << ","
         << deviation_format.gyro_x << "," << deviation_format.gyro_y << "," << deviation_format.gyro_z << "," << num_averages << std::endl;
    }

    void imu_info(const std::string& topic, double imu_rate) {
        std::ofstream info(imu_info_file);
        info << "rostopic: '" << topic << "'\n"
             << "update_rate: " << std::setprecision(10) << imu_rate << "  # measured from the bag (Hz)\n";
    }
}