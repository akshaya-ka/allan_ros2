#pragma once
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "rosbag2_cpp/readers/sequential_reader.hpp"
#include "rosbag2_storage/storage_options.hpp"
#include "rosbag2_cpp/converter_options.hpp"
#include "rclcpp/serialization.hpp"
#include "allan_ros2/compute.hpp"
#include "allan_ros2/write.hpp"
#include "rosbag2_cpp/reader.hpp"
#ifdef ALLAN_ROS2_WITH_PX4
#include "px4_msgs/msg/vehicle_imu_status.hpp"
#include "px4_msgs/msg/sensor_combined.hpp"
#endif

namespace allan_ros {
    class AllanNode : public rclcpp::Node {
        public:
        AllanNode();
        ~AllanNode();

        // True once deviation.csv has been written.
        bool finished() const { return finished_; }

        private:
        void initialize_parameters();
        bool configure_parameters();
        bool deserialize(rclcpp::SerializedMessage& serialized_msg, imu::SampleFormat& measurement);
        imu::SampleFormat deserialize_ros(rclcpp::SerializedMessage& serialized_msg);
#ifdef ALLAN_ROS2_WITH_PX4
        imu::SampleFormat deserialize_px4_vehicle_imu_status(rclcpp::SerializedMessage& serialized_msg);
        imu::SampleFormat deserialize_px4_sensor_combined(rclcpp::SerializedMessage& serialized_msg);
#endif
        // False if the bag cannot be opened.
        bool process_bag();

        rclcpp::Parameter imu_topic;
        rclcpp::Parameter bag_path;
        rclcpp::Parameter publish_rate;
        rclcpp::Parameter sample_rate;
        rclcpp::Parameter msg_type;
        rclcpp::Parameter tau_min;
        rclcpp::Parameter tau_max;
        rclcpp::Parameter taus_per_decade;

        int skip_step;
        int sample_count = 0;
        bool finished_ = false;

        // Running sum of the messages averaged into the next sample (skip_step messages per sample).
        Eigen::Vector3d group_accel = Eigen::Vector3d::Zero();
        Eigen::Vector3d group_gyro = Eigen::Vector3d::Zero();
        int group_size = 0;

        // Bag receive times of the first and last sample used, for the measured sample rate.
        int64_t first_used_stamp = 0;
        int64_t last_used_stamp = 0;
        double measured_rate = 0.0;

        // Bag receive times of the first and last message on the topic, for the IMU rate written for Kalibr.
        int64_t first_topic_stamp = 0;
        int64_t last_topic_stamp = 0;

        // Header-stamp checks (ns): stamps that go backwards, and gaps over 1.5 sample periods.
        int64_t previous_header_stamp = -1;
        int out_of_order_count = 0;
        int gap_count = 0;
        int64_t longest_gap_ns = 0;

        rosbag2_storage::StorageOptions bag_storage_options;
        rosbag2_cpp::ConverterOptions bag_converter_options;
        rosbag2_cpp::readers::SequentialReader bag_reader;
        rosbag2_storage::BagMetadata bag_info;
        std::chrono::seconds bag_length;

#ifdef ALLAN_ROS2_WITH_PX4
        using px4_vehicle_imu_status = px4_msgs::msg::VehicleImuStatus;
        using px4_sensor_combined = px4_msgs::msg::SensorCombined;
#endif
        using ros_imu = sensor_msgs::msg::Imu;
    };
}