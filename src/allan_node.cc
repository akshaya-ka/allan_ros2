#include <iostream>
#include <string>
#include <chrono>
#include <cmath>
#include <algorithm>
#include <cstdio>
#include "allan_ros2/allan_node.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>

namespace allan_ros {
    AllanNode::AllanNode():Node("allan_node") {
        std::remove(allan_write::imu_info_file);  // never leave the topic/rate of an earlier run next to this run's csv
        initialize_parameters();
        if (!configure_parameters()) {
            return;
        }
        if (!process_bag()) {
            return;
        }
        if (measured_rate <= 0.0) {
            RCLCPP_ERROR(get_logger(), "Fewer than 2 samples read from the topic, nothing to compute");
            return;
        }

        const double imu_rate = (sample_count - 1) / ((last_topic_stamp - first_topic_stamp) * 1e-9);
        allan_write::imu_info(imu_topic.as_string(), imu_rate);
        RCLCPP_INFO_STREAM(get_logger(), "Measured IMU rate (Hz) : " << imu_rate << ", written with the topic to '"
                           << allan_write::imu_info_file << "' for analysis.py");

        const auto block_sizes = compute::block_sizes(measured_rate, tau_min.as_double(), tau_max.as_double(),
                                                      taus_per_decade.as_int());
        if (block_sizes.empty()) {
            RCLCPP_ERROR(get_logger(), "No tau values fit between tau_min and tau_max at this sample rate, check 'config.yaml'");
            return;
        }
        RCLCPP_INFO_STREAM(get_logger(), "Computing variance and deviation for " << block_sizes.size() << " tau values ("
                           << block_sizes.front() / measured_rate << " s to " << block_sizes.back() / measured_rate << " s)");
        compute::allan_variance(measured_rate, block_sizes);
        RCLCPP_INFO(get_logger(), "DONE, deviation output logged to 'deviation.csv'");
        finished_ = true;
    }

    AllanNode::~AllanNode() {}

    void AllanNode::initialize_parameters() {
        this->declare_parameter("topic", "/imu");
        this->declare_parameter("bag_path", "bag");
        this->declare_parameter("publish_rate", 10);
        this->declare_parameter("sample_rate", 10);
        this->declare_parameter("msg_type", "ros");
        this->declare_parameter("tau_min", 0.1);
        this->declare_parameter("tau_max", 100.0);
        this->declare_parameter("taus_per_decade", 20);
    }

    bool AllanNode::configure_parameters() {
        imu_topic = get_parameter("topic");
        bag_path = get_parameter("bag_path");
        publish_rate = get_parameter("publish_rate");
        msg_type = get_parameter("msg_type");
        sample_rate = get_parameter("sample_rate");
        tau_min = get_parameter("tau_min");
        tau_max = get_parameter("tau_max");
        taus_per_decade = get_parameter("taus_per_decade");

        RCLCPP_INFO_STREAM_ONCE(get_logger(), "IMU Topic set to : " << imu_topic.as_string());
        RCLCPP_INFO_STREAM_ONCE(get_logger(), "IMU Sample rate set to : " << sample_rate.as_int());
        RCLCPP_INFO_STREAM_ONCE(get_logger(), "Tau range set to (s) : " << tau_min.as_double() << " to " << tau_max.as_double()
                                << ", " << taus_per_decade.as_int() << " per decade");

        if (sample_rate.as_int() < 1 || sample_rate.as_int() > publish_rate.as_int()) {
            RCLCPP_ERROR(get_logger(), "Need 1 <= sample_rate <= publish_rate, check 'config.yaml'");
            return false;
        }
        if (tau_min.as_double() <= 0.0 || tau_max.as_double() <= tau_min.as_double() || taus_per_decade.as_int() < 1) {
            RCLCPP_ERROR(get_logger(), "Need 0 < tau_min < tau_max and taus_per_decade >= 1, check 'config.yaml'");
            return false;
        }

        // Averaging (not dropping) keeps the white-noise density unchanged; see process_bag.
        skip_step = int(publish_rate.as_int() / sample_rate.as_int());
        if (skip_step > 1) {
            RCLCPP_INFO_STREAM_ONCE(get_logger(), "Averaging every " << skip_step << " messages into one sample");
        }
        // TODO : check all parameters are in the right format
        return true;
    }

    bool AllanNode::deserialize(rclcpp::SerializedMessage& serialized_msg, imu::SampleFormat& measurement) {
        // TODO : automatically detect message type using metadata
        if (msg_type.as_string() == "ros") {
            measurement = deserialize_ros(serialized_msg);
            return true;
        }
#ifdef ALLAN_ROS2_WITH_PX4
        if (msg_type.as_string() == "px4_vehicleimustatus") {
            measurement = deserialize_px4_vehicle_imu_status(serialized_msg);
            return true;
        }
        if (msg_type.as_string() == "px4_sensorcombined") {
            measurement = deserialize_px4_sensor_combined(serialized_msg);
            return true;
        }
#endif
        RCLCPP_ERROR(get_logger(), "Unknown message type, check 'config.yaml'");
        return false;
    }

#ifdef ALLAN_ROS2_WITH_PX4
    imu::SampleFormat AllanNode::deserialize_px4_vehicle_imu_status(rclcpp::SerializedMessage& serialized_msg) {
        rclcpp::Serialization<px4_vehicle_imu_status> serialization;
        px4_vehicle_imu_status deserialized_msg;

        serialization.deserialize_message(&serialized_msg, &deserialized_msg);

        imu::SampleFormat measurement;
        measurement.time_stamp = deserialized_msg.timestamp * 1000;  // PX4 stamps are in us
        measurement.linear_accel = Eigen::Vector3d(deserialized_msg.mean_accel[0],
                                                deserialized_msg.mean_accel[1], deserialized_msg.mean_accel[2]);

        measurement.angular_vel = Eigen::Vector3d(deserialized_msg.mean_gyro[0],
                                                deserialized_msg.mean_gyro[1], deserialized_msg.mean_gyro[2]);

        return measurement;
    }

    imu::SampleFormat AllanNode::deserialize_px4_sensor_combined(rclcpp::SerializedMessage& serialized_msg) {
        rclcpp::Serialization<px4_sensor_combined> serialization;
        px4_sensor_combined deserialized_msg;

        serialization.deserialize_message(&serialized_msg, &deserialized_msg);

        imu::SampleFormat measurement;
        measurement.time_stamp = deserialized_msg.timestamp * 1000;  // PX4 stamps are in us
        measurement.linear_accel = Eigen::Vector3d(deserialized_msg.accelerometer_m_s2[0],
                                                deserialized_msg.accelerometer_m_s2[1], deserialized_msg.accelerometer_m_s2[2]);

        measurement.angular_vel = Eigen::Vector3d(deserialized_msg.gyro_rad[0],
                                                deserialized_msg.gyro_rad[1], deserialized_msg.gyro_rad[2]);

        return measurement;
    }
#endif

    imu::SampleFormat AllanNode::deserialize_ros(rclcpp::SerializedMessage& serialized_msg) {
        rclcpp::Serialization<ros_imu> serialization;
        ros_imu deserialized_msg;
        serialization.deserialize_message(&serialized_msg, &deserialized_msg);

       imu::SampleFormat measurement;
        measurement.time_stamp = static_cast<uint64_t>(deserialized_msg.header.stamp.sec) * 1000000000ULL
                                 + deserialized_msg.header.stamp.nanosec;
        measurement.linear_accel = Eigen::Vector3d(deserialized_msg.linear_acceleration.x,
                                                deserialized_msg.linear_acceleration.y, deserialized_msg.linear_acceleration.z);

        measurement.angular_vel = Eigen::Vector3d(deserialized_msg.angular_velocity.x,
                                                deserialized_msg.angular_velocity.y, deserialized_msg.angular_velocity.z);

        return measurement;
    }

    static bool ends_with(std::string_view str, std::string_view suffix) {
	    return str.size() >= suffix.size() && 0 == str.compare(str.size()-suffix.size(), suffix.size(), suffix);
    }

    bool AllanNode::process_bag() {
        bag_storage_options.uri = bag_path.as_string();

        // A bag folder names its storage plugin (sqlite3 or mcap) in metadata.yaml; only a bare file needs it given.
        if (ends_with(bag_path.as_string(), ".mcap")) {
            bag_storage_options.storage_id = "mcap";
        } else if (ends_with(bag_path.as_string(), ".db3")) {
            bag_storage_options.storage_id = "sqlite3";
        } else {
            bag_storage_options.storage_id = "";
        }

        bag_converter_options.input_serialization_format = rmw_get_serialization_format();
        bag_converter_options.output_serialization_format = rmw_get_serialization_format();

        try {
            bag_reader.open(bag_storage_options, bag_converter_options);
        } catch (const std::exception& e) {
            RCLCPP_ERROR_STREAM(get_logger(), "Cannot open bag '" << bag_path.as_string() << "': " << e.what()
                                << ", check bag_path in 'config.yaml'");
            return false;
        }

        // TODO : check if bag and topic exists, if not notify and exit

        bag_info = bag_reader.get_metadata();
        bag_length = std::chrono::duration_cast<std::chrono::seconds>(bag_info.duration); 

        RCLCPP_INFO_STREAM_ONCE(get_logger(), "Bag length (Seconds): " << bag_length.count());
        RCLCPP_INFO_STREAM_ONCE(get_logger(), "Sampling data from bag...");

        while (bag_reader.has_next()) {

            auto bag_message = bag_reader.read_next();

            if (bag_message->topic_name == imu_topic.as_string()) {

                sample_count += 1;
                if (sample_count == 1) {
                    first_topic_stamp = bag_message->time_stamp;
                }
                last_topic_stamp = bag_message->time_stamp;

                rclcpp::SerializedMessage serialized_msg(*bag_message->serialized_data);
                imu::SampleFormat measurement;
                if (!deserialize(serialized_msg, measurement)) {
                    continue;
                }

                // The samples are treated as evenly spaced: count header stamps that go backwards or skip
                // more than 1.5 sample periods (dropped messages), so the user is told instead of misled.
                const int64_t header_stamp = static_cast<int64_t>(measurement.time_stamp);
                if (previous_header_stamp >= 0) {
                    const int64_t step = header_stamp - previous_header_stamp;
                    if (step < 0) {
                        out_of_order_count += 1;
                    } else if (step > 1.5e9 / publish_rate.as_int()) {
                        gap_count += 1;
                        longest_gap_ns = std::max(longest_gap_ns, step);
                    }
                }
                previous_header_stamp = header_stamp;

                // One sample per skip_step messages, their mean: keeping only one message would leave the
                // others' white noise unaveraged and inflate the noise density by sqrt(skip_step).
                group_accel += measurement.linear_accel;
                group_gyro += measurement.angular_vel;
                group_size += 1;
                if (sample_count % skip_step != 0) {
                    continue;
                }
                measurement.linear_accel = group_accel / group_size;
                measurement.angular_vel = group_gyro / group_size;
                group_accel.setZero();
                group_gyro.setZero();
                group_size = 0;

                if (imu::sample_buffer.empty()) {
                    first_used_stamp = bag_message->time_stamp;
                }
                last_used_stamp = bag_message->time_stamp;

                imu::sample_buffer.emplace_back(measurement);
            }
        }

        auto buffer_length = (int)imu::sample_buffer.size();
        RCLCPP_INFO_STREAM_ONCE(get_logger(), "Total samples : " << buffer_length);

        if (out_of_order_count > 0 || gap_count > 0) {
            RCLCPP_WARN_STREAM(get_logger(), "Header stamps: " << out_of_order_count << " out of order, " << gap_count
                               << " gaps longer than 1.5 sample periods (longest " << longest_gap_ns * 1e-9
                               << " s). Samples are used as if evenly spaced, so many or long gaps bias the result");
        }

        if (buffer_length < 2 || last_used_stamp <= first_used_stamp) {
            return true;
        }

        // tau = samples per block / measured rate, so dropped messages do not skew tau
        const double span_s = (last_used_stamp - first_used_stamp) * 1e-9;
        measured_rate = (buffer_length - 1) / span_s;
        const double configured_rate = double(publish_rate.as_int()) / skip_step;
        RCLCPP_INFO_STREAM_ONCE(get_logger(), "Measured sample rate (Hz) : " << measured_rate << ", used for tau");

        if (std::abs(measured_rate / configured_rate - 1.0) > 0.01) {
            RCLCPP_WARN_STREAM(get_logger(), "Measured sample rate " << measured_rate << " Hz differs from the configured "
                               << configured_rate << " Hz by more than 1%, check publish_rate / sample_rate in 'config.yaml'");
        }
        if (tau_max.as_double() > span_s / 10.0) {
            RCLCPP_WARN_STREAM(get_logger(), "tau_max is above 1/10 of the data length (" << span_s
                               << " s): the longest taus average fewer than 10 blocks and are noisy");
        }
        return true;
    }
} // namespace allan_ros
