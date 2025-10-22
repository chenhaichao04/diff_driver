#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <libserial/SerialPort.h>

#include <string>
#include <thread>
#include <mutex>
#include <cmath>
#include <chrono>
#include <atomic>
#include <iostream>
#include <algorithm> // for std::clamp
#include <vector>

// Constants
const double G_TO_MS2 = 9.80665;
const double DEG_TO_RAD = M_PI / 180.0;

class DiffDriveController : public rclcpp::Node
{
public:
    DiffDriveController() : Node("diff_drive_node"), hall_port_(), imu_port_(), motor_port_()
    {
        // Declare and get parameters
        declare_parameters();
        get_parameters();

        // Setup ROS publishers, subscribers, and timers
        odom_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
        imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 10);
        cmd_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
            cmd_vel_topic_, 10, std::bind(&DiffDriveController::cmd_vel_callback, this, std::placeholders::_1));

        odom_publish_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / odom_publish_rate_)),
            std::bind(&DiffDriveController::publish_odometry, this));
        
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        // Add a debug timer if enabled
        if (this->get_parameter("debug_odom").as_bool()) {
            debug_timer_ = this->create_wall_timer(
                std::chrono::seconds(1),
                std::bind(&DiffDriveController::debug_odometry_callback, this));
            RCLCPP_INFO(this->get_logger(), "Odometry debug printing is enabled (1s interval).");
        }

        // Initialize state variables
        x_ = 0.0;
        y_ = 0.0;
        theta_ = 0.0;
        last_odom_time_ = this->get_clock()->now();

        // Start serial communication and processing threads
        run_threads_ = true;
        hall_thread_ = std::thread(&DiffDriveController::hall_sensor_thread, this);
        imu_thread_ = std::thread(&DiffDriveController::imu_sensor_thread, this);

        RCLCPP_INFO(this->get_logger(), "Differential Drive Controller has been initialized.");
    }

    ~DiffDriveController()
    {
        run_threads_ = false;
        if (hall_thread_.joinable()) {
            hall_thread_.join();
        }
        if (imu_thread_.joinable()) {
            imu_thread_.join();
        }

        if (hall_port_.IsOpen()) {
            hall_port_.Close();
        }
        if (imu_port_.IsOpen()) {
            imu_port_.Close();
        }
        if (motor_port_.IsOpen()) {
            motor_port_.Close();
        }
        RCLCPP_INFO(this->get_logger(), "Differential Drive Controller has been shut down.");
    }

private:
    // Helper function to convert integer baud rate to LibSerial enum
    LibSerial::BaudRate convert_baud_rate(int baud_rate)
    {
        switch (baud_rate) {
            case 115200: return LibSerial::BaudRate::BAUD_115200;
            case 57600:  return LibSerial::BaudRate::BAUD_57600;
            case 38400:  return LibSerial::BaudRate::BAUD_38400;
            case 19200:  return LibSerial::BaudRate::BAUD_19200;
            case 9600:   return LibSerial::BaudRate::BAUD_9600;
            default:
                RCLCPP_ERROR(this->get_logger(), "Unsupported baud rate: %d. Using default.", baud_rate);
                return LibSerial::BaudRate::BAUD_DEFAULT;
        }
    }

    // Parameter declaration
    void declare_parameters()
    {
        this->declare_parameter<double>("wheel_base", 0.127);
        this->declare_parameter<double>("wheel_radius", 0.03);
        this->declare_parameter<int>("ticks_per_revolution", 1760);
        this->declare_parameter<double>("max_linear_velocity", 0.5);
        this->declare_parameter<double>("max_angular_velocity", 2.5);
        this->declare_parameter<int>("max_pwm", 400);
        this->declare_parameter<int>("min_pwm_move", 50);
        this->declare_parameter<std::string>("hall_port", "/dev/ttyS1");
        this->declare_parameter<int>("hall_baudrate", 115200);
        this->declare_parameter<std::string>("imu_port", "/dev/ttyACM0");
        this->declare_parameter<int>("imu_baudrate", 115200);
        this->declare_parameter<std::string>("motor_port", "/dev/ttyS1");
        this->declare_parameter<int>("motor_baudrate", 115200);
        this->declare_parameter<std::string>("odom_topic", "/odom_wheel");
        this->declare_parameter<std::string>("imu_topic", "/imu");
        this->declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
        this->declare_parameter<std::string>("odom_frame_id", "odom");
        this->declare_parameter<std::string>("base_frame_id", "base_footprint");
        this->declare_parameter<std::string>("imu_frame_id", "imu_link");
        this->declare_parameter<double>("odom_publish_rate", 30.0);
        this->declare_parameter<double>("accel_resolution", 0.000122);
        this->declare_parameter<double>("gyro_resolution", 0.015259);
        this->declare_parameter<std::vector<long int>>("accel_offset", std::vector<long int>{0, 0, 0});
        this->declare_parameter<std::vector<long int>>("gyro_offset", std::vector<long int>{0, 0, 0});
        this->declare_parameter<bool>("debug_odom", true);
    }

    // Parameter retrieval
    void get_parameters()
    {
        this->get_parameter("wheel_base", wheel_base_);
        this->get_parameter("wheel_radius", wheel_radius_);
        this->get_parameter("ticks_per_revolution", ticks_per_revolution_);
        this->get_parameter("max_linear_velocity", max_linear_velocity_);
        this->get_parameter("max_angular_velocity", max_angular_velocity_);
        this->get_parameter("max_pwm", max_pwm_);
        this->get_parameter("min_pwm_move", min_pwm_move_);
        this->get_parameter("hall_port", hall_port_name_);
        this->get_parameter("hall_baudrate", hall_baudrate_);
        this->get_parameter("imu_port", imu_port_name_);
        this->get_parameter("imu_baudrate", imu_baudrate_);
        this->get_parameter("motor_port", motor_port_name_);
        this->get_parameter("motor_baudrate", motor_baudrate_);
        this->get_parameter("odom_topic", odom_topic_);
        this->get_parameter("imu_topic", imu_topic_);
        this->get_parameter("cmd_vel_topic", cmd_vel_topic_);
        this->get_parameter("odom_frame_id", odom_frame_id_);
        this->get_parameter("base_frame_id", base_frame_id_);
        this->get_parameter("imu_frame_id", imu_frame_id_);
        this->get_parameter("odom_publish_rate", odom_publish_rate_);
        this->get_parameter("accel_resolution", accel_resolution_);
        this->get_parameter("gyro_resolution", gyro_resolution_);
        this->get_parameter("accel_offset", accel_offset_);
        this->get_parameter("gyro_offset", gyro_offset_);

        if (accel_offset_.size() != 3 || gyro_offset_.size() != 3) {
            RCLCPP_FATAL(this->get_logger(), "IMU offsets must be provided as arrays of 3 integers. Shutting down.");
            rclcpp::shutdown();
            return;
        }

        distance_per_tick_ = (2.0 * M_PI * wheel_radius_) / ticks_per_revolution_;
        max_wheel_speed_ = max_linear_velocity_ / wheel_radius_;
    }

    // Thread for reading and parsing Hall sensor data
    void hall_sensor_thread()
    {
        try {
            hall_port_.Open(hall_port_name_);
            hall_port_.SetBaudRate(convert_baud_rate(hall_baudrate_));
            hall_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
            hall_port_.SetParity(LibSerial::Parity::PARITY_NONE);
            hall_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open Hall sensor port %s: %s", hall_port_name_.c_str(), e.what());
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully opened Hall sensor port: %s", hall_port_name_.c_str());
        
        while (run_threads_ && rclcpp::ok()) {
            try {
                // Use ReadLine for robust, line-based data acquisition.
                std::string packet;
                hall_port_.ReadLine(packet, '\n', 100); // Wait up to 100ms for a line

                // Trim potential carriage return '\r' if line ending is \r\n
                if (!packet.empty() && packet.back() == '\r') {
                    packet.pop_back();
                }

                if (packet.find("$MAll:") != std::string::npos && packet.find('#') != std::string::npos) {
                    long left_ticks, right_ticks;
                    int dummy1, dummy2;
                    int items = sscanf(packet.c_str(), "$MAll:%ld,%d,%ld,%d#", &left_ticks, &dummy1, &right_ticks, &dummy2);
                    
                    if (items == 4) {
                        std::lock_guard<std::mutex> lock(odom_mutex_);
                        cumulative_left_ticks_.store(left_ticks);
                        cumulative_right_ticks_.store(right_ticks);
                    } else {
                        RCLCPP_WARN(this->get_logger(), "Failed to parse Hall data packet: %s", packet.c_str());
                    }
                }
            } catch (const LibSerial::ReadTimeout&) {
                // This is an expected condition when no new line arrives in time. 
                // The ReadLine function itself provides the blocking wait, so no sleep is needed here.
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Fatal error in Hall sensor thread: %s. Port may be disconnected.", e.what());
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
    }

    // Thread for reading and parsing IMU data
    void imu_sensor_thread()
    {
        try {
            imu_port_.Open(imu_port_name_);
            imu_port_.SetBaudRate(convert_baud_rate(imu_baudrate_));
            imu_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
            imu_port_.SetParity(LibSerial::Parity::PARITY_NONE);
            imu_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open IMU port %s: %s", imu_port_name_.c_str(), e.what());
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully opened IMU port: %s", imu_port_name_.c_str());
        
        while (run_threads_ && rclcpp::ok()) {
            try {
                 // Use ReadLine for robust, line-based data acquisition.
                std::string packet;
                imu_port_.ReadLine(packet, '\n', 100); // Wait up to 100ms for a line

                // Trim potential carriage return '\r'
                if (!packet.empty() && packet.back() == '\r') {
                    packet.pop_back();
                }
                
                if (packet.find("Ax=") != std::string::npos && packet.find("Gz=") != std::string::npos) {
                    int raw_ax, raw_ay, raw_az, raw_gx, raw_gy, raw_gz;
                    int items = sscanf(packet.c_str(), "Ax=%d;Ay=%d;Az=%d;Gx=%d;Gy=%d;Gz=%d",
                                      &raw_ax, &raw_ay, &raw_az, &raw_gx, &raw_gy, &raw_gz);

                    if (items == 6) {
                        // Apply calibration offsets before converting to physical units
                        raw_ax -= accel_offset_[0];
                        raw_ay -= accel_offset_[1];
                        raw_az -= accel_offset_[2];
                        
                        raw_gx -= gyro_offset_[0];
                        raw_gy -= gyro_offset_[1];
                        raw_gz -= gyro_offset_[2];

                        auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();
                        imu_msg->header.stamp = this->get_clock()->now();
                        imu_msg->header.frame_id = imu_frame_id_;

                        imu_msg->linear_acceleration.x = raw_ax * accel_resolution_ * G_TO_MS2;
                        imu_msg->linear_acceleration.y = raw_ay * accel_resolution_ * G_TO_MS2;
                        imu_msg->linear_acceleration.z = raw_az * accel_resolution_ * G_TO_MS2;

                        imu_msg->angular_velocity.x = raw_gx * gyro_resolution_ * DEG_TO_RAD;
                        imu_msg->angular_velocity.y = raw_gy * gyro_resolution_ * DEG_TO_RAD;
                        imu_msg->angular_velocity.z = raw_gz * gyro_resolution_ * DEG_TO_RAD;
                        
                        imu_msg->orientation.w = 1.0;
                        imu_msg->orientation_covariance[0] = -1.0;

                        imu_msg->angular_velocity_covariance[0] = 0.001;
                        imu_msg->angular_velocity_covariance[4] = 0.001;
                        imu_msg->angular_velocity_covariance[8] = 0.001;
                        imu_msg->linear_acceleration_covariance[0] = 0.01;
                        imu_msg->linear_acceleration_covariance[4] = 0.01;
                        imu_msg->linear_acceleration_covariance[8] = 0.01;

                        imu_publisher_->publish(std::move(imu_msg));
                    } else {
                         RCLCPP_WARN(this->get_logger(), "Failed to parse IMU data packet: %s", packet.c_str());
                    }
                }
            } catch (const LibSerial::ReadTimeout&) {
                // This is an expected condition. The ReadLine function provides the wait. No sleep needed.
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Fatal error in IMU sensor thread: %s. Port may be disconnected.", e.what());
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
    }

    // Publish odometry at a fixed rate
    void publish_odometry()
    {
        rclcpp::Time current_time = this->get_clock()->now();
        double dt = (current_time - last_odom_time_).seconds();
        if (dt < 0.001) return; // Avoid division by zero

        long current_left_ticks, current_right_ticks;
        {
            std::lock_guard<std::mutex> lock(odom_mutex_);
            current_left_ticks = cumulative_left_ticks_.load();
            current_right_ticks = cumulative_right_ticks_.load();
        }

        // Initialize last ticks if this is the first run
        if (!last_left_ticks_initialized_) {
            last_left_ticks_ = current_left_ticks;
            last_right_ticks_ = current_right_ticks;
            last_left_ticks_initialized_ = true;
            last_odom_time_ = current_time;
            return;
        }

        long delta_left_ticks = current_left_ticks - last_left_ticks_;
        long delta_right_ticks = current_right_ticks - last_right_ticks_;

        double dist_left = delta_left_ticks * distance_per_tick_;
        double dist_right = delta_right_ticks * distance_per_tick_;
        double dist_robot = (dist_left + dist_right) / 2.0;
        double delta_theta = (dist_right - dist_left) / wheel_base_;

        x_ += dist_robot * cos(theta_ + delta_theta / 2.0);
        y_ += dist_robot * sin(theta_ + delta_theta / 2.0);
        theta_ += delta_theta;
        
        // Normalize theta to be within [-PI, PI]
        theta_ = atan2(sin(theta_), cos(theta_));

        // Calculate velocities for the Twist part of the Odometry message
        double vx = dist_robot / dt;
        double vth = delta_theta / dt;

        // Create and populate the Odometry message
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = current_time;
        odom_msg.header.frame_id = odom_frame_id_;
        odom_msg.child_frame_id = base_frame_id_;

        tf2::Quaternion q;
        q.setRPY(0, 0, theta_);
        odom_msg.pose.pose.orientation.x = q.x();
        odom_msg.pose.pose.orientation.y = q.y();
        odom_msg.pose.pose.orientation.z = q.z();
        odom_msg.pose.pose.orientation.w = q.w();
        odom_msg.pose.pose.position.x = x_;
        odom_msg.pose.pose.position.y = y_;
        odom_msg.pose.pose.position.z = 0.0;

        odom_msg.twist.twist.linear.x = vx;
        odom_msg.twist.twist.angular.z = vth;

        // Populate covariance matrices (example values)
        odom_msg.pose.covariance[0] = 0.01;
        odom_msg.pose.covariance[7] = 0.01;
        odom_msg.pose.covariance[35] = 0.03;
        odom_msg.twist.covariance[0] = 0.01;
        odom_msg.twist.covariance[35] = 0.03;

        odom_publisher_->publish(odom_msg);

        // Broadcast the transform from odom to base_link
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = current_time;
        t.header.frame_id = odom_frame_id_;
        t.child_frame_id = base_frame_id_;
        t.transform.translation.x = x_;
        t.transform.translation.y = y_;
        t.transform.translation.z = 0.0;
        t.transform.rotation = odom_msg.pose.pose.orientation;
        tf_broadcaster_->sendTransform(t);

        // Update last state for next iteration
        last_left_ticks_ = current_left_ticks;
        last_right_ticks_ = current_right_ticks;
        last_odom_time_ = current_time;
    }

    // Callback for /cmd_vel subscriber
    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        double linear_vel = msg->linear.x;
        double angular_vel = msg->angular.z;

        // Inverse kinematics
        double left_wheel_vel_ms = linear_vel - (angular_vel * wheel_base_ / 2.0);
        double right_wheel_vel_ms = linear_vel + (angular_vel * wheel_base_ / 2.0);

        // Convert to wheel angular velocities
        double left_wheel_omega = left_wheel_vel_ms / wheel_radius_;
        double right_wheel_omega = right_wheel_vel_ms / wheel_radius_;
        
        // Convert to PWM
        int left_pwm = velocity_to_pwm(left_wheel_omega);
        int right_pwm = velocity_to_pwm(right_wheel_omega);

        send_motor_commands(left_pwm, right_pwm);
    }
    
    // Smooth velocity to PWM conversion algorithm
    int velocity_to_pwm(double omega) {
        if (std::abs(omega) < 0.01) {
            return 0;
        }

        double speed_ratio = std::abs(omega) / max_wheel_speed_;
        if (speed_ratio > 1.0) {
            speed_ratio = 1.0;
        }

        int pwm_magnitude = min_pwm_move_ + static_cast<int>(speed_ratio * (max_pwm_ - min_pwm_move_));
        int final_pwm = (omega > 0) ? pwm_magnitude : -pwm_magnitude;
        return std::clamp(final_pwm, -max_pwm_, max_pwm_);
    }

    // Send motor commands via serial port
    void send_motor_commands(int left_pwm, int right_pwm)
    {
        // Per user feedback, send signed PWM directly. 2nd and 4th params are meaningless placeholders.
        std::string command = "$spd:" + std::to_string(left_pwm) + ",0," +
                              std::to_string(right_pwm) + ",0#\n";
        
        // Log the command being sent for real-time debugging
        RCLCPP_INFO(this->get_logger(), "Sending motor command: %s", command.c_str());

        try {
            if (hall_port_.IsOpen()) {
                hall_port_.Write(command);
            } else {
                RCLCPP_WARN(this->get_logger(), "Motor port (%s) is not open. Cannot send commands.", hall_port_name_.c_str());
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), "Failed to send motor command: %s", e.what());
        }
    }

    // New debug callback function
    void debug_odometry_callback()
    {
        double theta_deg = theta_ * 180.0 / M_PI;
        RCLCPP_INFO(this->get_logger(),
                    "Debug Odom Pose -> Position: [x: %.3f, y: %.3f], Orientation: [theta_rad: %.3f, theta_deg: %.2f]",
                    x_, y_, theta_, theta_deg);
    }

    // ROS Communication
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
    rclcpp::TimerBase::SharedPtr odom_publish_timer_;
    rclcpp::TimerBase::SharedPtr debug_timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Threads and synchronization
    std::thread hall_thread_;
    std::thread imu_thread_;
    std::atomic<bool> run_threads_;
    std::mutex odom_mutex_;

    // Serial Ports
    LibSerial::SerialPort hall_port_;
    LibSerial::SerialPort imu_port_;
    LibSerial::SerialPort motor_port_;

    // Robot Parameters
    double wheel_base_, wheel_radius_, distance_per_tick_, max_wheel_speed_;
    int ticks_per_revolution_, max_pwm_, min_pwm_move_;
    double max_linear_velocity_, max_angular_velocity_;
    std::string hall_port_name_, imu_port_name_, motor_port_name_;
    int hall_baudrate_, imu_baudrate_, motor_baudrate_;
    std::string odom_topic_, imu_topic_, cmd_vel_topic_;
    std::string odom_frame_id_, base_frame_id_, imu_frame_id_;
    double odom_publish_rate_;
    double accel_resolution_, gyro_resolution_;
    std::vector<long int> accel_offset_;
    std::vector<long int> gyro_offset_;

    // State
    double x_, y_, theta_;
    rclcpp::Time last_odom_time_;
    
    // Atomic variables for thread-safe tick updates
    std::atomic<long> cumulative_left_ticks_{0};
    std::atomic<long> cumulative_right_ticks_{0};
    
    // Odometry calculation state
    long last_left_ticks_{0};
    long last_right_ticks_{0};
    bool last_left_ticks_initialized_{false};
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DiffDriveController>());
    rclcpp::shutdown();
    return 0;
}


