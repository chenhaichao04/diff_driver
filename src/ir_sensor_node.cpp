#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <libserial/SerialPort.h>
#include <string>
#include <vector>
#include <thread>
#include <chrono>

const double DEG_TO_RAD = M_PI / 180.0;

class IRSensorNode : public rclcpp::Node
{
public:
    IRSensorNode() : Node("ir_sensor_node"), serial_port_()
    {
        // 声明参数
        this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
        this->declare_parameter<int>("baud_rate", 115200);
        this->declare_parameter<double>("min_range", 0.02); // 2cm
        this->declare_parameter<double>("max_range", 0.30); // 30cm
        this->declare_parameter<double>("field_of_view", 35.0); // 35 degrees

        // 获取参数
        port_name_ = this->get_parameter("port").as_string();
        baud_rate_ = this->get_parameter("baud_rate").as_int();
        min_range_ = this->get_parameter("min_range").as_double();
        max_range_ = this->get_parameter("max_range").as_double();
        field_of_view_rad_ = this->get_parameter("field_of_view").as_double() * DEG_TO_RAD;

        // 创建发布者
        publishers_["/ir/front_right"] = this->create_publisher<sensor_msgs::msg::Range>("/ir/front_right", 10);
        publishers_["/ir/front_left"] = this->create_publisher<sensor_msgs::msg::Range>("/ir/front_left", 10);
        publishers_["/ir/left"] = this->create_publisher<sensor_msgs::msg::Range>("/ir/left", 10);
        publishers_["/ir/right"] = this->create_publisher<sensor_msgs::msg::Range>("/ir/right", 10);

        // 初始化传感器Frame ID
        frame_ids_ = {"ir_front_right_link", "ir_front_left_link", "ir_left_link", "ir_right_link"};

        // 启动串口读取线程
        run_thread_ = true;
        serial_thread_ = std::thread(&IRSensorNode::serial_read_thread, this);

        RCLCPP_INFO(this->get_logger(), "IR Sensor Node has been initialized.");
    }

    ~IRSensorNode()
    {
        run_thread_ = false;
        if (serial_thread_.joinable()) {
            serial_thread_.join();
        }
        if (serial_port_.IsOpen()) {
            serial_port_.Close();
        }
        RCLCPP_INFO(this->get_logger(), "IR Sensor Node has been shut down.");
    }

private:
    void serial_read_thread()
    {
        try {
            serial_port_.Open(port_name_);
            serial_port_.SetBaudRate(LibSerial::BaudRate::BAUD_115200);
            serial_port_.SetCharacterSize(LibSerial::CharacterSize::CHAR_SIZE_8);
            serial_port_.SetParity(LibSerial::Parity::PARITY_NONE);
            serial_port_.SetStopBits(LibSerial::StopBits::STOP_BITS_1);
        } catch (const std::exception& e) {
            RCLCPP_FATAL(this->get_logger(), "Failed to open serial port %s: %s", port_name_.c_str(), e.what());
            rclcpp::shutdown();
            return;
        }

        RCLCPP_INFO(this->get_logger(), "Successfully opened serial port: %s", port_name_.c_str());

        std::string buffer;
        while (run_thread_ && rclcpp::ok()) {
            try {
                if (serial_port_.IsDataAvailable()) {
                    char next_char;
                    serial_port_.ReadByte(next_char, 100); // 100ms timeout
                    buffer += next_char;

                    // 寻找数据包的起始和结束标记
                    size_t start_pos = buffer.find('#');
                    size_t end_pos = buffer.find('*');

                    if (start_pos != std::string::npos && end_pos != std::string::npos && start_pos < end_pos) {
                        // 提取数据部分
                        std::string data = buffer.substr(start_pos + 1, end_pos - start_pos - 1);
                        
                        if (data.length() == 4) {
                            RCLCPP_DEBUG(this->get_logger(), "Parsed IR data: %s", data.c_str());
                            process_ir_data(data);
                        } else {
                            RCLCPP_WARN(this->get_logger(), "Invalid data length: %s", data.c_str());
                        }

                        // 从缓冲区移除已处理的数据包
                        buffer.erase(0, end_pos + 1);
                    } else if (buffer.length() > 100) { // 防止缓冲区无限增长
                        RCLCPP_WARN(this->get_logger(), "Buffer overflow, clearing buffer.");
                        buffer.clear();
                    }
                } else {
                    // 没有数据时短暂休眠
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                }
            } catch (const LibSerial::ReadTimeout&) {
                // 读取超时是正常情况，继续循环
            } catch (const std::exception& e) {
                RCLCPP_ERROR(this->get_logger(), "Error in serial thread: %s", e.what());
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
    }

    void process_ir_data(const std::string& data)
    {
        if (data.length() != 4) return;

        // 数据分别对应 front_right, front_left, left, right
        publish_range_message(0, data[0]); // front_right
        publish_range_message(1, data[1]); // front_left
        publish_range_message(2, data[2]); // left
        publish_range_message(3, data[3]); // right
    }

    void publish_range_message(int index, char value)
    {
        auto msg = std::make_unique<sensor_msgs::msg::Range>();
        msg->header.stamp = this->get_clock()->now();
        msg->header.frame_id = frame_ids_[index];

        msg->radiation_type = sensor_msgs::msg::Range::INFRARED;
        msg->field_of_view = field_of_view_rad_;
        msg->min_range = min_range_;
        msg->max_range = max_range_;

        // '0' 代表有障碍物 -> 最小距离
        // '1' 代表无障碍物 -> 最大距离
        msg->range = (value == '0') ? min_range_ : max_range_;

        // 根据索引获取对应的发布者
        auto topic_name = std::next(publishers_.begin(), index)->first;
        publishers_[topic_name]->publish(std::move(msg));
    }

    // 串口相关
    LibSerial::SerialPort serial_port_;
    std::string port_name_;
    int baud_rate_;
    std::thread serial_thread_;
    std::atomic<bool> run_thread_;

    // ROS发布者
    std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr> publishers_;
    std::vector<std::string> frame_ids_;

    // 传感器参数
    double min_range_;
    double max_range_;
    double field_of_view_rad_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IRSensorNode>());
    rclcpp::shutdown();
    return 0;
}