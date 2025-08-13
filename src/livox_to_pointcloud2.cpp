#include "livox_to_pointcloud2.hpp"

LivoxToPointCloud2::LivoxToPointCloud2() : Node("livox_to_pointcloud2")
{
    RCLCPP_INFO(this->get_logger(), "Initializing Livox to PointCloud2 converter...");
    
    this->declare_parameter("input_topic", "/livox/lidar");
    this->declare_parameter("output_topic", "/livox/lidar_pointcloud2");
    this->declare_parameter("queue_size", 10);
    
    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    queue_size_ = this->get_parameter("queue_size").as_int();
    
    RCLCPP_INFO(this->get_logger(), "Configuration:");
    RCLCPP_INFO(this->get_logger(), "  Input topic: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Output topic: %s", output_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "  Queue size: %d", queue_size_);
    
    setupPointFields();
    
    // Configure QoS for point cloud data
    auto qos = rclcpp::QoS(queue_size_)
        .reliability(rclcpp::ReliabilityPolicy::BestEffort)
        .durability(rclcpp::DurabilityPolicy::Volatile)
        .history(rclcpp::HistoryPolicy::KeepLast);
    
    RCLCPP_INFO(this->get_logger(), "Using BEST_EFFORT QoS for point cloud data (no deadline)");
    
    publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);
    subscription_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
        input_topic_, qos, 
        std::bind(&LivoxToPointCloud2::callback, this, std::placeholders::_1));
    
    RCLCPP_INFO(this->get_logger(), "Livox to PointCloud2 converter initialized successfully");
}

void LivoxToPointCloud2::setupPointFields()
{
    struct FieldInfo {
        const char* name;
        uint32_t offset;
        uint8_t datatype;
    };
    
    const FieldInfo fields[] = {
        {"x", 0, sensor_msgs::msg::PointField::FLOAT32},
        {"y", 4, sensor_msgs::msg::PointField::FLOAT32},
        {"z", 8, sensor_msgs::msg::PointField::FLOAT32},
        {"intensity", 12, sensor_msgs::msg::PointField::FLOAT32},
        {"tag", 16, sensor_msgs::msg::PointField::UINT8},
        {"line", 17, sensor_msgs::msg::PointField::UINT8}
    };
    
    point_fields_.resize(6);
    for (size_t i = 0; i < 6; ++i) {
        point_fields_[i].name = fields[i].name;
        point_fields_[i].offset = fields[i].offset;
        point_fields_[i].datatype = fields[i].datatype;
        point_fields_[i].count = 1;
    }
    
    RCLCPP_DEBUG(this->get_logger(), "Point fields configured: x, y, z, intensity, tag, line");
}

void LivoxToPointCloud2::callback(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
{
    if (!msg || msg->points.empty()) {
        RCLCPP_WARN(this->get_logger(), "Received empty or invalid Livox message");
        return;
    }
    
    RCLCPP_DEBUG(this->get_logger(), "Received Livox data with %u points", msg->point_num);
    
    sensor_msgs::msg::PointCloud2 output;
    output.header = msg->header;
    output.header.frame_id = "base_link";
    output.fields = point_fields_;
    output.point_step = 18;
    output.row_step = output.point_step * msg->point_num;
    output.width = msg->point_num;
    output.height = 1;
    output.is_bigendian = false;
    output.is_dense = true;
    output.data.resize(output.row_step);

    uint8_t* raw_data_ptr = output.data.data();
    for (const auto& point : msg->points) {
        *reinterpret_cast<float*>(raw_data_ptr) = point.x;
        *reinterpret_cast<float*>(raw_data_ptr + 4) = point.y;
        *reinterpret_cast<float*>(raw_data_ptr + 8) = point.z;
        *reinterpret_cast<float*>(raw_data_ptr + 12) = static_cast<float>(point.reflectivity);
        *(raw_data_ptr + 16) = point.tag;
        *(raw_data_ptr + 17) = point.line;
        raw_data_ptr += output.point_step;
    }

    publisher_->publish(output);
    RCLCPP_DEBUG(this->get_logger(), "Published PointCloud2 with %u points", msg->point_num);
}
