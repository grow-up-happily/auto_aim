#include "armor_status_publisher.hpp"

namespace io
{

ArmorStatusPublisher::ArmorStatusPublisher(const std::string & node_name) : Node(node_name)
{
  // 创建发布者，话题名: /armor_detected_count，队列大小: 10
  count_publisher_ = this->create_publisher<std_msgs::msg::Int32>("armor_detected_count", 10);

  RCLCPP_INFO(this->get_logger(), "ArmorStatusPublisher initialized, publishing to /armor_detected_count");
}

ArmorStatusPublisher::~ArmorStatusPublisher()
{
  RCLCPP_INFO(this->get_logger(), "ArmorStatusPublisher shutting down.");
}

void ArmorStatusPublisher::publish_count(int count)
{
  auto msg = std_msgs::msg::Int32();
  msg.data = count;
  count_publisher_->publish(msg);
}

void ArmorStatusPublisher::start()
{
  RCLCPP_INFO(this->get_logger(), "ArmorStatusPublisher starting to spin...");
  rclcpp::spin(this->shared_from_this());
}

}  // namespace io
