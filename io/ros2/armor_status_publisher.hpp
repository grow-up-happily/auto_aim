#ifndef IO__ARMOR_STATUS_PUBLISHER_HPP
#define IO__ARMOR_STATUS_PUBLISHER_HPP

#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/int32.hpp"

namespace io
{

/**
 * @brief 装甲板检测状态发布者
 *
 * 独立的ROS2节点，用于发布装甲板检测状态信息。
 * 与 Publish2Nav 解耦，遵循单一职责原则。
 *
 * 发布话题：
 *   - /armor_detected_count (std_msgs/Int32): 检测到的装甲板数量
 */
class ArmorStatusPublisher : public rclcpp::Node
{
public:
  /**
   * @brief 构造函数
   * @param node_name 节点名称，默认为 "armor_status_publisher"
   */
  explicit ArmorStatusPublisher(const std::string & node_name = "armor_status_publisher");

  ~ArmorStatusPublisher();

  /**
   * @brief 发布装甲板检测数量
   * @param count 检测到的装甲板数量，0表示未检测到
   */
  void publish_count(int count);

  /**
   * @brief 启动节点spin（阻塞）
   */
  void start();

private:
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr count_publisher_;
};

}  // namespace io

#endif  // IO__ARMOR_STATUS_PUBLISHER_HPP
