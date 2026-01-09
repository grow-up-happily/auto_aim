#ifndef IO__ROS2_HPP
#define IO__ROS2_HPP

#include "armor_status_publisher.hpp"
#include "publish2nav.hpp"
#include "subscribe2nav.hpp"
#include "cmd_vel_subscriber.hpp"

namespace io
{
class ROS2
{
public:
  ROS2();

  ~ROS2();

  void publish(const Eigen::Vector4d & target_pos);

  std::vector<int8_t> subscribe_enemy_status();

  std::pair<float, float> get_cmd_vel();

  std::vector<int8_t> subscribe_autoaim_target();

  /**
   * @brief 发布装甲板检测数量
   * @param count 检测到的装甲板数量
   */
  void publish_armor_count(int count);

  template <typename T>
  std::shared_ptr<rclcpp::Publisher<T>> create_publisher(
    const std::string & node_name, const std::string & topic_name, size_t queue_size)
  {
    auto node = std::make_shared<rclcpp::Node>(node_name);

    auto publisher = node->create_publisher<T>(topic_name, queue_size);

    // 运行一个单独的线程来 spin 这个节点，确保消息可以被正确发布
    std::thread([node]() { rclcpp::spin(node); }).detach();

    return publisher;
  }

private:
  std::shared_ptr<Publish2Nav> publish2nav_;
  std::shared_ptr<Subscribe2Nav> subscribe2nav_;
  std::shared_ptr<ArmorStatusPublisher> armor_status_pub_;
  std::shared_ptr<CmdVelSubscriber> cmd_vel_sub_;

  std::unique_ptr<std::thread> publish_spin_thread_;
  std::unique_ptr<std::thread> subscribe_spin_thread_;
  std::unique_ptr<std::thread> armor_status_spin_thread_;
  std::unique_ptr<std::thread> cmd_vel_spin_thread_;
};

}  // namespace io
#endif