#ifndef IO__SUBSCRIBE2NAV_HPP
#define IO__SUBSCRIBE2NAV_HPP

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/timer.hpp>
#include <std_msgs/msg/int8_multi_array.hpp>
#include <vector>

#include "tools/thread_safe_queue.hpp"

namespace io
{
class Subscribe2Nav : public rclcpp::Node
{
public:
  Subscribe2Nav();

  ~Subscribe2Nav();

  void start();

  std::vector<int8_t> subscribe_enemy_status();
  std::vector<int8_t> subscribe_autoaim_target();

private:
  void enemy_status_callback(const std_msgs::msg::Int8MultiArray::SharedPtr msg);
  void autoaim_target_callback(const std_msgs::msg::Int8MultiArray::SharedPtr msg);

  int enemy_status_counter_;
  int autoaim_target_counter_;

  rclcpp::TimerBase::SharedPtr enemy_status_timer_;
  rclcpp::TimerBase::SharedPtr autoaim_target_timer_;

  rclcpp::Subscription<std_msgs::msg::Int8MultiArray>::SharedPtr enemy_status_subscription_;
  rclcpp::Subscription<std_msgs::msg::Int8MultiArray>::SharedPtr autoaim_target_subscription_;

  tools::ThreadSafeQueue<std_msgs::msg::Int8MultiArray> enemy_statue_queue_;
  tools::ThreadSafeQueue<std_msgs::msg::Int8MultiArray> autoaim_target_queue_;
};
}  // namespace io

#endif  // IO__SUBSCRIBE2NAV_HPP
