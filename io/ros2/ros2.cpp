#include "ros2.hpp"
namespace io
{
ROS2::ROS2()
{
  rclcpp::init(0, nullptr);

  publish2nav_ = std::make_shared<Publish2Nav>();

  subscribe2nav_ = std::make_shared<Subscribe2Nav>();

  armor_status_pub_ = std::make_shared<ArmorStatusPublisher>();

  publish_spin_thread_ = std::make_unique<std::thread>([this]() { publish2nav_->start(); });

  subscribe_spin_thread_ = std::make_unique<std::thread>([this]() { subscribe2nav_->start(); });

  armor_status_spin_thread_ = std::make_unique<std::thread>([this]() { armor_status_pub_->start(); });

  cmd_vel_sub_ = std::make_shared<CmdVelSubscriber>();
  cmd_vel_spin_thread_ = std::make_unique<std::thread>([this]() { cmd_vel_sub_->start(); });

}

std::pair<float, float> ROS2::get_cmd_vel() {
    return cmd_vel_sub_->get_velocity();
  }

ROS2::~ROS2()
{
  rclcpp::shutdown();
  publish_spin_thread_->join();
  subscribe_spin_thread_->join();
  armor_status_spin_thread_->join();
  cmd_vel_spin_thread_->join();
}

void ROS2::publish(const Eigen::Vector4d & target_pos) { publish2nav_->send_data(target_pos); }

std::vector<int8_t> ROS2::subscribe_enemy_status()
{
  return subscribe2nav_->subscribe_enemy_status();
}

std::vector<int8_t> ROS2::subscribe_autoaim_target()
{
  return subscribe2nav_->subscribe_autoaim_target();
}

void ROS2::publish_armor_count(int count)
{
  armor_status_pub_->publish_count(count);
}

}  // namespace io
