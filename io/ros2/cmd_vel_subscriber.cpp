  #include "cmd_vel_subscriber.hpp"

  namespace io
  {

  CmdVelSubscriber::CmdVelSubscriber() : Node("cmd_vel_subscriber")
  {
    // 订阅 /cmd_vel 话题
    subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      std::bind(&CmdVelSubscriber::callback, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "CmdVelSubscriber initialized, subscribing to /cmd_vel");
  }

  CmdVelSubscriber::~CmdVelSubscriber()
  {
    RCLCPP_INFO(this->get_logger(), "CmdVelSubscriber shutting down.");
  }

  void CmdVelSubscriber::callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    vx_ = static_cast<float>(msg->linear.x);
    vy_ = static_cast<float>(msg->linear.y);
    last_msg_time_ = std::chrono::steady_clock::now();
  }

  std::pair<float, float> CmdVelSubscriber::get_velocity()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    
    // 检查是否超时（从未收到消息或距离上次消息超过超时时间）
    auto now = std::chrono::steady_clock::now();
    auto time_since_epoch = last_msg_time_.time_since_epoch().count();
    
    // 如果从未收到消息（time_since_epoch == 0）或超时，返回 {0, 0}
    if (time_since_epoch == 0 || 
        std::chrono::duration_cast<std::chrono::milliseconds>(now - last_msg_time_).count() > timeout_ms_) {
      return {0.0f, 0.0f};
    }
    
    return {vx_, vy_};
  }

  void CmdVelSubscriber::start()
  {
    RCLCPP_INFO(this->get_logger(), "CmdVelSubscriber starting to spin...");
    rclcpp::spin(this->shared_from_this());
  }

  }  // namespace io
