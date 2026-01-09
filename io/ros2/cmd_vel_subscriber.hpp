#ifndef IO__CMD_VEL_SUBSCRIBER_HPP
#define IO__CMD_VEL_SUBSCRIBER_HPP

#include <atomic>
#include <chrono>
#include <mutex>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

namespace io
{

/**
     * @brief 订阅 /cmd_vel 话题获取底盘速度指令
     */
    class CmdVelSubscriber : public rclcpp::Node
    {
        public:
            CmdVelSubscriber();
            ~CmdVelSubscriber();

            /**
             * @brief 获取当前速度指令
             * @return {vx, vy} 线速度
             */
            std::pair<float, float> get_velocity();

            void start();

        private:
            void callback(const geometry_msgs::msg::Twist::SharedPtr msg);

            rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;

            // 线程安全存储速度值
            std::mutex mutex_;
            float vx_ = 0.0f;
            float vy_ = 0.0f;
            
            // 最后接收消息的时间
            std::chrono::steady_clock::time_point last_msg_time_;
            
            // 超时时间（毫秒），超过此时间未收到消息则速度重置为0
            static constexpr int64_t timeout_ms_ = 500;  // 500ms超时
            };

}  // namespace io

#endif
