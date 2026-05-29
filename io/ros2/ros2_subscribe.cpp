#include "ros2_subscribe.hpp"

namespace io
{
ROS2Subscribe::ROS2Subscribe()
{
  if (!rclcpp::ok()) {
    rclcpp::init(0, nullptr);
  }
  subscribe2nav_ = std::make_shared<Subscribe2Nav>();
  subscribe_spin_thread_ = std::make_unique<std::thread>([this]() { subscribe2nav_->start(); });
}

ROS2Subscribe::~ROS2Subscribe()
{
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  subscribe_spin_thread_->join();
}

std::vector<int8_t> ROS2Subscribe::subscribe_enemy_status()
{
  return subscribe2nav_->subscribe_enemy_status();
}

std::vector<int8_t> ROS2Subscribe::subscribe_autoaim_target()
{
  return subscribe2nav_->subscribe_autoaim_target();
}

}  // namespace io
