#ifndef IO__ROS2_SUBSCRIBE_HPP
#define IO__ROS2_SUBSCRIBE_HPP

#include "subscribe2nav.hpp"

namespace io
{
class ROS2Subscribe
{
public:
  ROS2Subscribe();
  ~ROS2Subscribe();

  std::vector<int8_t> subscribe_enemy_status();
  std::vector<int8_t> subscribe_autoaim_target();

private:
  std::shared_ptr<Subscribe2Nav> subscribe2nav_;
  std::unique_ptr<std::thread> subscribe_spin_thread_;
};
}  // namespace io

#endif
