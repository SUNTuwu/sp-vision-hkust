#ifndef IO__SENTRY_SERIAL_DRIVER_HPP
#define IO__SENTRY_SERIAL_DRIVER_HPP

#include <Eigen/Geometry>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "io/ch343/serial_driver.hpp"
#include "io/command.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class SentrySerialDriver
{
public:
  using Header = awakening::ch343::Header;
  using SentryGimbalMsg = awakening::ch343::SentryGimbalMsg;
  using RadarInfo = awakening::ch343::RadarInfo;
  using SentryGimbalCommand = awakening::ch343::SentryGimbalCommand;

  enum CommunicationType : uint8_t
  {
    SENTRY_GIMBAL_MSG = static_cast<uint8_t>(awakening::ch343::CommunicationType::SENTRY_GIMBAL_MSG),
    RADAR_INFO = static_cast<uint8_t>(awakening::ch343::CommunicationType::RADAR_INFO),
    SENTRY_GIMBAL_CMD = static_cast<uint8_t>(awakening::ch343::CommunicationType::SENTRY_GIMBAL_CMD),
  };

  SentrySerialDriver(const std::string & config_path);
  ~SentrySerialDriver();

  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);
  void send(const Command & command);

  double bullet_speed() const;
  uint8_t cv_mode() const;
  uint8_t target_color() const;

private:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  void receive_thread();
  void classify(const std::vector<uint8_t> & frame);
  void handle_sentry_gimbal_msg(const SentryGimbalMsg & packet);
  void handle_radar_info(const RadarInfo & packet);
  void reconnect();

  std::unique_ptr<awakening::ch343::Port> ch343_port_;
  awakening::ch343::FrameDecoder decoder_{2048};
  awakening::ch343::DecodeStats decode_stats_;
  std::vector<uint8_t> rx_buffer_;
  std::thread rx_thread_;
  std::atomic<bool> quit_{false};

  mutable std::mutex state_mutex_;
  tools::ThreadSafeQueue<IMUData> queue_{5000};
  IMUData data_ahead_;
  IMUData data_behind_;

  double bullet_speed_ = 0.0;
  uint8_t cv_mode_ = 0;
  uint8_t target_color_ = 0;
  bool crc_error_flag_ = false;

  std::string serial_device_name_;
  uint32_t baudrate_ = 2000000;
};
}  // namespace io

#endif  // IO__SENTRY_SERIAL_DRIVER_HPP
