#ifndef IO__SENTRY_SERIAL_DRIVER_HPP
#define IO__SENTRY_SERIAL_DRIVER_HPP

#include <Eigen/Geometry>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "io/ch343/protocol.hpp"
#include "io/ch343/serial_driver.hpp"
#include "io/command.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
class SentrySerialDriver
{
public:
  using Header = rm_serial_driver::Header;
  using SentryGimbalMsg = rm_serial_driver::SentryGimbalMsg;
  using RadarInfo = rm_serial_driver::RadarInfo;
  using SentryGimbalCommand = rm_serial_driver::SentryGimbalCommand;

  enum CommunicationType : uint8_t
  {
    SENTRY_GIMBAL_MSG = static_cast<uint8_t>(rm_serial_driver::CommunicationType::SENTRY_GIMBAL_MSG),
    RADAR_INFO = static_cast<uint8_t>(rm_serial_driver::CommunicationType::RADAR_INFO),
    SENTRY_GIMBAL_CMD = static_cast<uint8_t>(rm_serial_driver::CommunicationType::SENTRY_GIMBAL_CMD),
  };

  SentrySerialDriver(const std::string & config_path);
  ~SentrySerialDriver();

  Eigen::Quaterniond imu_at(std::chrono::steady_clock::time_point timestamp);
  void send(const Command & command, bool has_target);

  double bullet_speed() const;
  uint8_t cv_mode() const;
  uint8_t target_color() const;

private:
  struct IMUData
  {
    Eigen::Quaterniond q;
    std::chrono::steady_clock::time_point timestamp;
  };

  struct DecodeStats
  {
    uint64_t packets_ok = 0;
    uint64_t header_crc_errors = 0;
    uint64_t packet_crc_errors = 0;
    uint64_t dropped_bytes = 0;
  };

  class FrameDecoder
  {
  public:
    explicit FrameDecoder(size_t max_buffer_size = 2048);

    void reset();
    void push_bytes(const uint8_t * data, size_t len);
    bool try_pop_frame(std::vector<uint8_t> & frame, DecodeStats * stats = nullptr);

  private:
    size_t max_buffer_size_;
    std::deque<uint8_t> rx_buffer_;
  };

  void receive_thread();
  void classify(const std::vector<uint8_t> & frame);
  void handle_sentry_gimbal_msg(const SentryGimbalMsg & packet);
  void handle_radar_info(const RadarInfo & packet);
  void reconnect();

  std::unique_ptr<rm_serial_driver::Port> ch343_port_;
  FrameDecoder decoder_{2048};
  DecodeStats decode_stats_;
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
  std::chrono::steady_clock::time_point last_msg_log_time_{};
  std::chrono::steady_clock::time_point last_cmd_log_time_{};
  std::chrono::steady_clock::time_point last_rx_summary_log_time_{};
  uint64_t rx_read_calls_ = 0;
  uint64_t rx_zero_reads_ = 0;
  uint64_t rx_bytes_ = 0;
  uint64_t rx_frames_ = 0;
  uint64_t rx_sentry_frames_ = 0;
  uint64_t rx_radar_frames_ = 0;
  uint64_t rx_unknown_frames_ = 0;
  uint64_t rx_crc_drops_ = 0;
  uint64_t rx_size_drops_ = 0;
  uint64_t rx_invalid_q_ = 0;

  std::string serial_device_name_;
  uint32_t baudrate_ = 2000000;
  double main_yaw_threshold_ = 0.5;
  double first_target_yaw_ = 0.0;
  double main_yaw_target_ = 0.0;
  bool has_first_target_ = false;
};
}  // namespace io

#endif  // IO__SENTRY_SERIAL_DRIVER_HPP
