#include "sentry_serial_driver.hpp"

#include <algorithm>
#include <thread>

#include "io/ch343/crc.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
SentrySerialDriver::SentrySerialDriver(const std::string & config_path)
: rx_buffer_(512, 0)
{
  auto yaml = tools::load(config_path);
  awakening::ch343::SerialConfig config;
  config.load(yaml);

  if (yaml["serial_driver_port"]) {
    serial_device_name_ = yaml["serial_driver_port"].as<std::string>();
  } else if (yaml["com_port"]) {
    serial_device_name_ = yaml["com_port"].as<std::string>();
  } else if (yaml["device_name"]) {
    serial_device_name_ = yaml["device_name"].as<std::string>();
  }
  if (!serial_device_name_.empty()) config.device_names = {serial_device_name_};

  if (yaml["serial_driver_baudrate"]) {
    baudrate_ = yaml["serial_driver_baudrate"].as<uint32_t>();
  } else {
    baudrate_ = static_cast<uint32_t>(config.baudrate);
  }
  config.baudrate = static_cast<int>(baudrate_);

  ch343_port_ = std::make_unique<awakening::ch343::Port>(config);
  if (ch343_port_->open_port() < 0) {
    tools::logger()->error("[SentrySerialDriver] Failed to open CH343 port.");
    exit(1);
  }

  rx_thread_ = std::thread(&SentrySerialDriver::receive_thread, this);

  tools::logger()->info("[SentrySerialDriver] Waiting for q...");
  queue_.pop(data_ahead_);
  queue_.pop(data_behind_);
  tools::logger()->info("[SentrySerialDriver] Opened.");
}

SentrySerialDriver::~SentrySerialDriver()
{
  quit_ = true;
  if (rx_thread_.joinable()) rx_thread_.join();
  if (ch343_port_) ch343_port_->close_port();
}

Eigen::Quaterniond SentrySerialDriver::imu_at(std::chrono::steady_clock::time_point timestamp)
{
  if (data_behind_.timestamp < timestamp) data_ahead_ = data_behind_;

  while (true) {
    queue_.pop(data_behind_);
    if (data_behind_.timestamp > timestamp) break;
    data_ahead_ = data_behind_;
  }

  Eigen::Quaterniond q_a = data_ahead_.q.normalized();
  Eigen::Quaterniond q_b = data_behind_.q.normalized();
  auto t_a = data_ahead_.timestamp;
  auto t_b = data_behind_.timestamp;
  auto t_c = timestamp;
  std::chrono::duration<double> t_ab = t_b - t_a;
  std::chrono::duration<double> t_ac = t_c - t_a;

  if (t_ab.count() <= 1e-6) return q_b;

  auto k = std::clamp(t_ac / t_ab, 0.0, 1.0);
  return q_a.slerp(k, q_b).normalized();
}

void SentrySerialDriver::send(const Command & command)
{
  SentryGimbalCommand packet;
  packet.header.dataLen = sizeof(SentryGimbalCommand) - sizeof(Header) - 2;
  packet.header.protocolID = SENTRY_GIMBAL_CMD;
  packet.target_pitch = static_cast<float>(command.pitch);
  packet.target_yaw = static_cast<float>(command.yaw);
  packet.main_yaw_target = 0.0f;
  packet.shoot_mode = command.shoot ? 1 : 0;
  packet.shoot_freq = 20;
  packet.target_id = 0;
  packet.target[0] = 0.0f;
  packet.target[1] = 0.0f;
  packet.is_holding = false;

  awakening::ch343::crc16::append_crc16_check_sum(
    reinterpret_cast<uint8_t *>(&packet), sizeof(Header));
  awakening::ch343::crc16::append_crc16_check_sum(
    reinterpret_cast<uint8_t *>(&packet), sizeof(SentryGimbalCommand));

  if (!ch343_port_ || !ch343_port_->is_port_open()) {
    tools::logger()->warn("[SentrySerialDriver] CH343 port is not open while sending.");
    return;
  }

  int wrote = ch343_port_->transmit(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
  if (wrote != static_cast<int>(sizeof(packet))) {
    tools::logger()->warn(
      "[SentrySerialDriver] Failed to write full packet, wrote {}/{} bytes.", wrote,
      sizeof(packet));
  }
}

double SentrySerialDriver::bullet_speed() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return bullet_speed_;
}

uint8_t SentrySerialDriver::cv_mode() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return cv_mode_;
}

uint8_t SentrySerialDriver::target_color() const
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  return target_color_;
}

void SentrySerialDriver::receive_thread()
{
  tools::logger()->info("[SentrySerialDriver] receive_thread started.");
  while (!quit_) {
    if (!ch343_port_ || !ch343_port_->is_port_open()) {
      reconnect();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    int read_size = ch343_port_->receive(rx_buffer_.data(), rx_buffer_.size());
    if (read_size < 0) {
      tools::logger()->warn("[SentrySerialDriver] CH343 receive failed, reconnecting.");
      reconnect();
      continue;
    }
    if (read_size == 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }

    const auto header_crc_errors_before = decode_stats_.header_crc_errors;
    const auto packet_crc_errors_before = decode_stats_.packet_crc_errors;
    decoder_.push_bytes(rx_buffer_.data(), static_cast<size_t>(read_size));
    std::vector<uint8_t> frame;
    while (decoder_.try_pop_frame(frame, &decode_stats_)) {
      classify(frame);
    }

    if (
      decode_stats_.header_crc_errors > header_crc_errors_before ||
      decode_stats_.packet_crc_errors > packet_crc_errors_before) {
      crc_error_flag_ = true;
    }
  }

  tools::logger()->info("[SentrySerialDriver] receive_thread stopped.");
}

void SentrySerialDriver::classify(const std::vector<uint8_t> & frame)
{
  if (frame.size() < sizeof(Header)) return;

  const uint8_t * data = frame.data();

  if (data[2] == SENTRY_GIMBAL_MSG) {
    if (crc_error_flag_) {
      crc_error_flag_ = false;
      return;
    }

    try {
      if (frame.size() != sizeof(SentryGimbalMsg)) return;
      SentryGimbalMsg packet = awakening::ch343::from_vector<SentryGimbalMsg>(frame);
      handle_sentry_gimbal_msg(packet);
    } catch (const std::exception & e) {
      tools::logger()->warn("[SentrySerialDriver] Error while receiving sentry gimbal msg: {}", e.what());
      reconnect();
    }
    return;
  }

  if (data[2] == RADAR_INFO) {
    if (crc_error_flag_) {
      crc_error_flag_ = false;
      return;
    }

    try {
      if (frame.size() != sizeof(RadarInfo)) return;
      RadarInfo packet = awakening::ch343::from_vector<RadarInfo>(frame);
      handle_radar_info(packet);
    } catch (const std::exception & e) {
      tools::logger()->warn("[SentrySerialDriver] Error while receiving radar info: {}", e.what());
      reconnect();
    }
    return;
  }
}

void SentrySerialDriver::handle_sentry_gimbal_msg(const SentryGimbalMsg & packet)
{
  Eigen::Quaterniond q(
    packet.shooter_q_w, packet.shooter_q_x, packet.shooter_q_y, packet.shooter_q_z);
  if (std::abs(q.norm() - 1.0) > 1e-2) {
    tools::logger()->warn(
      "[SentrySerialDriver] Invalid q: {:.4f} {:.4f} {:.4f} {:.4f}", packet.shooter_q_w,
      packet.shooter_q_x, packet.shooter_q_y, packet.shooter_q_z);
    return;
  }

  queue_.push({q.normalized(), std::chrono::steady_clock::now()});

  std::lock_guard<std::mutex> lock(state_mutex_);
  bullet_speed_ = packet.bullet_speed;
  cv_mode_ = packet.cur_cv_mode;
  target_color_ = packet.target_color;
}

void SentrySerialDriver::handle_radar_info(const RadarInfo & packet)
{
  (void)packet;
  // TODO(rm): subscribe `/radar_info` compatible content here when the sentry side needs it.
}

void SentrySerialDriver::reconnect()
{
  constexpr int max_retry_count = 10;
  for (int i = 0; i < max_retry_count && !quit_; ++i) {
    tools::logger()->warn(
      "[SentrySerialDriver] Reconnecting serial, attempt {}/{}...", i + 1, max_retry_count);
    if (ch343_port_ && ch343_port_->reopen()) {
      queue_.clear();
      decoder_.reset();
      tools::logger()->info("[SentrySerialDriver] Reconnected serial successfully.");
      return;
    }
    std::this_thread::sleep_for(std::chrono::seconds(1));
  }
}

}  // namespace io
