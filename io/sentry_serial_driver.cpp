#include "sentry_serial_driver.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

#include "io/ch343/crc.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace io
{
namespace
{
rm_serial_driver::StopBit parse_stop_bit(const YAML::Node & yaml)
{
  if (!yaml["stop_bits"]) return rm_serial_driver::StopBit::ONE;
  const auto raw = yaml["stop_bits"].as<std::string>();
  if (raw == "2" || raw == "two" || raw == "TWO") return rm_serial_driver::StopBit::TWO;
  if (raw == "1.5" || raw == "one_point_five" || raw == "ONE_POINT_FIVE")
    return rm_serial_driver::StopBit::ONE_POINT_FIVE;
  return rm_serial_driver::StopBit::ONE;
}

rm_serial_driver::Parity parse_parity(const YAML::Node & yaml)
{
  if (!yaml["parity"]) return rm_serial_driver::Parity::NONE;
  const auto raw = yaml["parity"].as<std::string>();
  if (raw == "odd" || raw == "ODD") return rm_serial_driver::Parity::ODD;
  if (raw == "even" || raw == "EVEN") return rm_serial_driver::Parity::EVEN;
  if (raw == "mark" || raw == "MARK") return rm_serial_driver::Parity::MARK;
  if (raw == "space" || raw == "SPACE") return rm_serial_driver::Parity::SPACE;
  return rm_serial_driver::Parity::NONE;
}
}  // namespace

SentrySerialDriver::FrameDecoder::FrameDecoder(size_t max_buffer_size)
: max_buffer_size_(max_buffer_size)
{
}

void SentrySerialDriver::FrameDecoder::reset()
{
  rx_buffer_.clear();
}

void SentrySerialDriver::FrameDecoder::push_bytes(const uint8_t * data, size_t len)
{
  if (!data || len == 0) return;

  rx_buffer_.insert(rx_buffer_.end(), data, data + len);
  if (rx_buffer_.size() > max_buffer_size_) {
    const size_t overflow = rx_buffer_.size() - max_buffer_size_;
    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + overflow);
  }
}

bool SentrySerialDriver::FrameDecoder::try_pop_frame(
  std::vector<uint8_t> & frame, DecodeStats * stats)
{
  constexpr size_t kHeaderSize = sizeof(Header);

  while (true) {
    if (rx_buffer_.empty()) return false;

    auto sof_it = std::find(rx_buffer_.begin(), rx_buffer_.end(), static_cast<uint8_t>(0xAAu));
    if (sof_it == rx_buffer_.end()) {
      if (stats) stats->dropped_bytes += rx_buffer_.size();
      rx_buffer_.clear();
      return false;
    }

    if (sof_it != rx_buffer_.begin()) {
      if (stats) stats->dropped_bytes += static_cast<uint64_t>(std::distance(rx_buffer_.begin(), sof_it));
      rx_buffer_.erase(rx_buffer_.begin(), sof_it);
    }

    if (rx_buffer_.size() < kHeaderSize) return false;

    std::vector<uint8_t> header_bytes(kHeaderSize);
    std::copy(rx_buffer_.begin(), rx_buffer_.begin() + kHeaderSize, header_bytes.begin());
    if (!crc16::Verify_CRC16_Check_Sum(header_bytes.data(), static_cast<uint32_t>(kHeaderSize))) {
      if (stats) {
        stats->header_crc_errors++;
        stats->dropped_bytes++;
      }
      rx_buffer_.pop_front();
      continue;
    }

    const auto header = rm_serial_driver::arrayToStruct<Header>(header_bytes.data());
    const size_t frame_len = kHeaderSize + static_cast<size_t>(header.dataLen) + 2;
    if (rx_buffer_.size() < frame_len) return false;

    std::vector<uint8_t> packet(frame_len);
    std::copy(rx_buffer_.begin(), rx_buffer_.begin() + frame_len, packet.begin());
    if (!crc16::Verify_CRC16_Check_Sum(packet.data(), static_cast<uint32_t>(packet.size()))) {
      if (stats) {
        stats->packet_crc_errors++;
        stats->dropped_bytes++;
      }
      rx_buffer_.pop_front();
      continue;
    }

    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_len);
    if (stats) stats->packets_ok++;
    frame = std::move(packet);
    return true;
  }
}

SentrySerialDriver::SentrySerialDriver(const std::string & config_path)
: rx_buffer_(512, 0)
{
  tools::logger()->info("[SentrySerialDriver] ctor enter, config_path={}", config_path);
  auto yaml = tools::load(config_path);
  main_yaw_threshold_ = yaml["main_yaw_threshold"] ? yaml["main_yaw_threshold"].as<double>() : 0.5;

  if (yaml["serial_driver_port"]) {
    serial_device_name_ = yaml["serial_driver_port"].as<std::string>();
  } else if (yaml["com_port"]) {
    serial_device_name_ = yaml["com_port"].as<std::string>();
  } else if (yaml["device_name"]) {
    serial_device_name_ = yaml["device_name"].as<std::string>();
  }

  if (yaml["serial_driver_baudrate"]) {
    baudrate_ = yaml["serial_driver_baudrate"].as<uint32_t>();
  } else {
    baudrate_ = static_cast<uint32_t>(yaml["baud_rate"] ? yaml["baud_rate"].as<int>() : 2000000);
  }
  auto config = std::make_shared<rm_serial_driver::SerialConfig>(
    static_cast<int>(baudrate_), yaml["char_size"] ? yaml["char_size"].as<int>() : 8,
    yaml["flow_control"] ? yaml["flow_control"].as<bool>() : false, parse_stop_bit(yaml),
    parse_parity(yaml));
  tools::logger()->info(
    "[SentrySerialDriver] config loaded, serial_device_name={}, baudrate={}",
    serial_device_name_.empty() ? "<auto>" : serial_device_name_, baudrate_);
  if (!serial_device_name_.empty()) {
    config->devname_ = serial_device_name_.c_str();
  }

  ch343_port_ = std::make_unique<rm_serial_driver::Port>(config);
  tools::logger()->info("[SentrySerialDriver] Port created, opening CH343...");
  if (ch343_port_->openPort() < 0) {
    tools::logger()->error("[SentrySerialDriver] Failed to open CH343 port.");
    exit(1);
  }
  tools::logger()->info("[SentrySerialDriver] CH343 port opened.");

  rx_thread_ = std::thread(&SentrySerialDriver::receive_thread, this);
  tools::logger()->info("[SentrySerialDriver] receive_thread launched.");

  tools::logger()->info("[SentrySerialDriver] Waiting for first q sample...");
  queue_.pop(data_ahead_);
  tools::logger()->info("[SentrySerialDriver] First q sample received.");
  tools::logger()->info("[SentrySerialDriver] Waiting for second q sample...");
  queue_.pop(data_behind_);
  tools::logger()->info("[SentrySerialDriver] Second q sample received.");
  tools::logger()->info("[SentrySerialDriver] Opened.");
}

SentrySerialDriver::~SentrySerialDriver()
{
  quit_ = true;
  if (rx_thread_.joinable()) rx_thread_.join();
  if (ch343_port_) ch343_port_->closePort();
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

void SentrySerialDriver::send(const Command & command, bool has_target)
{
  SentryGimbalCommand packet{};
  packet.header.dataLen = sizeof(SentryGimbalCommand) - sizeof(Header) - 2;
  packet.header.protocolID = SENTRY_GIMBAL_CMD;
  packet.target_pitch = static_cast<float>(command.pitch);
  packet.target_yaw = static_cast<float>(command.yaw);
  const double current_target_yaw = command.yaw;
  if (has_target) {
    if (!has_first_target_) {
      first_target_yaw_ = current_target_yaw;
      main_yaw_target_ = current_target_yaw;
      has_first_target_ = true;
    } else {
      const double diff = current_target_yaw - first_target_yaw_;
      const double max_yaw_diff = std::atan2(std::sin(diff), std::cos(diff));

      // 目标偏航跨过阈值后，主偏航才切换到新的离散目标。
      if (std::abs(max_yaw_diff) > main_yaw_threshold_) {
        main_yaw_target_ = current_target_yaw;
        first_target_yaw_ = current_target_yaw;
      }
    }
  } else {
    has_first_target_ = false;
    main_yaw_target_ = 0.0;
  }
  packet.main_yaw_target = static_cast<float>(main_yaw_target_);
  // Sentry lower machine protocol: 0 = no target, 1 = follow, 2 = shoot.
  packet.shoot_mode = command.shoot ? 2 : (has_target ? 1 : 0);
  packet.shoot_freq = 20;
  packet.target_id = 0;
  packet.target[0] = 0.0f;
  packet.target[1] = 0.0f;
  packet.is_holding = false;
  const auto now = std::chrono::steady_clock::now();
  if (now - last_cmd_log_time_ >= std::chrono::seconds(1)) {
    last_cmd_log_time_ = now;
    const float target_yaw = packet.target_yaw;
    const float target_pitch = packet.target_pitch;
    const float main_yaw_target = packet.main_yaw_target;
    const int shoot_mode = int(packet.shoot_mode);
    const int shoot_freq = int(packet.shoot_freq);
    const int target_id = int(packet.target_id);
    const float target_0 = packet.target[0];
    const float target_1 = packet.target[1];
    const bool is_holding = packet.is_holding;
    tools::logger()->info(
      "\033[032m[SentrySerialDriver] SentryGimbalCommand "
      "yaw={:.4f} pitch={:.4f} main_yaw={:.4f} shoot_mode={} shoot_freq={} "
      "target_id={} target=({:.4f}, {:.4f}) is_holding={}\033[0m",
      target_yaw, target_pitch, main_yaw_target, shoot_mode, shoot_freq, target_id, target_0,
      target_1, is_holding);
  }

  crc16::Append_CRC16_Check_Sum(reinterpret_cast<uint8_t *>(&packet), sizeof(Header));
  crc16::Append_CRC16_Check_Sum(
    reinterpret_cast<uint8_t *>(&packet), sizeof(SentryGimbalCommand));

  if (!ch343_port_ || !ch343_port_->isPortOpen()) {
    tools::logger()->warn("[SentrySerialDriver] CH343 port is not open while sending.");
    return;
  }

  int wrote = ch343_port_->transmit(reinterpret_cast<uint8_t *>(&packet), sizeof(packet));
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
  last_rx_summary_log_time_ = std::chrono::steady_clock::now();
  while (!quit_) {
    if (!ch343_port_ || !ch343_port_->isPortOpen()) {
      reconnect();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      continue;
    }

    rx_read_calls_++;
    int read_size = ch343_port_->receive(rx_buffer_.data());
    if (read_size < 0) {
      tools::logger()->warn("[SentrySerialDriver] CH343 receive failed, reconnecting.");
      reconnect();
      continue;
    }
    if (read_size == 0) {
      rx_zero_reads_++;
      const auto now = std::chrono::steady_clock::now();
      if (now - last_rx_summary_log_time_ >= std::chrono::seconds(1)) {
        last_rx_summary_log_time_ = now;
        tools::logger()->info(
          "[SentrySerialDriver] rx summary: read_calls={} zero_reads={} bytes={} frames={} "
          "sentry={} radar={} unknown={} crc_drops={} size_drops={} invalid_q={}",
          rx_read_calls_, rx_zero_reads_, rx_bytes_, rx_frames_, rx_sentry_frames_,
          rx_radar_frames_, rx_unknown_frames_, rx_crc_drops_, rx_size_drops_, rx_invalid_q_);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    rx_bytes_ += static_cast<uint64_t>(read_size);

    const auto header_crc_errors_before = decode_stats_.header_crc_errors;
    const auto packet_crc_errors_before = decode_stats_.packet_crc_errors;
    decoder_.push_bytes(rx_buffer_.data(), static_cast<size_t>(read_size));
    std::vector<uint8_t> frame;
    while (decoder_.try_pop_frame(frame, &decode_stats_)) {
      rx_frames_++;
      classify(frame);
    }

    if (
      decode_stats_.header_crc_errors > header_crc_errors_before ||
      decode_stats_.packet_crc_errors > packet_crc_errors_before) {
      crc_error_flag_ = true;
      rx_crc_drops_ +=
        (decode_stats_.header_crc_errors - header_crc_errors_before) +
        (decode_stats_.packet_crc_errors - packet_crc_errors_before);
      tools::logger()->warn(
        "[SentrySerialDriver] decoder crc error: header_delta={} packet_delta={}",
        decode_stats_.header_crc_errors - header_crc_errors_before,
        decode_stats_.packet_crc_errors - packet_crc_errors_before);
    }

    const auto now = std::chrono::steady_clock::now();
    if (now - last_rx_summary_log_time_ >= std::chrono::seconds(1)) {
      last_rx_summary_log_time_ = now;
      tools::logger()->info(
        "[SentrySerialDriver] rx summary: read_calls={} zero_reads={} bytes={} frames={} "
        "sentry={} radar={} unknown={} crc_drops={} size_drops={} invalid_q={}",
        rx_read_calls_, rx_zero_reads_, rx_bytes_, rx_frames_, rx_sentry_frames_,
        rx_radar_frames_, rx_unknown_frames_, rx_crc_drops_, rx_size_drops_, rx_invalid_q_);
    }
  }

  tools::logger()->info("[SentrySerialDriver] receive_thread stopped.");
}

void SentrySerialDriver::classify(const std::vector<uint8_t> & frame)
{
  if (frame.size() < sizeof(Header)) {
    rx_size_drops_++;
    tools::logger()->warn(
      "[SentrySerialDriver] drop short frame, size={} < header={}", frame.size(), sizeof(Header));
    return;
  }

  const uint8_t * data = frame.data();
  const int protocol_id = int(data[2]);

  if (data[2] == SENTRY_GIMBAL_MSG) {
    rx_sentry_frames_++;
    if (crc_error_flag_) {
      crc_error_flag_ = false;
      tools::logger()->warn("[SentrySerialDriver] drop sentry gimbal frame due to previous crc error.");
      return;
    }

    try {
      if (frame.size() != sizeof(SentryGimbalMsg)) {
        rx_size_drops_++;
        tools::logger()->warn(
          "[SentrySerialDriver] sentry gimbal frame size mismatch, actual={}, expected={}",
          frame.size(), sizeof(SentryGimbalMsg));
        return;
      }
      SentryGimbalMsg packet = rm_serial_driver::fromVector<SentryGimbalMsg>(frame);
      handle_sentry_gimbal_msg(packet);
    } catch (const std::exception & e) {
      tools::logger()->warn("[SentrySerialDriver] Error while receiving sentry gimbal msg: {}", e.what());
      reconnect();
    }
    return;
  }

  if (data[2] == RADAR_INFO) {
    rx_radar_frames_++;
    if (crc_error_flag_) {
      crc_error_flag_ = false;
      tools::logger()->warn("[SentrySerialDriver] drop radar frame due to previous crc error.");
      return;
    }

    try {
      if (frame.size() != sizeof(RadarInfo)) {
        rx_size_drops_++;
        tools::logger()->warn(
          "[SentrySerialDriver] radar frame size mismatch, actual={}, expected={}",
          frame.size(), sizeof(RadarInfo));
        return;
      }
      RadarInfo packet = rm_serial_driver::fromVector<RadarInfo>(frame);
      handle_radar_info(packet);
    } catch (const std::exception & e) {
      tools::logger()->warn("[SentrySerialDriver] Error while receiving radar info: {}", e.what());
      reconnect();
    }
    return;
  }

  rx_unknown_frames_++;
  // tools::logger()->warn(
    // "[SentrySerialDriver] unknown protocol id=0x{:02x}, frame_size={}", protocol_id, frame.size());
}

void SentrySerialDriver::handle_sentry_gimbal_msg(const SentryGimbalMsg & packet)
{
  const double shooter_q_w = packet.shooter_q_w;
  const double shooter_q_x = packet.shooter_q_x;
  const double shooter_q_y = packet.shooter_q_y;
  const double shooter_q_z = packet.shooter_q_z;
  Eigen::Quaterniond q(shooter_q_w, shooter_q_x, shooter_q_y, shooter_q_z);
  if (std::abs(q.norm() - 1.0) > 1e-2) {
    rx_invalid_q_++;
    tools::logger()->warn(
      "[SentrySerialDriver] Invalid q: {:.4f} {:.4f} {:.4f} {:.4f}", shooter_q_w, shooter_q_x,
      shooter_q_y, shooter_q_z);
    return;
  }

  queue_.push({q.normalized(), std::chrono::steady_clock::now()});
  const auto now = std::chrono::steady_clock::now();
  if (now - last_msg_log_time_ >= std::chrono::seconds(1)) {
    last_msg_log_time_ = now;
    tools::logger()->info(
      "\033[035m[SentrySerialDriver] shooter_q_xyzw "
      "x={:.4f} y={:.4f} z={:.4f} w={:.4f}\033[0m",
      shooter_q_x, shooter_q_y, shooter_q_z, shooter_q_w);
  }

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
