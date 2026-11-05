#include "io/ch343/protocol.hpp"
#include "io/ch343/crc.hpp"
#include <cassert>
#include <cmath>
#include <cstddef>

int main() {
  using namespace rm_serial_driver;
  static_assert(sizeof(Header) == 5);
  static_assert(sizeof(SentryGimbalMsg) == 37);
  static_assert(sizeof(SentryGimbalCommand) == 35);
  static_assert(offsetof(SentryGimbalCommand, forced_main_yaw_target) == 17);
  static_assert(offsetof(SentryGimbalCommand, shoot_mode) == 21);
  static_assert(offsetof(SentryGimbalCommand, target) == 24);
  static_assert(offsetof(SentryGimbalCommand, crc_3) == 33);
  SentryGimbalCommand cmd{};
  assert(std::isnan(cmd.forced_main_yaw_target));
  cmd.header.protocolID = static_cast<uint8_t>(CommunicationType::SENTRY_GIMBAL_CMD);
  cmd.header.dataLen = sizeof(cmd) - sizeof(Header) - 2;
  cmd.target_pitch = .25f;
  cmd.target_yaw = -.5f;
  cmd.shoot_mode = 2;
  cmd.shoot_freq = 20;
  auto bytes = reinterpret_cast<uint8_t *>(&cmd);
  crc16::Append_CRC16_Check_Sum(bytes, sizeof(Header));
  crc16::Append_CRC16_Check_Sum(bytes, sizeof(cmd));
  assert(bytes[1] == 28 && bytes[2] == 0xB8);
  assert(bytes[21] == 2 && bytes[22] == 20);
  assert(crc16::Verify_CRC16_Check_Sum(bytes, sizeof(Header)));
  assert(crc16::Verify_CRC16_Check_Sum(bytes, sizeof(cmd)));
  bytes[21] ^= 1;
  assert(!crc16::Verify_CRC16_Check_Sum(bytes, sizeof(cmd)));
}
