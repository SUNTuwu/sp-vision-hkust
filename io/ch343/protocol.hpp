#include <sys/cdefs.h>

#include <algorithm>
#include <boost/cstdint.hpp>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <limits>
#include <map>
#include <variant>
#include <vector>

// Protocol version: v5 (RM2025)
// note: CRC operations are defined in CRC.hpp
/*
 * CRC parameters:
 * width = 16, i.e. CRC-16
 * init = 0xFFFF
 * poly = 0x1189
 * final_xor_value = 0 (do nothing)
 */

// UART parameters:
/*
 * baud_rate = 2000000
 * stop bits = 2
 * parity = none
 * hardware_flow_ctrl = no
 * data_size = 8-bit
 */

namespace rm_serial_driver {
// Ax stands for msg received (msg from mcu to nuc)
// Bx stands for msg sent (msg from nuc to mcu)
// Cx stands for special msg (msg from both sides)
// Fx stands for oversized msg (>256 bytes), which uses ExtendedHeader
#define ID_NUM 8
enum CommunicationType : uint8_t {
  GIMBAL_MSG = 0xA2,
  CHASSIS_MSG = 0xA3,
  SENTRY_GIMBAL_MSG = 0xA7,
  TWOHEAD_GIMBAL_MSG = 0xA8,
  FIELD_MSG = 0xA9,
  POSE_MSG = 0xAB,
  FRIEND_POS_MSG = 0xAC,
  VIRTUAL_GIMBAL_MSG = 0xAD,

  GIMBAL_CMD = 0xB2,
  CHASSIS_CMD = 0xB3,
  ACTION_CMD = 0xB4,
  SENTRY_GIMBAL_CMD = 0xB8,
  PRIORITY_MSG = 0xB9,

  PATH_INFO = 0xC0,
  HEART_BEAT_MSG = 0xC1,
  RADAR_INFO = 0xC2,

  CUSTOM_BYTE_BLOCK = 0xF0,
};

// **************************** //
// * protocol for ring buffer * //
// **************************** //
struct Header {
  uint8_t sof = 0xAAu;
  uint8_t dataLen = 0;
  uint8_t protocolID = 0;
  uint8_t crc_1;
  uint8_t crc_2;

  Header() = default;

} __attribute__((packed));

struct ExtendedHeader {
  uint8_t sof = 0xAAu;
  uint8_t dataLenLo = 0;
  uint8_t protocolID = 0;
  uint8_t dataLenHi = 0;
  uint8_t crc_1;
  uint8_t crc_2;

  ExtendedHeader() = default;

} __attribute__((packed));

struct HeartBeat {
  Header header_;
  uint8_t beat_;
  uint8_t crc_3_;
  uint8_t crc_4_;
} __attribute__((packed));

struct ChassisMsg {
  Header header;
  float xVel;
  float yVel;
  float wVel;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct FieldMsg {
  Header header;
  uint8_t game_state;
  uint16_t remain_time;
  uint16_t bullet_remain;
  uint8_t team; // 0 - red 1 - blue

  // 0: Hero
  // 1: Engineer
  // 2: Infantry(3)
  // 3: Infantry(4)
  // 4: Sentry
  // 5: Outpost
  // 6: Base
  uint16_t self_hp[7];
  bool in_combat;
  bool attacked;
  bool target_detected;
  bool bullet_supply_available;
  bool shooter_locked;

  // this comes from the referee system separately and updates even when the
  // above hp do not (e.g. when in offline mode)
  uint16_t current_hp;

  // 0 = none
  uint8_t target_id;
  // gimbal_odom frame
  float target[2];
  // determine if the target is being held by CV
  bool holding;

  // capacitor energy remaining
  uint8_t capacitor_energy;

  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct GimbalMsg {
  Header header;
  uint8_t cur_cv_mode;
  uint8_t target_color;
  uint8_t target_locked;
  float bullet_speed;
  float q_w;
  float q_x;
  float q_y;
  float q_z;
  float shoot_delay;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct SentryGimbalMsg {
  Header header;
  uint8_t cur_cv_mode;
  uint8_t target_color;
  float bullet_speed;
  float shooter_q_w;
  float shooter_q_x;
  float shooter_q_y;
  float shooter_q_z;
  float small_pitch_angle;
  float small_yaw_angle;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct TwoheadGimbalMsg {
  Header header;
  uint8_t cur_cv_mode;
  uint8_t target_color;
  float bullet_speed;
  float l_q_w;
  float l_q_x;
  float l_q_y;
  float l_q_z;
  float r_q_w;
  float r_q_x;
  float r_q_y;
  float r_q_z;
  float main_q_w;
  float main_q_x;
  float main_q_y;
  float main_q_z;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct PoseMsg {
  Header header;
  float uwb_x_;
  float uwb_y_;
  float main_yaw_encoder_angle_;
  float main_yaw_encoder_angular_speed_;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct GimbalCommand // TWOCRC_GIMBAL_CMD, also 0xB1
{
  Header header;

  float target_pitch;
  float target_yaw;
  uint8_t shoot_mode;

  uint16_t first_armor_x_in_ui;
  uint16_t first_armor_y_in_ui;
  uint16_t second_armor_x_in_ui;
  uint16_t second_armor_y_in_ui;

  uint8_t crc_3;
  uint8_t crc_4;

} __attribute__((packed));

struct FriendPosMsg {
  Header header;
  uint16_t hero_x;
  uint16_t hero_y;
  uint16_t engineer_x;
  uint16_t engineer_y;
  uint16_t infantry_3_x;
  uint16_t infantry_3_y;
  uint16_t infantry_4_x;
  uint16_t infantry_4_y;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct VirtualGimbalMsg {
  Header header;
  uint8_t cam_id;
  float qw;
  float qx;
  float qy;
  float qz;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct ChassisCommand {
  Header header;
  float vel_x;
  float vel_y;
  float vel_w;
  uint16_t update_counter;
  bool follow;
  uint8_t crc1;
  uint8_t crc2;
} __attribute__((packed));

struct ActionCommand {
  Header header;
  bool cap;
  uint16_t pose_mode;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct SentryGimbalCommand {
  Header header;
  float target_pitch;
  float target_yaw;
  float main_yaw_target;
  // NaN means no navigation override, matching the current sentry publisher.
  float forced_main_yaw_target = std::numeric_limits<float>::quiet_NaN();
  uint8_t shoot_mode;
  uint8_t shoot_freq;
  uint8_t target_id;
  // in gimbal_odom frame
  float target[2];
  bool is_holding;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct PriorityMsg {
  Header header;
  int priority[8];
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((packed));

struct PathInfo {
  Header header;
  uint8_t path_intention_;
  uint16_t sentry_x_pos_;
  uint16_t sentry_y_pos_;
  int8_t path_delta_x_[49];
  int8_t path_delta_y_[49];
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((__packed__));

struct RadarInfo {
  Header header;
  float hero_x_;
  float hero_y_;
  float engineer_x_;
  float engineer_y_;
  float infantry_3_x_;
  float infantry_3_y_;
  float infantry_4_x_;
  float infantry_4_y_;
  float sentry_x_;
  float sentry_y_;
  uint8_t suggested_target_;
  uint8_t hero_status_;
  uint8_t engineer_status_;
  uint8_t standard_3_status_;
  uint8_t standard_4_status_;
  uint8_t sentry_status_;
  uint8_t outpost_status_;
  uint16_t flags_;
  uint8_t crc_3;
  uint8_t crc_4;
} __attribute__((__packed__));

using ProtocoType = std::variant<GimbalMsg, ChassisMsg, SentryGimbalMsg,
                                 FieldMsg, GimbalCommand, ChassisCommand,
                                 ActionCommand, SentryGimbalCommand>;
static inline std::map<CommunicationType, ProtocoType> protocolMap;

template <typename T> inline T arrayToStruct(const uint8_t *buffer) {
  T result;
  std::memcpy(&result, buffer, sizeof(T));
  return result;
}

template <typename T>
void structToArray(const T &inputStruct, uint8_t *outputArray) {
  std::memcpy(outputArray, reinterpret_cast<const uint8_t *>(&inputStruct),
              sizeof(T));
}

template <typename T> inline T fromVector(const std::vector<uint8_t> &data) {
  T received_packet;
  std::copy(data.begin(), data.end(),
            reinterpret_cast<uint8_t *>(&received_packet));
  return received_packet;
}

template <typename T> inline std::vector<uint8_t> toVector(const T &data) {
  std::vector<uint8_t> sent_packet(sizeof(T));
  std::copy(reinterpret_cast<const uint8_t *>(&data),
            reinterpret_cast<const uint8_t *>(&data) + sizeof(T),
            sent_packet.begin());
  return sent_packet;
}
} // namespace rm_serial_driver
