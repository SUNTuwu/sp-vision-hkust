#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace awakening::ch343 {

enum class CommunicationType : uint8_t {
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

struct Header {
    uint8_t sof = 0xAAu;
    uint8_t dataLen = 0;
    uint8_t protocolID = 0;
    uint8_t crc_1 = 0;
    uint8_t crc_2 = 0;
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

struct SentryGimbalCommand {
    Header header;
    float target_pitch;
    float target_yaw;
    float main_yaw_target;
    uint8_t shoot_mode;
    uint8_t shoot_freq;
    uint8_t target_id;
    float target[2];
    bool is_holding;
    uint8_t crc_3;
    uint8_t crc_4;
} __attribute__((packed));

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
} __attribute__((packed));

template<typename T>
inline T array_to_struct(const uint8_t* buffer) {
    T out {};
    std::memcpy(&out, buffer, sizeof(T));
    return out;
}

template<typename T>
inline void struct_to_array(const T& input, uint8_t* output) {
    std::memcpy(output, reinterpret_cast<const uint8_t*>(&input), sizeof(T));
}

template<typename T>
inline T from_vector(const std::vector<uint8_t>& data) {
    if (data.size() < sizeof(T)) {
        throw std::runtime_error("from_vector: payload smaller than target struct");
    }
    return array_to_struct<T>(data.data());
}

template<typename T>
inline std::vector<uint8_t> to_vector(const T& data) {
    std::vector<uint8_t> bytes(sizeof(T));
    std::copy(
        reinterpret_cast<const uint8_t*>(&data),
        reinterpret_cast<const uint8_t*>(&data) + sizeof(T),
        bytes.begin()
    );
    return bytes;
}

} // namespace awakening::ch343
