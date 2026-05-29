#pragma once

#include "io/ch343/protocol.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>

namespace awakening::ch343 {

enum class PkgState : uint8_t {
    COMPLETE = 0,
    HEADER_INCOMPLETE,
    PAYLOAD_INCOMPLETE,
    CRC_HEADER_ERROR,
    CRC_PKG_ERROR,
    OTHER
};

enum class StopBit : uint8_t {
    ONE = 0,
    ONE_POINT_FIVE,
    TWO
};

enum class Parity : uint8_t {
    NONE = 0,
    ODD,
    EVEN,
    MARK,
    SPACE
};

struct SerialConfig {
    std::vector<std::string> device_names {
        "/dev/ttyCH343USB0",
        "/dev/ttyCH343USB1",
        "/dev/ttyCH343USB2",
    };
    int baudrate = 2000000;
    int databits = 8;
    bool flowcontrol = false;
    StopBit stopbit = StopBit::TWO;
    Parity parity = Parity::NONE;
    int vtime_ds = 0;
    int vmin = 0;
    size_t bytes_per_read = 64;

    void load(const YAML::Node& config);
};

class Port {
public:
    explicit Port(SerialConfig config);
    ~Port();

    int open_port();
    bool close_port();
    bool reopen();

    bool is_port_open() const noexcept;
    int fd() const noexcept;
    std::string opened_device_name() const;

    int transmit(const uint8_t* buff, size_t write_size);
    int receive(uint8_t* buffer, size_t buffer_size);

private:
    bool init_port_locked();

private:
    mutable std::mutex io_mutex_;
    SerialConfig config_;
    int fd_ = -1;
    bool is_open_ = false;
    std::string opened_device_name_;
};

struct DecodeStats {
    uint64_t packets_ok = 0;
    uint64_t header_crc_errors = 0;
    uint64_t packet_crc_errors = 0;
    uint64_t dropped_bytes = 0;
};

class FrameDecoder {
public:
    explicit FrameDecoder(size_t max_buffer_size = 2048);

    void reset();
    void push_bytes(const uint8_t* data, size_t len);
    void push_bytes(const std::vector<uint8_t>& data);
    bool try_pop_frame(std::vector<uint8_t>& frame, DecodeStats* stats = nullptr);
    size_t buffered_size() const;

private:
    size_t max_buffer_size_;
    std::deque<uint8_t> rx_buffer_;
};

} // namespace awakening::ch343
