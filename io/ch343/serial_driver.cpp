#include "io/ch343/serial_driver.hpp"

#include "io/ch343/crc.hpp"
#include "tools/logger.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <sstream>

#include <fcntl.h>
#include <unistd.h>

#define termios asmtermios
#include <asm/termios.h>
#undef termios
#include <termios.h>

#define AWAKENING_INFO(...) tools::logger()->info(__VA_ARGS__)
#define AWAKENING_WARN(...) tools::logger()->warn(__VA_ARGS__)
#define AWAKENING_ERROR(...) tools::logger()->error(__VA_ARGS__)

namespace awakening::ch343 {
extern "C" int ioctl(int fd, unsigned long request, ...);

namespace {
StopBit parse_stop_bit(const YAML::Node& config, StopBit fallback) {
    if (!config["stop_bits"]) {
        return fallback;
    }

    if (config["stop_bits"].IsScalar()) {
        const auto raw = config["stop_bits"].as<std::string>();
        if (raw == "1" || raw == "one" || raw == "ONE") {
            return StopBit::ONE;
        }
        if (raw == "1.5" || raw == "one_point_five" || raw == "ONE_POINT_FIVE") {
            return StopBit::ONE_POINT_FIVE;
        }
        if (raw == "2" || raw == "two" || raw == "TWO") {
            return StopBit::TWO;
        }
    }

    return fallback;
}

Parity parse_parity(const YAML::Node& config, Parity fallback) {
    if (!config["parity"]) {
        return fallback;
    }

    if (config["parity"].IsScalar()) {
        const auto raw = config["parity"].as<std::string>();
        if (raw == "none" || raw == "NONE") {
            return Parity::NONE;
        }
        if (raw == "odd" || raw == "ODD") {
            return Parity::ODD;
        }
        if (raw == "even" || raw == "EVEN") {
            return Parity::EVEN;
        }
        if (raw == "mark" || raw == "MARK") {
            return Parity::MARK;
        }
        if (raw == "space" || raw == "SPACE") {
            return Parity::SPACE;
        }
    }

    return fallback;
}
} // namespace

void SerialConfig::load(const YAML::Node& config) {
    if (config["device_candidates"]) {
        device_names = config["device_candidates"].as<std::vector<std::string>>();
    } else if (config["device_name"]) {
        device_names = { config["device_name"].as<std::string>() };
    }

    if (config["baud_rate"]) {
        baudrate = config["baud_rate"].as<int>();
    }
    if (config["char_size"]) {
        databits = config["char_size"].as<int>();
    }
    if (config["flow_control"]) {
        flowcontrol = config["flow_control"].as<bool>();
    }
    if (config["vtime_ds"]) {
        vtime_ds = config["vtime_ds"].as<int>();
    }
    if (config["vmin"]) {
        vmin = config["vmin"].as<int>();
    }
    if (config["read_buf_size"]) {
        bytes_per_read = config["read_buf_size"].as<size_t>();
    }

    stopbit = parse_stop_bit(config, stopbit);
    parity = parse_parity(config, parity);
}

Port::Port(SerialConfig config): config_(std::move(config)) {}

Port::~Port() {
    close_port();
}

int Port::open_port() {
    std::lock_guard<std::mutex> lock(io_mutex_);
    static uint64_t open_fail_count = 0;

    if (is_open_) {
        return fd_;
    }

    for (const auto& device_name: config_.device_names) {
        const int fd = ::open(device_name.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
        if (fd < 0) {
            continue;
        }

        fd_ = fd;
        opened_device_name_ = device_name;

        int flags = fcntl(fd_, F_GETFL, 0);
        if (flags < 0) {
            AWAKENING_ERROR("ch343: fcntl(F_GETFL) failed for {}", device_name);
            close_port();
            continue;
        }

        flags &= ~O_NONBLOCK;
        if (fcntl(fd_, F_SETFL, flags) < 0) {
            AWAKENING_ERROR("ch343: fcntl(F_SETFL) failed for {}", device_name);
            close_port();
            continue;
        }

        if (::isatty(fd_) == 0) {
            AWAKENING_ERROR("ch343: {} is not tty", device_name);
            close_port();
            continue;
        }

        if (!init_port_locked()) {
            AWAKENING_ERROR("ch343: init failed for {}", device_name);
            close_port();
            continue;
        }

        is_open_ = true;
        open_fail_count = 0;
        AWAKENING_INFO("ch343: opened {}", device_name);
        return fd_;
    }

    ++open_fail_count;
    if (open_fail_count <= 5 || (open_fail_count % 50) == 0) {
        std::ostringstream candidates;
        for (size_t i = 0; i < config_.device_names.size(); ++i) {
            if (i > 0) {
                candidates << ", ";
            }
            candidates << config_.device_names[i];
        }
        AWAKENING_WARN(
            "ch343: no available serial device, candidates=[{}], retry_count={}",
            candidates.str(),
            open_fail_count
        );
    }

    return -1;
}

bool Port::close_port() {
    std::lock_guard<std::mutex> lock(io_mutex_);

    if (fd_ >= 0) {
        ::close(fd_);
    }
    fd_ = -1;
    is_open_ = false;
    return true;
}

bool Port::reopen() {
    close_port();
    return open_port() >= 0;
}

bool Port::is_port_open() const noexcept {
    std::lock_guard<std::mutex> lock(io_mutex_);
    return is_open_;
}

int Port::fd() const noexcept {
    std::lock_guard<std::mutex> lock(io_mutex_);
    return fd_;
}

std::string Port::opened_device_name() const {
    std::lock_guard<std::mutex> lock(io_mutex_);
    return opened_device_name_;
}

int Port::transmit(const uint8_t* buff, size_t write_size) {
    std::lock_guard<std::mutex> lock(io_mutex_);

    if (!is_open_ || fd_ < 0 || !buff || write_size == 0) {
        return -1;
    }

    const ssize_t wrote = ::write(fd_, buff, write_size);
    if (wrote < 0) {
        return -1;
    }

    return static_cast<int>(wrote);
}

int Port::receive(uint8_t* buffer, size_t buffer_size) {
    std::lock_guard<std::mutex> lock(io_mutex_);

    if (!is_open_ || fd_ < 0 || !buffer || buffer_size == 0) {
        return -1;
    }

    const size_t read_size = std::min(buffer_size, config_.bytes_per_read);
    const ssize_t n = ::read(fd_, buffer, read_size);
    if (n < 0) {
        if (errno == EINTR || errno == EAGAIN) {
            return 0;
        }
        return -1;
    }

    return static_cast<int>(n);
}

bool Port::init_port_locked() {
    if (fd_ < 0) {
        return false;
    }

    struct termios newtio {};
    struct termios oldtio {};

    if (tcgetattr(fd_, &oldtio) != 0) {
        return false;
    }

    newtio.c_cflag |= CLOCAL | CREAD;
    newtio.c_cflag &= ~CSIZE;

    switch (config_.databits) {
        case 5:
            newtio.c_cflag |= CS5;
            break;
        case 6:
            newtio.c_cflag |= CS6;
            break;
        case 7:
            newtio.c_cflag |= CS7;
            break;
        case 8:
            newtio.c_cflag |= CS8;
            break;
        default:
            return false;
    }

    switch (config_.parity) {
        case Parity::NONE:
            newtio.c_cflag &= ~PARENB;
            newtio.c_iflag &= ~INPCK;
            break;
        case Parity::ODD:
            newtio.c_cflag |= (PARODD | PARENB);
            newtio.c_iflag |= INPCK;
            break;
        case Parity::EVEN:
            newtio.c_cflag |= PARENB;
            newtio.c_cflag &= ~PARODD;
            newtio.c_iflag |= INPCK;
            break;
        case Parity::MARK:
            newtio.c_cflag |= PARENB;
            newtio.c_cflag |= CMSPAR;
            newtio.c_cflag |= PARODD;
            newtio.c_iflag |= INPCK;
            break;
        case Parity::SPACE:
            newtio.c_cflag |= PARENB;
            newtio.c_cflag |= CMSPAR;
            newtio.c_cflag &= ~PARODD;
            newtio.c_iflag |= INPCK;
            break;
    }

    switch (config_.stopbit) {
        case StopBit::ONE:
            newtio.c_cflag &= ~CSTOPB;
            break;
        case StopBit::ONE_POINT_FIVE:
        case StopBit::TWO:
            newtio.c_cflag |= CSTOPB;
            break;
    }

    if (config_.flowcontrol) {
        newtio.c_cflag |= CRTSCTS;
    } else {
        newtio.c_cflag &= ~CRTSCTS;
    }

    newtio.c_cc[VTIME] = static_cast<cc_t>(std::max(0, config_.vtime_ds));
    newtio.c_cc[VMIN] = static_cast<cc_t>(std::max(0, config_.vmin));

    tcflush(fd_, TCIOFLUSH);

    if (tcsetattr(fd_, TCSANOW, &newtio) != 0) {
        return false;
    }

    struct termios2 tio {};
    if (ioctl(fd_, TCGETS2, &tio)) {
        return false;
    }

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = config_.baudrate;
    tio.c_ospeed = config_.baudrate;

    if (ioctl(fd_, TCSETS2, &tio)) {
        return false;
    }

    if (ioctl(fd_, TCGETS2, &tio)) {
        return false;
    }

    return true;
}

FrameDecoder::FrameDecoder(size_t max_buffer_size): max_buffer_size_(max_buffer_size) {}

void FrameDecoder::reset() {
    rx_buffer_.clear();
}

void FrameDecoder::push_bytes(const uint8_t* data, size_t len) {
    if (!data || len == 0) {
        return;
    }

    rx_buffer_.insert(rx_buffer_.end(), data, data + len);
    if (rx_buffer_.size() > max_buffer_size_) {
        const size_t overflow = rx_buffer_.size() - max_buffer_size_;
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + overflow);
    }
}

void FrameDecoder::push_bytes(const std::vector<uint8_t>& data) {
    push_bytes(data.data(), data.size());
}

bool FrameDecoder::try_pop_frame(std::vector<uint8_t>& frame, DecodeStats* stats) {
    constexpr size_t kHeaderSize = sizeof(Header);
    static uint64_t header_crc_fail_count = 0;
    static uint64_t packet_crc_fail_count = 0;

    while (true) {
        if (rx_buffer_.empty()) {
            return false;
        }

        auto sof_it = std::find(rx_buffer_.begin(), rx_buffer_.end(), static_cast<uint8_t>(0xAAu));
        if (sof_it == rx_buffer_.end()) {
            if (stats) {
                stats->dropped_bytes += rx_buffer_.size();
            }
            rx_buffer_.clear();
            return false;
        }

        if (sof_it != rx_buffer_.begin()) {
            if (stats) {
                stats->dropped_bytes += static_cast<uint64_t>(std::distance(rx_buffer_.begin(), sof_it));
            }
            rx_buffer_.erase(rx_buffer_.begin(), sof_it);
        }

        if (rx_buffer_.size() < kHeaderSize) {
            return false;
        }

        std::vector<uint8_t> header_bytes(kHeaderSize);
        std::copy(rx_buffer_.begin(), rx_buffer_.begin() + kHeaderSize, header_bytes.begin());
        if (!crc16::verify_crc16_check_sum(header_bytes.data(), static_cast<uint32_t>(kHeaderSize))) {
            if (stats) {
                stats->header_crc_errors++;
                stats->dropped_bytes++;
            }
            ++header_crc_fail_count;
            if (header_crc_fail_count <= 5 || (header_crc_fail_count % 100) == 0) {
                AWAKENING_WARN(
                    "ch343 decoder: header crc failed, count={}, buffered={}",
                    header_crc_fail_count,
                    rx_buffer_.size()
                );
            }
            rx_buffer_.pop_front();
            continue;
        }

        const auto header = array_to_struct<Header>(header_bytes.data());
        const size_t frame_len = kHeaderSize + static_cast<size_t>(header.dataLen) + 2;
        if (frame_len > max_buffer_size_) {
            if (stats) {
                stats->packet_crc_errors++;
                stats->dropped_bytes++;
            }
            rx_buffer_.pop_front();
            continue;
        }

        if (rx_buffer_.size() < frame_len) {
            return false;
        }

        std::vector<uint8_t> packet(frame_len);
        std::copy(rx_buffer_.begin(), rx_buffer_.begin() + frame_len, packet.begin());
        if (!crc16::verify_crc16_check_sum(packet.data(), static_cast<uint32_t>(packet.size()))) {
            if (stats) {
                stats->packet_crc_errors++;
                stats->dropped_bytes++;
            }
            ++packet_crc_fail_count;
            if (packet_crc_fail_count <= 5 || (packet_crc_fail_count % 100) == 0) {
                AWAKENING_WARN(
                    "ch343 decoder: packet crc failed, count={}, frame_len={}",
                    packet_crc_fail_count,
                    frame_len
                );
            }
            rx_buffer_.pop_front();
            continue;
        }

        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + frame_len);
        if (stats) {
            stats->packets_ok++;
        }
        frame = std::move(packet);
        return true;
    }
}

size_t FrameDecoder::buffered_size() const {
    return rx_buffer_.size();
}

} // namespace awakening::ch343
