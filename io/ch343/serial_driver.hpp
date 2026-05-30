#pragma once

// C++ system
#include <atomic>
#include <functional>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <vector>

// C system
namespace rm_serial_driver
{

enum PkgState : uint8_t
{
    COMPLETE = 0,
    HEADER_INCOMPLETE,
    PAYLOAD_INCOMPLETE,
    CRC_HEADER_ERRROR,
    CRC_PKG_ERROR,
    OTHER
};

enum StopBit : uint8_t
{
    ONE = 0,
    ONE_POINT_FIVE,
    TWO
};

enum Parity : uint8_t
{
    NONE = 0,
    ODD,
    EVEN,
    MARK,
    SPACE
};

class SerialConfig
{
   public:
    SerialConfig() = delete;
    SerialConfig(int _bps, int _databit, bool _flow, StopBit _stopbits, Parity _paritys)
        : baudrate_(_bps), databits_(_databit), flowcontrol_(_flow), stopbit_(_stopbits), parity_(_paritys)
    {
    }
    ~SerialConfig();

    const char *devname_ = "/dev/ttyCH343USB0";
    int baudrate_        = 2000000;
    int databits_        = 8;
    bool flowcontrol_    = 0;
    StopBit stopbit_     = StopBit::ONE;
    Parity parity_       = Parity::NONE;
};

class Port
{
   public:
    Port(std::shared_ptr<SerialConfig> _ptr);
    ~Port();

    // port function
    int openPort();
    bool closePort();
    bool init();
    bool reopen();
    bool isPortInit();
    bool isPortOpen();

    // rx tx function
    int transmit(uint8_t *_buff, int _write_szie);
    int receive(uint8_t *_buffer);
    int fd_;

   private:
    std::shared_ptr<SerialConfig> config_;
    std::vector<const char *> device_names_ = {"/dev/ttyCH343USB0", "/dev/ttyCH343USB1", "/dev/ttyCH343USB2"};
    int flags_                              = 0;
    int num_per_read_                       = 0;
    int num_per_write_                      = 0;
    bool isinit_                            = false;
    bool isopen_                            = false;
    PkgState frame_state_;
};
}  // namespace rm_serial_driver
