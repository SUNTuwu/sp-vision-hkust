#include "io/ch343/serial_driver.hpp"

#include <errno.h>
#include <fcntl.h>
#include <getopt.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#define termios asmtermios
#include <asm/termios.h>
#undef termios
#include <termios.h>

namespace rm_serial_driver
{
extern "C" int ioctl(int _d, unsigned long _request, ...);

Port::Port(std::shared_ptr<SerialConfig> _ptr)
{
    config_ = _ptr;
    fd_     = -1;
}

bool Port::init()
{
    // init port
    struct termios newtio;
    struct termios oldtio;
    bzero(&newtio, sizeof(newtio));
    bzero(&oldtio, sizeof(oldtio));

    if (tcgetattr(fd_, &oldtio) != 0)
    {
        perror("tcgetattr");
        return false;
    }
    newtio.c_cflag |= CLOCAL | CREAD;
    newtio.c_cflag &= ~CSIZE;

    /* set data bits */
    switch (config_->databits_)
    {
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
        fprintf(stderr, "unsupported data size\n");
        return false;
    }
    /* set parity */
    switch (config_->parity_)
    {
    case Parity::NONE:
        newtio.c_cflag &= ~PARENB; /* Clear parity enable */
        newtio.c_iflag &= ~INPCK;  /* Disable input parity check */
        break;
    case Parity::ODD:
        newtio.c_cflag |= (PARODD | PARENB); /* Odd parity instead of even */
        newtio.c_iflag |= INPCK;             /* Enable input parity check */
        break;
    case Parity::EVEN:
        newtio.c_cflag |= PARENB;  /* Enable parity */
        newtio.c_cflag &= ~PARODD; /* Even parity instead of odd */
        newtio.c_iflag |= INPCK;   /* Enable input parity check */
        break;
    case Parity::MARK:
        newtio.c_cflag |= PARENB; /* Enable parity */
        newtio.c_cflag |= CMSPAR; /* Stick parity instead */
        newtio.c_cflag |= PARODD; /* Even parity instead of odd */
        newtio.c_iflag |= INPCK;  /* Enable input parity check */
        break;
    case Parity::SPACE:
        newtio.c_cflag |= PARENB;  /* Enable parity */
        newtio.c_cflag |= CMSPAR;  /* Stick parity instead */
        newtio.c_cflag &= ~PARODD; /* Even parity instead of odd */
        newtio.c_iflag |= INPCK;   /* Enable input parity check */
        break;
    default:
        fprintf(stderr, "unsupported parity\n");
        return false;
    }

    /* set stop bits */
    switch (config_->stopbit_)
    {
    case StopBit::ONE:
        newtio.c_cflag &= ~CSTOPB;
        break;
    case StopBit::TWO:
        newtio.c_cflag |= CSTOPB;
        break;
    default:
        perror("unsupported stop bits\n");
        return false;
    }

    if (config_->flowcontrol_)
        newtio.c_cflag |= CRTSCTS;
    else
        newtio.c_cflag &= ~CRTSCTS;

    newtio.c_cc[VTIME] = 10; /* Time-out value (tenths of a second) [!ICANON]. */
    newtio.c_cc[VMIN]  = 0;  /* Minimum number of bytes read at once [!ICANON]. */
    tcflush(fd_, TCIOFLUSH);

    if (tcsetattr(fd_, TCSANOW, &newtio) != 0)
    {
        perror("tcsetattr");
        return false;
    }

    struct termios2 tio;

    if (ioctl(fd_, TCGETS2, &tio))
    {
        perror("TCGETS2");
        return false;
    }

    tio.c_cflag &= ~CBAUD;
    tio.c_cflag |= BOTHER;
    tio.c_ispeed = config_->baudrate_;
    tio.c_ospeed = config_->baudrate_;

    if (ioctl(fd_, TCSETS2, &tio))
    {
        perror("TCSETS2");
        return false;
    }

    if (ioctl(fd_, TCGETS2, &tio))
    {
        perror("TCGETS2");
        return false;
    }
    isinit_ = true;
    return true;
}

int Port::openPort()
{
    if (isPortOpen())
    {
        closePort();
    }

    fd_ = -1;
    isopen_ = false;
    isinit_ = false;

    for (auto device_name : device_names_)
    {
        int candidate_fd = open(device_name, O_RDWR | O_NOCTTY | O_NDELAY);
        if (candidate_fd < 0)
        {
            continue;
        }

        flags_ = fcntl(candidate_fd, F_GETFL, 0);
        if (flags_ < 0)
        {
            close(candidate_fd);
            continue;
        }

        flags_ &= ~O_NONBLOCK;
        if (fcntl(candidate_fd, F_SETFL, flags_) < 0)
        {
            close(candidate_fd);
            continue;
        }

        if (isatty(candidate_fd) == 0)
        {
            close(candidate_fd);
            continue;
        }

        fd_ = candidate_fd;
        config_->devname_ = device_name;

        if (!init())
        {
            close(fd_);
            fd_ = -1;
            continue;
        }

        isopen_ = true;
        return fd_;
    }

    perror("open device failed");
    return -1;
}

int Port::transmit(uint8_t *buff, int writeSize)
{
    int num_per_write = write(fd_, buff, writeSize);
    if (num_per_write > 0)
        return num_per_write;
    else
        return -1;
}

int Port::receive(uint8_t *buffer)
{
    // do not change the 64 -> size of the usb driver.
    num_per_read_ = read(fd_, buffer, 64);
    return num_per_read_;
}

bool Port::closePort()
{
    if (fd_ >= 0)
    {
        close(fd_);
        fd_ = -1;
    }
    isopen_ = false;
    isinit_ = false;
    return true;
}

bool Port::reopen()
{
    if (isPortOpen())
        closePort();

    if (openPort())
        return true;

    return false;
}

bool Port::isPortInit()
{
    if (isinit_)
        return true;
    else
        return false;
}

bool Port::isPortOpen()
{
    if (isopen_)
        return true;
    else
        return false;
}

Port::~Port() {}
SerialConfig::~SerialConfig() {}

}  // namespace rm_serial_driver
