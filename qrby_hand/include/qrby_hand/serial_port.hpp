#pragma once

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <termios.h>
#include <unistd.h>

namespace qrby_hand
{

class SerialPort
{
public:
  SerialPort() = default;
  ~SerialPort() { close(); }

  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;

  bool open(const std::string & device, int baudrate, bool even_parity = false)
  {
    close();
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      last_error_ = std::strerror(errno);
      return false;
    }

    termios tio{};
    if (tcgetattr(fd_, &tio) != 0) {
      last_error_ = std::strerror(errno);
      close();
      return false;
    }

    cfmakeraw(&tio);
    tio.c_cflag |= CLOCAL | CREAD;
    tio.c_cflag &= ~CSTOPB;
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cflag &= ~CSIZE;
    tio.c_cflag |= CS8;
    if (even_parity) {
      tio.c_cflag |= PARENB;
      tio.c_cflag &= ~PARODD;
      tio.c_iflag |= INPCK;
    } else {
      tio.c_cflag &= ~PARENB;
    }
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;

    speed_t speed = B115200;
    switch (baudrate) {
      case 9600:
        speed = B9600;
        break;
      case 19200:
        speed = B19200;
        break;
      case 38400:
        speed = B38400;
        break;
      case 57600:
        speed = B57600;
        break;
      case 115200:
        speed = B115200;
        break;
      case 230400:
        speed = B230400;
        break;
      default:
        last_error_ = "unsupported baudrate";
        close();
        return false;
    }
    cfsetispeed(&tio, speed);
    cfsetospeed(&tio, speed);

    if (tcsetattr(fd_, TCSANOW, &tio) != 0) {
      last_error_ = std::strerror(errno);
      close();
      return false;
    }
    tcflush(fd_, TCIOFLUSH);
    last_error_.clear();
    return true;
  }

  void close()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool isOpen() const { return fd_ >= 0; }
  const std::string & lastError() const { return last_error_; }

  ssize_t writeBytes(const uint8_t * data, size_t n)
  {
    if (fd_ < 0) {
      return -1;
    }
    const ssize_t written = ::write(fd_, data, n);
    if (written < 0) {
      last_error_ = std::strerror(errno);
    }
    return written;
  }

  ssize_t readBytes(uint8_t * data, size_t n, int timeout_ms)
  {
    if (fd_ < 0) {
      return -1;
    }
    pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr <= 0) {
      return pr;
    }
    const ssize_t nread = ::read(fd_, data, n);
    if (nread < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      last_error_ = std::strerror(errno);
      return -1;
    }
    return nread < 0 ? 0 : nread;
  }

  ssize_t readExact(uint8_t * data, size_t n, int timeout_ms)
  {
    size_t got = 0;
    while (got < n) {
      const ssize_t nread = readBytes(data + got, n - got, timeout_ms);
      if (nread < 0) {
        return -1;
      }
      if (nread == 0) {
        return static_cast<ssize_t>(got);
      }
      got += static_cast<size_t>(nread);
    }
    return static_cast<ssize_t>(got);
  }

  void flushInput()
  {
    if (fd_ >= 0) {
      tcflush(fd_, TCIFLUSH);
    }
  }

private:
  int fd_{-1};
  std::string last_error_;
};

}  // namespace qrby_hand
