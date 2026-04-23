#ifndef MOTOR_CONTROLLER__SERIAL_PORT_HPP_
#define MOTOR_CONTROLLER__SERIAL_PORT_HPP_

#include <string>
#include <vector>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <system_error>

namespace motor_controller
{

class SerialPort
{
public:
  SerialPort() : fd_(-1) {}
  ~SerialPort() { close(); }

  void open(const std::string & device, int baud_rate)
  {
    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::system_error(errno, std::generic_category(), "Failed to open serial port");
    }

    struct termios tty;
    if (tcgetattr(fd_, &tty) != 0) {
      throw std::system_error(errno, std::generic_category(), "tcgetattr failed");
    }

    speed_t speed;
    switch (baud_rate) {
      case 9600: speed = B9600; break;
      case 115200: speed = B115200; break;
      case 230400: speed = B230400; break;
      case 460800: speed = B460800; break;
      case 500000: speed = B500000; break;
      case 921600: speed = B921600; break;
      case 1000000: speed = B1000000; break;
      default: speed = B115200;
    }

    cfsetospeed(&tty, speed);
    cfsetispeed(&tty, speed);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0; // Non-blocking

    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
      throw std::system_error(errno, std::generic_category(), "tcsetattr failed");
    }
  }

  void close()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

  ssize_t write(const uint8_t * data, size_t len)
  {
    return ::write(fd_, data, len);
  }

  ssize_t read(uint8_t * data, size_t len)
  {
    return ::read(fd_, data, len);
  }

  bool is_open() const { return fd_ >= 0; }

private:
  int fd_;
};

}  // namespace motor_controller

#endif  // MOTOR_CONTROLLER__SERIAL_PORT_HPP_
