#include "spc_hw_bridge/imu.hpp"
#include "linux_devices.hpp"

#include <cerrno>
#include <system_error>

#include <sys/file.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace spc_hw_bridge
{
namespace
{

void check(int result, const char * operation)
{
  if (result == -1) {throw std::system_error(errno, std::generic_category(), operation);}
}

}  // namespace

ImuPort::ImuPort()
{
  fd_ = open_imu_device();
  bool exclusive = false;
  try {
    check(flock(fd_, LOCK_EX | LOCK_NB), "lock IMU");
    check(ioctl(fd_, TIOCEXCL, nullptr), "exclusive IMU");
    exclusive = true;
    check(tcgetattr(fd_, &original_), "get IMU termios");
    termios config = original_;
    cfmakeraw(&config);
    config.c_iflag &= ~(IXOFF | IXANY | INPCK | IGNPAR);
    config.c_cflag &= ~(CSTOPB | CRTSCTS | HUPCL);
    config.c_cflag |= CLOCAL | CREAD;
    check(cfsetispeed(&config, B460800), "IMU input speed");
    check(cfsetospeed(&config, B460800), "IMU output speed");
    check(tcsetattr(fd_, TCSANOW, &config), "set IMU termios");
    if (tcflush(fd_, TCIFLUSH) < 0) {
      const auto error = errno;
      tcsetattr(fd_, TCSANOW, &original_);
      throw std::system_error(error, std::generic_category(), "clear pending IMU input");
    }
  } catch (...) {
    if (exclusive) {ioctl(fd_, TIOCNXCL, nullptr);}
    close(fd_);
    throw;
  }
}

ImuPort::~ImuPort()
{
  tcsetattr(fd_, TCSANOW, &original_);
  ioctl(fd_, TIOCNXCL, nullptr);
  close(fd_);
}

}  // namespace spc_hw_bridge
