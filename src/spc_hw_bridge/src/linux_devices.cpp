#include "linux_devices.hpp"

#include <cerrno>
#include <cstdlib>
#include <regex>
#include <stdexcept>
#include <system_error>

#include <fcntl.h>
#include <limits.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sysmacros.h>
#include <unistd.h>

namespace spc_hw_bridge
{
namespace
{
int open_character_device(const char * path, unsigned expected_major, int access)
{
  struct stat device{};
  if (lstat(path, &device) < 0) {throw std::system_error(errno, std::generic_category(), path);}
  if (!S_ISCHR(device.st_mode) || major(device.st_rdev) != expected_major) {
    throw std::runtime_error(std::string("Unexpected device type at ") + path);
  }
  const int fd = open(path, access | O_CLOEXEC | O_NONBLOCK | O_NOFOLLOW | O_NOCTTY);
  if (fd < 0) {throw std::system_error(errno, std::generic_category(), path);}
  struct stat opened{};
  if (fstat(fd, &opened) < 0) {
    const int error = errno;
    close(fd);
    throw std::system_error(error, std::generic_category(), "fstat sensor");
  }
  if (!S_ISCHR(opened.st_mode) || opened.st_rdev != device.st_rdev) {
    close(fd);
    throw std::runtime_error(std::string("Sensor changed during open: ") + path);
  }
  return fd;
}
}  // namespace

void require_capture_domain(std::size_t domain)
{
  if (domain != 42) {throw std::runtime_error("Set ROS_DOMAIN_ID=42 for the Stage 0 sensor owner");}
}

int open_camera_device(bool front)
{
  return open_character_device(front ? "/dev/video49" : "/dev/video47", 81, O_RDWR);
}

int open_imu_device()
{
  char path[PATH_MAX];
  if (!realpath("/dev/imu760", path)) {
    throw std::system_error(errno, std::generic_category(), "resolve IMU alias");
  }
  if (!std::regex_match(path, std::regex("/dev/ttyUSB[0-9]+"))) {
    throw std::runtime_error("IMU alias must resolve to a USB serial port");
  }
  return open_character_device(path, 188, O_RDONLY);
}

int video_ioctl(int fd, unsigned long request, void * arg)
{
  int result;
  do {result = ioctl(fd, request, arg);} while (result < 0 && errno == EINTR);
  return result;
}

}  // namespace spc_hw_bridge
