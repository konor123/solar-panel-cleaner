// Kernel interface for the isolated DDS test. Only linked into sensor_capture_fixture.
#include "linux_devices.hpp"
#include <turbojpeg.h>
#include <cstdint>
#include <string>

#include <array>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <thread>
#include <vector>

#include <linux/videodev2.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

namespace
{
struct EmulatedCamera
{
  const char * model;
  int fd{-1};
  unsigned long jpeg_size{};
  uint32_t sequence{};
};
std::array<EmulatedCamera, 2> cameras{{
  {"RYS RGB fixture"}, {"DECXIN fixture"}}};

}  // namespace

namespace spc_hw_bridge
{
void require_capture_domain(std::size_t domain)
{
  if (domain == 42) {throw std::runtime_error("Fixture requires an isolated ROS domain");}
}

int open_imu_device()
{
  const auto descriptor = std::getenv("IMU_FIXTURE_FD");
  if (!descriptor) {throw std::runtime_error("Missing fixture IMU");}
  const int fd = dup(std::stoi(descriptor));
  if (fd < 0) {throw std::runtime_error("Cannot open fixture IMU");}
  return fd;
}

int open_camera_device(bool front)
{
  auto & cam = cameras[front ? 0 : 1];
  cam.fd = memfd_create("camera_fixture", MFD_CLOEXEC);
  const int w = 1280, h = 720;
  std::vector<uint8_t> rgb(w * h * 3, 0);
  for (size_t i = front ? 0 : 2; i < rgb.size(); i += 3) {rgb[i] = 255;}
  tjhandle encoder = tjInitCompress();
  unsigned char * jpeg = nullptr;
  const auto rc = tjCompress2(encoder, rgb.data(), w, 0, h, TJPF_RGB,
      &jpeg, &cam.jpeg_size, TJSAMP_444, 90, 0);
  if (rc != 0 || write(cam.fd, jpeg, cam.jpeg_size) != static_cast<ssize_t>(cam.jpeg_size)) {
    throw std::runtime_error("Cannot create fixture JPEG");
  }
  tjFree(jpeg);
  tjDestroy(encoder);
  return cam.fd;
}

int video_ioctl(int fd, unsigned long request, void * arg)
{
  auto it = std::find_if(cameras.begin(), cameras.end(), [fd](const auto & c) {return c.fd == fd;});
  if (it == cameras.end()) {errno = EBADF; return -1;}
  switch (request) {
    case VIDIOC_QUERYCAP: {
      auto & cap = *static_cast<v4l2_capability *>(arg);
      cap.capabilities = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
      std::strcpy(reinterpret_cast<char *>(cap.card), it->model);
      break;
    }
    case VIDIOC_QUERYBUF:
      static_cast<v4l2_buffer *>(arg)->length = it->jpeg_size;
      break;
    case VIDIOC_DQBUF: {
      std::this_thread::sleep_for(std::chrono::milliseconds(65));
      auto & b = *static_cast<v4l2_buffer *>(arg);
      timespec ts{};
      clock_gettime(CLOCK_MONOTONIC, &ts);
      const auto us = ts.tv_sec * 1000000LL + ts.tv_nsec / 1000 - 150000;
      b.timestamp.tv_sec = us / 1000000;
      b.timestamp.tv_usec = us % 1000000;
      b.flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC | V4L2_BUF_FLAG_TSTAMP_SRC_SOE;
      b.bytesused = it->jpeg_size;
      b.sequence = it->sequence++;
      break;
    }
    case VIDIOC_S_FMT: case VIDIOC_S_PARM: case VIDIOC_REQBUFS: case VIDIOC_QBUF:
    case VIDIOC_STREAMON: case VIDIOC_STREAMOFF:
      break;
    default:
      errno = EINVAL;
      return -1;
  }
  return 0;
}
}  // namespace spc_hw_bridge
