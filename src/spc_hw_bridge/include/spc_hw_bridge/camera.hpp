#pragma once

#include <cstdint>
#include <optional>
#include <vector>
#include <linux/videodev2.h>
#include <turbojpeg.h>

#include <sensor_msgs/msg/image.hpp>

namespace spc_hw_bridge
{

void decode_mjpeg(tjhandle decoder, const uint8_t * data, size_t size, sensor_msgs::msg::Image & image);
int64_t exposure_ns(const v4l2_buffer & buffer, int64_t monotonic_ns, int64_t realtime_ns);

class Camera
{
public:
  explicit Camera(bool front);
  ~Camera();
  Camera(const Camera &) = delete;
  Camera & operator=(const Camera &) = delete;
  int fd() const {return fd_;}
  std::optional<sensor_msgs::msg::Image> read_frame();

private:
  void configure(bool front);
  void release() noexcept;
  struct Mapping {void * address{}; size_t length{};};
  const char * frame_id_;
  int fd_{-1};
  bool streaming_{false};
  tjhandle decoder_{nullptr};
  std::vector<Mapping> buffers_;
  std::optional<uint32_t> sequence_;
  int64_t last_stamp_ns_{};
  uint64_t missed_{}, damaged_{};
};

}  // namespace spc_hw_bridge
