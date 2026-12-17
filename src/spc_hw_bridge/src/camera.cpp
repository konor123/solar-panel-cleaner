#include "spc_hw_bridge/camera.hpp"
#include "linux_devices.hpp"

#include <algorithm>
#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstring>
#include <stdexcept>
#include <string>
#include <system_error>

#include <sys/file.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

namespace spc_hw_bridge
{
namespace
{
constexpr unsigned width = 1280, height = 720;
constexpr auto capture_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

void check(int rc, const char * operation)
{
  if (rc < 0) {throw std::system_error(errno, std::generic_category(), operation);}
}

v4l2_buffer mmap_buffer(uint32_t index = 0)
{
  v4l2_buffer buffer{};
  buffer.type = capture_type;
  buffer.memory = V4L2_MEMORY_MMAP;
  buffer.index = index;
  return buffer;
}

int64_t now_ns(clockid_t clock)
{
  timespec time{};
  check(clock_gettime(clock, &time), "clock_gettime");
  return time.tv_sec * 1000000000LL + time.tv_nsec;
}
}  // namespace

void decode_mjpeg(tjhandle decoder, const uint8_t * data, size_t size, sensor_msgs::msg::Image & image)
{
  int w, h, subsampling, colorspace;
  if (tjDecompressHeader3(decoder, data, size, &w, &h, &subsampling, &colorspace) < 0 ||
    w != int(width) || h != int(height))
  {
    throw std::runtime_error("Invalid MJPEG header or dimensions");
  }
  image.width = width;
  image.height = height;
  image.step = width * 3;
  image.encoding = "rgb8";
  image.data.resize(image.step * height);
  if (tjDecompress2(decoder, data, size, image.data.data(), w, image.step, h,
    TJPF_RGB, TJFLAG_STOPONWARNING) < 0)
  {
    throw std::runtime_error("Incomplete or invalid MJPEG image");
  }
}

int64_t exposure_ns(const v4l2_buffer & buffer, int64_t monotonic_ns, int64_t realtime_ns)
{
  if ((buffer.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC ||
    (buffer.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) != V4L2_BUF_FLAG_TSTAMP_SRC_SOE)
  {
    throw std::runtime_error("Camera requires a monotonic V4L2 start-of-exposure timestamp");
  }
  if (buffer.timestamp.tv_sec < 0 || buffer.timestamp.tv_usec < 0 || buffer.timestamp.tv_usec >= 1000000 ||
    buffer.timestamp.tv_sec > monotonic_ns / 1000000000LL)
  {
    throw std::runtime_error("Invalid V4L2 exposure timestamp");
  }
  const int64_t stamp = buffer.timestamp.tv_sec * 1000000000LL + buffer.timestamp.tv_usec * 1000;
  if (stamp <= 0 || stamp > monotonic_ns) {throw std::runtime_error("Invalid V4L2 exposure time");}
  return realtime_ns - (monotonic_ns - stamp);
}

Camera::Camera(bool front) : frame_id_(front ? "front_cam" : "rear_cam")
{
  try {configure(front);} catch (...) {release(); throw;}
}

void Camera::configure(bool front)
{
  fd_ = open_camera_device(front);
  check(flock(fd_, LOCK_EX | LOCK_NB), "lock camera");
  v4l2_capability cap{};
  check(video_ioctl(fd_, VIDIOC_QUERYCAP, &cap), "query camera");
  const auto caps = cap.capabilities & V4L2_CAP_DEVICE_CAPS ? cap.device_caps : cap.capabilities;
  const auto required = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
  const auto card = reinterpret_cast<const char *>(cap.card);
  std::string model(card, strnlen(card, sizeof(cap.card)));
  std::transform(model.begin(), model.end(), model.begin(), [](unsigned char c) {return std::toupper(c);});
  if ((caps & required) != required || model.find(front ? "RYS" : "DECXIN") == std::string::npos) {
    throw std::runtime_error(std::string("Unexpected capture device for ") + frame_id_ + ": " + model);
  }
  v4l2_format format{};
  format.type = capture_type;
  format.fmt.pix.width = width;
  format.fmt.pix.height = height;
  format.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
  format.fmt.pix.field = V4L2_FIELD_ANY;
  check(video_ioctl(fd_, VIDIOC_S_FMT, &format), "set camera format");
  if (format.fmt.pix.width != width || format.fmt.pix.height != height ||
    format.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG)
  {
    throw std::runtime_error("Camera did not accept 1280x720 MJPG");
  }
  v4l2_streamparm rate{};
  rate.type = capture_type;
  rate.parm.capture.timeperframe = {1, 15};
  check(video_ioctl(fd_, VIDIOC_S_PARM, &rate), "set camera frame interval");
  const auto interval = rate.parm.capture.timeperframe;
  if (!interval.numerator || !interval.denominator) {throw std::runtime_error("Invalid camera interval");}
  std::fprintf(stderr, "%s: %s, MJPG %ux%u, negotiated %.2f fps\n", frame_id_, model.c_str(),
    width, height, double(interval.denominator) / interval.numerator);

  decoder_ = tjInitDecompress();
  if (!decoder_) {throw std::runtime_error("Cannot initialize JPEG decoder");}
  v4l2_requestbuffers request{};
  request.count = 4;
  request.type = capture_type;
  request.memory = V4L2_MEMORY_MMAP;
  check(video_ioctl(fd_, VIDIOC_REQBUFS, &request), "request camera buffers");
  if (request.count < 2) {throw std::runtime_error("Insufficient camera capture buffers");}
  buffers_.resize(request.count);
  for (uint32_t i = 0; i < request.count; ++i) {
    auto buffer = mmap_buffer(i);
    check(video_ioctl(fd_, VIDIOC_QUERYBUF, &buffer), "query camera buffer");
    void * address = mmap(nullptr, buffer.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buffer.m.offset);
    if (address == MAP_FAILED) {throw std::system_error(errno, std::generic_category(), "mmap camera");}
    buffers_[i] = {address, buffer.length};
    check(video_ioctl(fd_, VIDIOC_QBUF, &buffer), "queue camera buffer");
  }
  auto type = capture_type;
  check(video_ioctl(fd_, VIDIOC_STREAMON, &type), "start camera stream");
  streaming_ = true;
}

std::optional<sensor_msgs::msg::Image> Camera::read_frame()
{
  auto buffer = mmap_buffer();
  const int result = video_ioctl(fd_, VIDIOC_DQBUF, &buffer);
  if (result < 0 && errno == EAGAIN) {return std::nullopt;}
  check(result, "dequeue camera buffer");
  if (buffer.index >= buffers_.size()) {throw std::runtime_error("Invalid capture buffer index");}
  const auto & mapping = buffers_[buffer.index];
  if (buffer.bytesused > mapping.length) {throw std::runtime_error("Oversized capture buffer");}
  if (sequence_) {
    const uint32_t delta = buffer.sequence - *sequence_;
    if (!delta || delta >= 0x80000000u) {throw std::runtime_error("Camera sequence stopped or regressed");}
    missed_ += delta - 1;
  }
  sequence_ = buffer.sequence;
  std::optional<sensor_msgs::msg::Image> image;
  if (buffer.bytesused && !(buffer.flags & V4L2_BUF_FLAG_ERROR)) {
    const auto mono = now_ns(CLOCK_MONOTONIC);
    const auto stamp = exposure_ns(buffer, mono, now_ns(CLOCK_REALTIME));
    if (stamp <= last_stamp_ns_) {throw std::runtime_error("Camera exposure time regressed");}
    last_stamp_ns_ = stamp;
    image.emplace();
    image->header.frame_id = frame_id_;
    image->header.stamp.sec = static_cast<int32_t>(stamp / 1000000000);
    image->header.stamp.nanosec = static_cast<uint32_t>(stamp % 1000000000);
    try {
      decode_mjpeg(decoder_, static_cast<const uint8_t *>(mapping.address), buffer.bytesused, *image);
    } catch (const std::runtime_error &) {
      image.reset();
    }
  }
  if (!image) {++damaged_;}
  check(video_ioctl(fd_, VIDIOC_QBUF, &buffer), "return camera buffer");
  return image;
}

void Camera::release() noexcept
{
  if (streaming_) {
    auto type = capture_type;
    video_ioctl(fd_, VIDIOC_STREAMOFF, &type);
    std::fprintf(stderr, "%s: sequence gaps=%llu, unusable buffers=%llu\n", frame_id_,
      static_cast<unsigned long long>(missed_), static_cast<unsigned long long>(damaged_));
  }
  for (const auto & mapping : buffers_) {
    if (mapping.length) {munmap(mapping.address, mapping.length);}
  }
  if (decoder_) {tjDestroy(decoder_);}
  if (fd_ >= 0) {close(fd_);}
}

Camera::~Camera() {release();}

}  // namespace spc_hw_bridge
