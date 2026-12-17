#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include <termios.h>
#include <sensor_msgs/msg/imu.hpp>

namespace spc_hw_bridge
{

struct ImuSample
{
  sensor_msgs::msg::Imu message;
  std::optional<uint32_t> sample_us;
};

class ImuParser
{
public:
  std::vector<ImuSample> feed(const uint8_t * bytes, size_t size);
  size_t rejected() const {return rejected_;}
  uint64_t missed() const {return missed_;}

private:
  std::vector<uint8_t> buffer_;
  size_t rejected_{0};
  uint64_t missed_{0};
  std::optional<unsigned> last_tid_;
};

// Anchor device time to the read completing the newest sample in a batch.
class ImuClock
{
public:
  size_t stamp(std::vector<ImuSample> & samples, int64_t arrival_ns);

private:
  std::optional<uint32_t> last_tick_;
  int64_t elapsed_ns_{0};
  std::optional<int64_t> origin_ns_;
  std::optional<int64_t> last_stamp_ns_;
  std::optional<int64_t> last_arrival_ns_;
};

class ImuPort
{
public:
  ImuPort();
  ~ImuPort();
  ImuPort(const ImuPort &) = delete;
  ImuPort & operator=(const ImuPort &) = delete;
  int fd() const {return fd_;}

private:
  int fd_{-1};
  termios original_{};
};

}  // namespace spc_hw_bridge
