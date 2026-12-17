#include "spc_hw_bridge/imu.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>

namespace spc_hw_bridge
{
namespace
{

uint32_t u32(const uint8_t * p)
{
  return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

double signed_value(const uint8_t * p)
{
  const int64_t value = u32(p);
  return value >= (int64_t{1} << 31) ? value - (int64_t{1} << 32) : value;
}

geometry_msgs::msg::Vector3 flu_vector(const uint8_t * p, double scale)
{
  geometry_msgs::msg::Vector3 v;
  v.x = signed_value(p) * scale;
  v.y = -signed_value(p + 4) * scale;
  v.z = -signed_value(p + 8) * scale;
  return v;
}

std::optional<ImuSample> decode(const uint8_t * p, size_t len)
{
  ImuSample sample;
  bool accel = false, gyro = false;
  while (len >= 2) {
    const auto id = p[0];
    const size_t size = p[1];
    p += 2;
    len -= 2;
    if (size > len) {return std::nullopt;}
    switch (id) {
      case 0x10:
        if (accel || size != 12) {return std::nullopt;}
        sample.message.linear_acceleration = flu_vector(p, 1e-6);
        accel = true;
        break;
      case 0x20:
        if (gyro || size != 12) {return std::nullopt;}
        sample.message.angular_velocity = flu_vector(p, 1e-6 * 3.141592653589793 / 180.0);
        gyro = true;
        break;
      case 0x51:
        if (sample.sample_us || size != 4) {return std::nullopt;}
        sample.sample_us = u32(p);
        break;
      default:
        break;
    }
    p += size;
    len -= size;
  }
  if (len || !accel || !gyro) {return std::nullopt;}
  sample.message.header.frame_id = "imu760";
  sample.message.orientation_covariance[0] = -1;
  return sample;
}

}  // namespace

std::vector<ImuSample> ImuParser::feed(const uint8_t * bytes, size_t size)
{
  if (!size) {return {};}
  buffer_.insert(buffer_.end(), bytes, bytes + size);
  std::vector<ImuSample> result;
  static constexpr std::array<uint8_t, 2> header{0x59, 0x53};
  auto pos = buffer_.begin();
  while (pos != buffer_.end()) {
    const auto start = std::search(pos, buffer_.end(), header.begin(), header.end());
    if (start == buffer_.end()) {
      pos = buffer_.end() - (buffer_.back() == header[0] ? 1 : 0);
      break;
    }
    pos = start;
    if (buffer_.end() - pos < 5) {break;}
    const size_t length = pos[4];
    const auto total = static_cast<std::ptrdiff_t>(length + 7);
    if (buffer_.end() - pos < total) {break;}
    uint8_t ck1 = 0, ck2 = 0;
    for (auto it = pos + 2; it != pos + total - 2; ++it) {
      ck1 += *it;
      ck2 += ck1;
    }
    if (ck1 != pos[total - 2] || ck2 != pos[total - 1]) {
      ++rejected_;
      ++pos;
      continue;
    }
    const unsigned tid = pos[2] | (unsigned(pos[3]) << 8);
    auto sample = tid >= 1 && tid <= 60000 ? decode(&pos[5], length) : std::nullopt;
    if (!sample || tid == last_tid_) {
      ++rejected_;
    } else {
      if (last_tid_) {
        const unsigned delta = (tid + 60000 - *last_tid_) % 60000;
        if (delta >= 30000) {throw std::runtime_error("IMU frame sequence regressed");}
        missed_ += delta - 1;
      }
      last_tid_ = tid;
      result.push_back(std::move(*sample));
    }
    pos += total;
  }
  buffer_.erase(buffer_.begin(), pos);
  return result;
}

size_t ImuClock::stamp(std::vector<ImuSample> & samples, int64_t arrival_ns)
{
  if (last_arrival_ns_ && arrival_ns < *last_arrival_ns_) {
    throw std::runtime_error("IMU host clock regressed");
  }
  last_arrival_ns_ = arrival_ns;
  std::vector<int64_t> elapsed;
  bool have_device_time = false;
  for (const auto & sample : samples) {
    if (sample.sample_us) {
      have_device_time = true;
      if (last_tick_) {
        const uint32_t delta = *sample.sample_us - *last_tick_;
        if (delta == 0 || delta >= 0x80000000u) {
          throw std::runtime_error("IMU sample clock repeated or went backwards");
        }
        elapsed_ns_ += int64_t(delta) * 1000;
      }
      last_tick_ = sample.sample_us;
    }
    elapsed.push_back(elapsed_ns_);
  }
  if (have_device_time) {
    const auto observed_origin = arrival_ns - elapsed_ns_;
    if (!origin_ns_ || observed_origin < *origin_ns_) {origin_ns_ = observed_origin;}
  }
  size_t kept = 0;
  for (size_t i = 0; i < samples.size(); ++i) {
    const int64_t ns = samples[i].sample_us ? *origin_ns_ + elapsed[i] : arrival_ns;
    // A shorter transport delay can move the host anchor earlier. Only publish fresh samples.
    if (last_stamp_ns_ && (ns < *last_stamp_ns_ || (samples[i].sample_us && ns == *last_stamp_ns_))) {
      continue;
    }
    last_stamp_ns_ = ns;
    samples[i].message.header.stamp.sec = static_cast<int32_t>(ns / 1000000000);
    samples[i].message.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000);
    if (kept != i) {samples[kept] = std::move(samples[i]);}
    ++kept;
  }
  const auto dropped = samples.size() - kept;
  samples.resize(kept);
  return dropped;
}

}  // namespace spc_hw_bridge
