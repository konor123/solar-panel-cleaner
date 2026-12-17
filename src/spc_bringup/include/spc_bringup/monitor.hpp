#pragma once

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace spc_bringup
{

class TfOwners
{
public:
  using Gid = std::vector<uint8_t>;

  void observe(const std::string & parent, const std::string & child, bool is_static,
    const Gid & publisher)
  {
    if (child == "panel_map") {
      throw std::runtime_error("Unexpected parent for panel_map");
    }
    const auto expected = parents_.find(child);
    if (expected == parents_.end()) {
      return;
    }
    if (parent != expected->second || is_static != (parent == "base_link")) {
      throw std::runtime_error("Unexpected TF parent or topic for " + child);
    }
    if (std::none_of(publisher.begin(), publisher.end(), [](uint8_t b) {return b != 0;})) {
      throw std::runtime_error("Missing TF publisher ID for " + child);
    }
    const auto [owner, inserted] = owners_.emplace(child, publisher);
    if (!inserted && owner->second != publisher) {
      throw std::runtime_error("Conflicting TF publishers for " + child);
    }
  }

  std::string missing() const
  {
    std::string frames;
    for (const auto & edge : parents_) {
      if (!owners_.count(edge.first)) {
        frames += (frames.empty() ? "" : ",") + edge.first;
      }
    }
    return frames;
  }

private:
  const std::map<std::string, std::string> parents_{
    {"panel_odom", "panel_map"}, {"base_link", "panel_odom"},
    {"front_cam", "base_link"}, {"rear_cam", "base_link"}, {"imu760", "base_link"},
    {"tof1", "base_link"}, {"tof2", "base_link"}, {"tof3", "base_link"},
    {"tof4", "base_link"}, {"roller_brush", "base_link"}};
  std::map<std::string, Gid> owners_;
};

class Reception
{
public:
  using Clock = std::chrono::steady_clock;
  using Time = Clock::time_point;

  explicit Reception(Time start) : start_(start), last_(start) {}

  void record(Time now)
  {
    longest_ = std::max(longest_, now - last_);
    ++count_;
    last_ = now;
  }

  double hz(Time now) const
  {
    const double seconds = std::chrono::duration<double>(now - start_).count();
    return seconds > 0 ? count_ / seconds : 0.0;
  }

  double max_gap_s(Time now) const
  {
    return std::chrono::duration<double>(std::max(longest_, now - last_)).count();
  }

  uint64_t count() const {return count_;}

private:
  Time start_;
  Time last_;
  Clock::duration longest_{};
  uint64_t count_{0};
};

}  // namespace spc_bringup
