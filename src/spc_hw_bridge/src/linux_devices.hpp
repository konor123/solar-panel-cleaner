#pragma once

#include <cstddef>

namespace spc_hw_bridge
{
void require_capture_domain(std::size_t domain);
int open_camera_device(bool front);
int open_imu_device();
int video_ioctl(int fd, unsigned long request, void * arg);
}  // namespace spc_hw_bridge
