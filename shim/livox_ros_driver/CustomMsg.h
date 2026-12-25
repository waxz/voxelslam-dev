#pragma once
#include "ros_shim.hpp"
namespace livox_ros_driver {
struct CustomPoint { uint32_t offset_time = 0; float x = 0, y = 0, z = 0; uint8_t reflectivity = 0, tag = 0, line = 0; };
struct CustomMsg {
  std_msgs::Header header; uint64_t timebase = 0; uint32_t point_num = 0; std::vector<CustomPoint> points;
  using Ptr = std::shared_ptr<CustomMsg>; using ConstPtr = std::shared_ptr<const CustomMsg>;
};
}
