#pragma once
// Stand-ins for the parts of ROS that Voxel-SLAM touches, so that its sources compile unchanged and run on a recording: parameters come from
// a YAML file, subscribers are called by ros::spinOnce() with the next message of the recording, publishers only call a hook (the driver reads the poses there). GPL-2.0, as Voxel-SLAM.
#include <any>
#include <array>
#include <chrono>
#include <iostream>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <typeindex>
#include <vector>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/register_point_struct.h>
#include <yaml-cpp/yaml.h>

#define ROS_INFO(...) ((void)0)
#define ROS_DEBUG(...) ((void)0)
#define ROS_WARN(...) (std::fprintf(stderr, "[WARN] " __VA_ARGS__), std::fprintf(stderr, "\n"))
#define ROS_ERROR(...) (std::fprintf(stderr, "[ERROR] " __VA_ARGS__), std::fprintf(stderr, "\n"))
#define ROS_ASSERT(x) ((void)0)
#define ROS_INFO_STREAM(x) ((void)0)
#define ROS_WARN_STREAM(x) (std::cerr << x << "\n")
#define ROS_ERROR_STREAM(x) (std::cerr << x << "\n")

namespace shim {
inline YAML::Node &params() { static YAML::Node n; return n; }
inline YAML::Node find(const std::string &name) {  // "a/b/c"
  YAML::Node n = YAML::Clone(params());
  size_t i = 0;
  while (i <= name.size()) {
    const size_t e = std::min(name.find('/', i), name.size());
    const std::string k = name.substr(i, e - i);
    if (!k.empty()) {
      if (!n.IsMap() || !n[k]) return YAML::Node(YAML::NodeType::Undefined);
      n.reset(n[k]);
    }
    i = e + 1;
  }
  return n;
}
template <class T> bool get(const std::string &name, T &v) {
  static std::mutex m;  // three threads read parameters
  const std::lock_guard<std::mutex> l(m);
  const YAML::Node n = find(name);
  if (!n.IsDefined() || n.IsNull()) return false;
  if constexpr (std::is_same_v<T, bool>) { try { v = n.as<bool>(); } catch (...) { v = n.as<int>() != 0; } }
  else if constexpr (std::is_same_v<T, int>) { try { v = n.as<int>(); } catch (...) { v = (int)n.as<double>(); } }
  else v = n.as<T>();
  return true;
}
inline std::map<std::type_index, std::function<void(const std::any &)>> &subscribers() { static std::map<std::type_index, std::function<void(const std::any &)>> m; return m; }
template <class M> void deliver(const std::shared_ptr<const M> &m) {
  const auto s = subscribers().find(typeid(M));
  if (s != subscribers().end()) s->second(m);
}
// set by the driver: hands over the next message; false: the recording has ended and everything has been worked off
inline std::function<bool()> &feed() { static std::function<bool()> f; return f; }
inline std::function<void(const std::string &)> &published() { static std::function<void(const std::string &)> f; return f; }
inline bool &running() { static bool r = true; return r; }
}  // namespace shim

namespace ros {
struct Duration { double s = 0; Duration() = default; explicit Duration(double x) : s(x) {} double toSec() const { return s; } void sleep() const {} };
struct Time {
  double sec = 0;
  Time() = default;
  explicit Time(double s) : sec(s) {}
  Time &fromSec(double s) { sec = s; return *this; }
  double toSec() const { return sec; }
  static Time now() { return Time(std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count()); }
};
struct Rate { explicit Rate(double) {} void sleep() {} };
struct TimerEvent {};
struct Timer {};
struct Publisher { std::string topic; template <class T> void publish(const T &) const { if (shim::published()) shim::published()(topic); } int getNumSubscribers() const { return 0; } };
struct Subscriber {};
inline void init(int, char **, const std::string &) {}
inline bool ok() { return shim::running(); }
inline void spin() {}
inline void spinOnce() { if (shim::feed() && !shim::feed()()) shim::running() = false; }
struct NodeHandle {
  bool ok() const { return shim::running(); }
  template <class T> bool param(const std::string &n, T &v, const T &d) const { if (shim::get(n, v)) return true; v = d; return false; }
  template <class T> bool getParam(const std::string &n, T &v) const { return shim::get(n, v); }
  template <class M> Publisher advertise(const std::string &t, int) { return {t}; }
  template <class C, class M> Subscriber subscribe(const std::string &, int, void (C::*f)(const std::shared_ptr<const M> &), C *o) {
    shim::subscribers()[typeid(M)] = [f, o](const std::any &a) { (o->*f)(std::any_cast<const std::shared_ptr<const M> &>(a)); };
    return {};
  }
  template <class M> Subscriber subscribe(const std::string &, int, void (*f)(const std::shared_ptr<const M> &)) {
    shim::subscribers()[typeid(M)] = [f](const std::any &a) { f(std::any_cast<const std::shared_ptr<const M> &>(a)); };
    return {};
  }
  template <class C> Timer createTimer(Duration, void (C::*)(const TimerEvent &), C *) { return {}; }
};
namespace param {
template <class T> bool get(const std::string &n, T &v) { return shim::get(n, v); }
inline bool has(const std::string &n) { return shim::find(n).IsDefined(); }
}
inline bool hasParam(const std::string &n) { return param::has(n); }
}  // namespace ros

namespace std_msgs {
struct Header { uint32_t seq = 0; ros::Time stamp; std::string frame_id; };
struct ColorRGBA { float r = 0, g = 0, b = 0, a = 0; };
}
namespace geometry_msgs {
struct Vector3 { double x = 0, y = 0, z = 0; };
struct Point { double x = 0, y = 0, z = 0; };
struct Quaternion { double x = 0, y = 0, z = 0, w = 1; };
struct Pose { Point position; Quaternion orientation; };
struct PoseStamped { std_msgs::Header header; Pose pose; };
struct PoseWithCovariance { Pose pose; std::array<double, 36> covariance{}; };
struct Twist { Vector3 linear, angular; };
struct TwistWithCovariance { Twist twist; std::array<double, 36> covariance{}; };
}
namespace sensor_msgs {
struct Imu {
  std_msgs::Header header;
  geometry_msgs::Quaternion orientation;
  geometry_msgs::Vector3 angular_velocity, linear_acceleration;
  using Ptr = std::shared_ptr<Imu>;
  using ConstPtr = std::shared_ptr<const Imu>;
};
using ImuPtr = Imu::Ptr;
using ImuConstPtr = Imu::ConstPtr;
struct PointCloud2 {
  std_msgs::Header header;
  struct P { float x, y, z, intensity; uint32_t t; uint8_t ring; };
  std::vector<P> points;  // as the driver sent them, points without a return included
  using Ptr = std::shared_ptr<PointCloud2>;
  using ConstPtr = std::shared_ptr<const PointCloud2>;
};
using PointCloud2Ptr = PointCloud2::Ptr;
using PointCloud2ConstPtr = PointCloud2::ConstPtr;
}
namespace nav_msgs {
struct Odometry { std_msgs::Header header; std::string child_frame_id; geometry_msgs::PoseWithCovariance pose; geometry_msgs::TwistWithCovariance twist; };
struct Path { std_msgs::Header header; std::vector<geometry_msgs::PoseStamped> poses; };
}
namespace visualization_msgs {
struct Marker {
  enum { CYLINDER = 3, ADD = 0, DELETE = 2, LINE_LIST = 5, ARROW = 0, SPHERE = 2 };
  std_msgs::Header header; std::string ns; int id = 0, type = 0, action = 0; geometry_msgs::Pose pose; geometry_msgs::Vector3 scale; std_msgs::ColorRGBA color; ros::Duration lifetime;
  std::vector<geometry_msgs::Point> points;
};
struct MarkerArray { std::vector<Marker> markers; };
}
namespace tf {
struct Vector3 { Vector3(double, double, double) {} };
struct Quaternion { void setW(double) {} void setX(double) {} void setY(double) {} void setZ(double) {} };
struct Transform { void setOrigin(const Vector3 &) {} void setRotation(const Quaternion &) {} };
struct StampedTransform { StampedTransform(const Transform &, const ros::Time &, const std::string &, const std::string &) {} };
struct TransformBroadcaster { void sendTransform(const StampedTransform &) {} };
inline geometry_msgs::Quaternion createQuaternionMsgFromRollPitchYaw(double r, double p, double y) {
  const double cr = cos(r / 2), sr = sin(r / 2), cp = cos(p / 2), sp = sin(p / 2), cy = cos(y / 2), sy = sin(y / 2);
  return {sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy};
}
}
namespace pcl {
template <class P> void toROSMsg(const pcl::PointCloud<P> &, sensor_msgs::PointCloud2 &) {}
template <class P> void fromROSMsg(const sensor_msgs::PointCloud2 &m, pcl::PointCloud<P> &c) {
  if constexpr (requires(P p) { p.t; p.intensity; }) {  // the Ouster's points
    c.resize(m.points.size());
    for (size_t i = 0; i < m.points.size(); ++i) {
      const auto &q = m.points[i];
      P p{};
      p.x = q.x, p.y = q.y, p.z = q.z, p.intensity = q.intensity, p.t = q.t;
      c.points[i] = p;
    }
  } else {
    throw std::runtime_error("shim: only Ouster point clouds (lidar_type 2)");
  }
}
namespace io {
template <class C> int savePCDFileBinary(const std::string &, const C &) { throw std::runtime_error("shim: no PCD files (is_save_map: 0)"); }
template <class C> int loadPCDFile(const std::string &, C &) { throw std::runtime_error("shim: no PCD files (previous_map: empty)"); }
}
}
// Upstream calls unistd's sleep(0.001), whose argument is a whole number of seconds: 0, a busy loop in three threads. Here it sleeps as it was meant.
#include <unistd.h>
#include <thread>
inline void shim_sleep(double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); }
#define sleep shim_sleep
