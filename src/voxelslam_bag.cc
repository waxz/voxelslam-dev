// voxelslam_bag BAG[,BAG2] --config C.yaml --rig REC.json --out PREFIX [--speed 1] [--seconds S] [--set a/b=value]...
// Voxel-SLAM on a recording, without ROS: its own threads (odometry + local mapping, loops, global mapping), messages handed over by
// ros::spinOnce(). GPL-2.0. --speed: times real time (its threads run beside each other, so the pace is part of the result); 0: no pacing.
// Writes, as TUM (pose of the camera's IMU at the sweep's end):
//   PREFIX.live.tum   as known at that moment      PREFIX.loops.tum  after the last loop, before the final adjustment
//   PREFIX.final.tum  after its global bundle adjustment ("finish")
#include <chrono>
#include <fstream>
#include <iomanip>
#include "bag_source.hpp"
#define main voxelslam_main
#include "voxelslam.cpp"
#undef main

static Eigen::Matrix4d mat(const YAML::Node &n) {
  Eigen::Matrix4d T;
  for (int i = 0; i < 16; ++i) T(i / 4, i % 4) = n[i].as<double>();
  return T;
}
static sensor_msgs::PointCloud2::Ptr cloud(const std::vector<char> &raw, double t) {
  l3d::bag::Cursor c{(const uint8_t *)raw.data(), (const uint8_t *)raw.data() + raw.size()};
  auto m = std::make_shared<sensor_msgs::PointCloud2>();
  l3d::bag::header_stamp(c), m->header.stamp = ros::Time(t);
  const size_t n = (size_t)c.get<uint32_t>() * c.get<uint32_t>();
  std::map<std::string, std::pair<uint32_t, int>> f;
  for (uint32_t k = c.get<uint32_t>(); k > 0; --k) {
    const std::string name = c.str();
    const uint32_t off = c.get<uint32_t>();
    f[name] = {off, c.get<uint8_t>()}, c.get<uint32_t>();
  }
  c.get<uint8_t>();
  const size_t step = c.get<uint32_t>();
  c.get<uint32_t>();
  const l3d::bag::Cursor d = c.block();
  if (step * n > (size_t)(d.end - d.p) || f["t"].second != 6 || f["x"].second != 7) l3d::bag::fail("not an Ouster cloud");
  m->points.resize(n);
  const uint32_t ox = f["x"].first, oy = f["y"].first, oz = f["z"].first, oi = f["intensity"].first, ot = f["t"].first;
  for (size_t i = 0; i < n; ++i) {
    const uint8_t *p = d.p + i * step;
    auto &q = m->points[i];
    std::memcpy(&q.x, p + ox, 4), std::memcpy(&q.y, p + oy, 4), std::memcpy(&q.z, p + oz, 4), std::memcpy(&q.intensity, p + oi, 4), std::memcpy(&q.t, p + ot, 4), q.ring = 0;
  }
  return m;
}
static void line(std::ostream &o, const IMUST &x) {
  const Eigen::Quaterniond q(x.R);
  o << std::fixed << std::setprecision(6) << x.t << std::setprecision(9) << ' ' << x.p.transpose() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
}

int main(int argc, char **argv) {
  std::string bags, config, rig, out;
  double seconds = 1e18, speed = 1;
  std::vector<std::string> set;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto v = [&] { return i + 1 < argc ? std::string(argv[++i]) : throw std::runtime_error(a + " needs a value"); };
    if (a == "--config") config = v();
    else if (a == "--rig") rig = v();
    else if (a == "--out") out = v();
    else if (a == "--speed") speed = std::stod(v());
    else if (a == "--seconds") seconds = std::stod(v());
    else if (a == "--set") set.push_back(v());
    else bags = a;
  }
  if (bags.empty() || config.empty() || rig.empty() || out.empty()) return std::fprintf(stderr, "usage: see the first lines of src/voxelslam_bag.cc\n"), 2;
  YAML::Node &P = shim::params();
  P = YAML::LoadFile(config);
  for (const std::string &s : set) {
    const size_t b = s.find('/'), e = s.find('=');
    P[s.substr(0, b)][s.substr(b + 1, e - b - 1)] = YAML::Load(s.substr(e + 1));
  }
  const YAML::Node R = YAML::LoadFile(rig);  // JSON is YAML
  const Eigen::Matrix4d Til = mat(R["T_imu_lidar"]);
  YAML::Node tran, rota;
  for (int i = 0; i < 3; ++i) {
    tran.push_back(Til(i, 3));
    for (int j = 0; j < 3; ++j) rota.push_back(Til(i, j));
  }
  P["General"]["extrinsic_tran"] = tran, P["General"]["extrinsic_rota"] = rota;
  P["General"]["imu_topic"] = "/alphasense_driver_ros/imu";
  const double clock = R["t_imu_minus_cam"].as<double>();  // the lidar and the cameras share a clock

  ros::NodeHandle n;
  pub_prev_path = n.advertise<sensor_msgs::PointCloud2>("/map_true", 100);  // the others have no name: nobody listens
  VOXEL_SLAM vs(n);
  mp = new int[vs.win_size];
  for (int i = 0; i < vs.win_size; ++i) mp[i] = i;

  rec::BagTopics topics;
  topics.cam[0] = topics.cam[1] = "";
  rec::BagSource bag(bags, topics);
  std::multimap<double, rec::RawRecord> wait;
  bool ended = false;
  int idle = 0, sweeps = 0, resets = 0;
  double t0 = -1, t_out = -1, at_done = -1, worst = 0, busy = 0, late = 0;
  std::ofstream live(out + ".live.tum"), info(out + ".info");
  const auto begin = std::chrono::steady_clock::now();
  auto now = [&] { return std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count(); };
  std::atomic<int> finals{0};
  std::string sessions;
  // Its own poses, read where the program announces its path. After "finish": first an empty path (the state before the adjustment), then the result.
  shim::published() = [&](const std::string &topic) {
    if (topic != "/map_true" || !vs.is_finish) return;
    std::ofstream f(out + (finals++ == 0 ? ".loops.tum" : ".final.tum"));
    sessions.clear();
    for (size_t s = 0; s < vs.multimap_scanPoses.size(); ++s) {
      sessions += (s ? ", " : "") + std::to_string(vs.multimap_scanPoses[s]->size());
      for (const ScanPose *b : *vs.multimap_scanPoses[s]) line(f, b->x);
    }
  };
  double t_in = -1;  // when the sweep at work was handed over
  shim::feed() = [&]() -> bool {
    if (!vs.surf_map.empty() && vs.x_curr.t > t_out + 1e-6) {
      const double ms = 1e3 * (now() - t_in);
      t_out = vs.x_curr.t, line(live, vs.x_curr), busy += ms, worst = std::max(worst, ms), ++sweeps;
      info << std::fixed << std::setprecision(6) << t_out << ' ' << ms << ' ' << pcl_buf.size() << ' ' << vs.multimap_scanPoses.size() << ' ' << get_memory() << '\n';
    }
    t_in = now();
    late = std::max(late, (double)pcl_buf.size());
    if (!ended && (wait.empty() || wait.rbegin()->first < wait.begin()->first + 0.5)) {
      rec::RawRecord r;
      while (wait.empty() || wait.rbegin()->first < wait.begin()->first + 0.5) {
        if (!bag.next(r) || (t0 > 0 && r.t > t0 + seconds)) { ended = true; break; }
        if (t0 < 0) t0 = r.t;
        if (r.kind == 1) continue;
        const double at = r.t + (r.kind == 3 ? 0.1 : 0);  // a sweep has arrived when it is complete
        wait.emplace(at, std::move(r));
      }
    }
    // all that has arrived by now; without pacing: one sweep at a time
    bool any = false;
    while (!wait.empty() && (speed > 0 ? (wait.begin()->first - t0) / speed <= now() : pcl_buf.size() < 2)) {
      rec::RawRecord r = std::move(wait.begin()->second);
      wait.erase(wait.begin()), any = true;
      if (r.kind == 2) {
        auto m = std::make_shared<sensor_msgs::Imu>();
        double q[6];
        std::memcpy(q, r.data.data(), 48);
        m->header.stamp = ros::Time(r.t - clock), m->angular_velocity = {q[0], q[1], q[2]}, m->linear_acceleration = {q[3], q[4], q[5]};
        shim::deliver<sensor_msgs::Imu>(m);
      } else {
        shim::deliver<sensor_msgs::PointCloud2>(cloud(r.data, r.t));
      }
    }
    if (ended && wait.empty() && !any && ++idle > 2000 && vs.buf_lba2loop.empty()) {  // the loop thread has caught up too (about 2 s)
      if (at_done < 0) at_done = now();
      P["finish"] = true;
    }
    return true;
  };
  std::thread loops(&VOXEL_SLAM::thd_loop_closure, &vs, std::ref(n)), gba(&VOXEL_SLAM::thd_globalmapping, &vs, std::ref(n));
  gba.detach();  // it has no end of its own (upstream waits for Ctrl-C)
  vs.thd_odometry_localmapping(n);
  loops.join();
  live.close(), info.close();
  std::fprintf(stderr, "{\"sweeps\": %d, \"ms_mean\": %.2f, \"ms_max\": %.1f, \"waiting_max\": %.0f, \"maps\": [%s], \"finish_s\": %.1f, \"wall_s\": %.1f, \"memory_gb\": %.2f}\n", sweeps, busy / std::max(1, sweeps), worst, late, sessions.c_str(), now() - at_done, now(), get_memory());
  std::fflush(nullptr);
  std::_Exit(0);
}
