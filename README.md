# Voxel-SLAM on recordings, without ROS
[Voxel-SLAM](https://github.com/hku-mars/Voxel-SLAM) (GPL-2.0, HKU MaRS, commit 70fc8a2) as a baseline for slam-dev. Its sources are unchanged (`third_party/`); `shim/` stands in for ROS, `src/voxelslam_bag.cc`
hands it a ROS 1 bag at real-time pace and writes its poses: `live`, `loops` (before) and `final` (after its global adjustment).

    git clone --recursive https://github.com/waxz/voxelslam-dev voxelslam_ref     # Voxel-SLAM itself is a submodule
    cmake -S . -B build && cmake --build build     # needs ../lio_ref and ../glim_ref, built (PCL, Eigen, Boost, yaml-cpp; GTSAM), and ../slam-dev
    bash run.sh newer_college stairs BAG RIG.json TAG          # settings: config/newer_college.yaml, config/hilti.yaml
    bash all.sh; ~/.venv-vslam/bin/python score.py; ~/.venv-vslam/bin/python window.py       # PLAN.md: the rules, written first

Differences from upstream's program: GTSAM 4.3a0 instead of 4.0.3; `sleep(0.001)` sleeps a millisecond (upstream: 0 s, a busy loop); the clock offset between IMU and lidar is applied;
its `config/ouster.yaml` has section names the program no longer reads, repaired in `config/newer_college.yaml`.

`score.py`, `window.py` and `all.sh` are for our own machine: they need the recordings, slam-dev and a helper (`common.py`) that is not in this repository. RIG.json: `T_imu_lidar` (4 x 4, row by row) and `t_imu_minus_cam`
(seconds), see slam-dev. Only Ouster point clouds are read.

Licence: GPL-2.0, as Voxel-SLAM ([LICENSE](LICENSE)). `src/bag_source.hpp` comes from slam-dev (MIT).
