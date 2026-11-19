# Charpi drone: PX4 SITL setup on a new workstation

This sets up a workspace that runs

```bash
roslaunch gestelt_bringup sitl_drone.launch
```

That command starts Gazebo Classic, spawns the Charpi drone (`gestelt_bringup/simulation/models/raynor/charpi.sdf`), and runs PX4 SITL plus MAVROS.

| Component | Source | Branch |
|---|---|---|
| gestelt (launch files, Charpi model) | `https://github.com/Temasek-Dynamics/gestelt.git` | `gestelt_charpi_warp` |
| PX4-Autopilot (modified v1.15.4) | `git@ssh.bitbucket.org:nusuav/px4-autopilot-warp.git` | `charpi_v1.15.4` |
| mav_trajectory_generation + deps | upstream GitHub, via `thirdparty.repos` | `master` |

The PX4 branch is upstream `v1.15.4` plus one commit:
- **Commander:** publishes `vehicle_control_mode` immediately when the offboard control level changes.
- **MAVLink default stream rates:** `LOCAL_POSITION_NED`, `ODOMETRY`, `ATTITUDE_QUATERNION` and `ATTITUDE_TARGET` run at 100 Hz. `HIGHRES_IMU` and `ATTITUDE` run at 10 Hz.

## 0. Prerequisites

- Ubuntu 20.04 with ROS Noetic (`sudo apt install ros-noetic-desktop-full`). This includes Gazebo 11.
- An SSH key added to a Bitbucket account that can read `nusuav/px4-autopilot-warp`. Check it with `ssh -T git@ssh.bitbucket.org`.
- Run every step with conda **deactivated** (`conda deactivate`). The PX4 and catkin builds must use the system Python.

## 1. System dependencies

```bash
sudo apt update
sudo apt install -y git git-lfs build-essential tmux xmlstarlet \
    python3-catkin-tools python3-vcstool python3-rosdep \
    libgoogle-glog-dev autoconf automake libtool \
    ros-noetic-mavlink ros-noetic-mavros ros-noetic-mavros-msgs ros-noetic-mavros-extras \
    ros-noetic-gazebo-ros ros-noetic-gazebo-plugins

# GeographicLib datasets that MAVROS needs
sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh

git lfs install   # the Charpi mesh (charpi_banana.STL, about 108 MB) is stored in Git LFS
```

## 2. Create the workspace and clone gestelt

```bash
mkdir -p ~/gestelt_charpi_ws/src
cd ~/gestelt_charpi_ws/src
git clone -b gestelt_charpi_warp https://github.com/Temasek-Dynamics/gestelt.git
cd gestelt
git lfs pull

# Should be about 108 MB. A file of about 130 bytes is an LFS pointer, which means `git lfs pull` did not run.
ls -lh gestelt_bringup/simulation/models/raynor/meshes/charpi_banana.STL
```

## 3. Clone PX4 (with submodules) and the third-party ROS packages

```bash
cd ~/gestelt_charpi_ws/src/gestelt

# PX4 -> ~/gestelt_charpi_ws/PX4-Autopilot (branch charpi_v1.15.4)
vcs import --recursive < charpi_sitl.repos

# Make sure every PX4 submodule is present at its pinned commit
cd ~/gestelt_charpi_ws/PX4-Autopilot
git submodule sync --recursive
git submodule update --init --recursive
git describe --tags       # should print v1.15.4-1-g... (the build needs this tag)

# mav_trajectory_generation, catkin_simple, eigen_catkin, eigen_checks, glog_catkin, mav_comm, nlopt
# -> ~/gestelt_charpi_ws/src/mav_trajectory_generation/
cd ~/gestelt_charpi_ws/src/gestelt
vcs import --recursive < thirdparty.repos
```

If `git describe` fails with "No names found", fetch the tag with `git fetch --tags`.

## 4. Build PX4 SITL with Gazebo Classic

```bash
cd ~/gestelt_charpi_ws/PX4-Autopilot
bash ./Tools/setup/ubuntu.sh --no-nuttx    # once per machine; log out and back in afterwards
DONT_RUN=1 make px4_sitl gazebo-classic
```

The result is `build/px4_sitl_default/bin/px4` and the Gazebo plugins in `build/px4_sitl_default/build_gazebo-classic/`.

To rebuild from scratch: `make distclean`, then run the `make` command again.

## 5. Build the catkin workspace

```bash
cd ~/gestelt_charpi_ws
source /opt/ros/noetic/setup.bash
sudo rosdep init 2>/dev/null; rosdep update
rosdep install --from-paths src --ignore-src -r -y
catkin config --extend /opt/ros/noetic
catkin build
```

## 6. Run

Run this in every new terminal, or add it to `~/.bashrc`:

```bash
source ~/gestelt_charpi_ws/src/gestelt/gestelt_bringup/scripts/charpi_sitl_env.sh
```

The script sources ROS, Gazebo and `devel/setup.bash`, then sets these paths:
- `GAZEBO_PLUGIN_PATH` and `LD_LIBRARY_PATH`: the PX4 Gazebo plugins.
- `GAZEBO_MODEL_PATH`: the gestelt models (`raynor`, which contains `charpi.sdf`) and the PX4 models (`gps`, `realsense_camera`).
- `ROS_PACKAGE_PATH`: PX4, so `$(find px4)` resolves.

If PX4 is not at `~/gestelt_charpi_ws/PX4-Autopilot`, pass its path as the first argument.

```bash
roslaunch gestelt_bringup sitl_drone.launch
```

The drone runs in namespace `drone0`, with MAVROS on `/drone0/mavros/...`.

## Troubleshooting

| Symptom | Fix |
|---|---|
| Drone body invisible, or Gazebo logs `Unable to find uri[model://raynor/meshes/charpi_banana.STL]` | Source `charpi_sitl_env.sh`. Then check that the STL is about 108 MB; if it isn't, run `git lfs pull` in `src/gestelt`. |
| `Resource not found: px4` | You did not source `charpi_sitl_env.sh`, or the PX4 path is wrong. |
| `libgazebo_mavlink_interface.so: cannot open shared object` | PX4 is not built yet. Run step 4. |
| PX4 waits forever for the simulator on TCP 4560 | Check the earlier Gazebo output for plugin load errors, which are usually the same plugin-path problem. |
| catkin reports duplicate package `catkin_simple` | Only `src/mav_trajectory_generation/catkin_simple` should exist. This branch removed the copy in `gestelt/third_party`. |
| PX4 build fails with Python module errors | Deactivate conda and rerun `Tools/setup/ubuntu.sh`. |
