#!/bin/bash
# Set up the Charpi gestelt workspace on a new Ubuntu 20.04 workstation.
#
#   ./setup_charpi.sh [--ws DIR] [--bashrc]
#
#   --ws DIR   Workspace to create (default ~/gestelt_charpi_ws). Ignored when the
#              script is run from inside an existing <ws>/src/gestelt clone.
#   --bashrc   Also source the Charpi SITL environment from ~/.bashrc.
#
# Installs ROS Noetic and all dependencies, clones gestelt (GitHub + Git LFS) and
# PX4 (Bitbucket), then builds both. Run as your normal user; it calls sudo itself.
# Safe to re-run: existing clones are kept as they are, and builds are incremental.
#
# Needs an SSH key registered with a Bitbucket account that can read
# nusuav/px4-autopilot-warp.

set -eo pipefail

GESTELT_URL="https://github.com/Temasek-Dynamics/gestelt.git"
GESTELT_BRANCH="gestelt_charpi_warp"
PX4_URL="${PX4_URL:-git@ssh.bitbucket.org:nusuav/px4-autopilot-warp.git}"
PX4_BRANCH="charpi_v1.15.4"    # keep PX4_URL/PX4_BRANCH in step with charpi_sitl.repos
PX4_TAG="v1.15.4"              # the PX4 build derives its version from this tag

step() { echo -e "\n\033[1;34m==> $*\033[0m"; }
warn() { echo -e "\033[1;33mWARNING: $*\033[0m" >&2; }
die()  { echo -e "\033[1;31mERROR: $*\033[0m" >&2; exit 1; }
apt_install() { sudo DEBIAN_FRONTEND=noninteractive apt-get install -y "$@"; }

# Everything is in main() so that bash reads the whole file before running any of it.
main() {

# ---------------------------------------------------------------- arguments
local ws="$HOME/gestelt_charpi_ws" add_bashrc=false
while [ $# -gt 0 ]; do
    case "$1" in
        --ws)     [ -n "$2" ] || die "--ws needs a directory"
                  ws="$(realpath -m "$2")"; shift 2 ;;
        --bashrc) add_bashrc=true; shift ;;
        -h|--help) sed -n '2,15s/^# \{0,1\}//p' "${BASH_SOURCE[0]}"; exit 0 ;;
        *)        die "Unknown option: $1 (see --help)" ;;
    esac
done

# ---------------------------------------------------------------- preflight
[ "$(. /etc/os-release && echo "$VERSION_ID")" = "20.04" ] || die "This script needs Ubuntu 20.04."
[ "$(id -u)" -ne 0 ] || die "Run as your normal user, not with sudo."

# Running from a clone at <ws>/src/gestelt? Then set up that workspace.
local here; here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [ -d "$here/gestelt_bringup" ]; then
    case "$here" in
        */src/gestelt) ws="${here%/src/gestelt}" ;;
        *) die "The gestelt clone must be at <workspace>/src/gestelt, but is at $here" ;;
    esac
fi
case "$ws" in *[[:space:]]*) die "The workspace path can't contain spaces: $ws" ;; esac
local gestelt="$ws/src/gestelt" px4="$ws/PX4-Autopilot"

# Build with the system Python and toolchain: conda, virtualenvs and other sourced
# ROS workspaces all break the PX4 or catkin builds.
export PATH="$HOME/.local/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
unset VIRTUAL_ENV CONDA_PREFIX PYTHONPATH PYTHONHOME LD_LIBRARY_PATH CMAKE_PREFIX_PATH ROS_PACKAGE_PATH

echo "Workspace: $ws"
sudo -v

# ---------------------------------------------------------------- sources
step "Installing git and Git LFS"
sudo apt-get update
apt_install git git-lfs openssh-client curl ca-certificates software-properties-common lsb-release
git lfs install --skip-repo

if [ ! -e "$px4/.git" ]; then
    step "Checking access to PX4 on Bitbucket"
    git ls-remote --exit-code --heads "$PX4_URL" "$PX4_BRANCH" || die "Can't read $PX4_URL
  1. Create a key if you have none:   ssh-keygen -t ed25519
  2. Add ~/.ssh/id_ed25519.pub at     https://bitbucket.org/account/settings/ssh-keys/
  3. Check it:                        ssh -T git@ssh.bitbucket.org
  4. Your account also needs read access to nusuav/px4-autopilot-warp.
Then re-run this script."
fi

step "Cloning gestelt"
mkdir -p "$ws/src"
[ -e "$gestelt/.git" ] || git clone -b "$GESTELT_BRANCH" "$GESTELT_URL" "$gestelt"
[ "$(git -C "$gestelt" branch --show-current)" = "$GESTELT_BRANCH" ] \
    || warn "$gestelt is not on branch $GESTELT_BRANCH; leaving it alone."
git -C "$gestelt" lfs pull
# If LFS didn't fetch the mesh, the file is a ~130-byte text pointer.
local mesh="$gestelt/gestelt_bringup/simulation/models/raynor/meshes/charpi_banana.STL"
[ "$(stat -c %s "$mesh")" -gt 1000000 ] || die "Git LFS did not download $mesh"

step "Cloning PX4 and its submodules"
[ -e "$px4/.git" ] || git clone -b "$PX4_BRANCH" "$PX4_URL" "$px4"
if [ "$(git -C "$px4" branch --show-current)" = "$PX4_BRANCH" ]; then
    git -C "$px4" submodule sync --recursive --quiet
    git -C "$px4" submodule update --init --recursive --jobs 8
else
    warn "$px4 is not on branch $PX4_BRANCH; leaving it and its submodules alone."
fi
git -C "$px4" describe --tags --match "$PX4_TAG" >/dev/null 2>&1 \
    || git -C "$px4" fetch origin tag "$PX4_TAG"

# ---------------------------------------------------------------- dependencies
step "Installing ROS Noetic and system dependencies"
sudo add-apt-repository -y universe
if ! grep -rqsE '^(deb|URIs).*ros\.org/(ros/ubuntu|noetic)' /etc/apt/sources.list /etc/apt/sources.list.d; then
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc \
        | sudo tee /usr/share/keyrings/ros-archive-keyring.asc >/dev/null
    echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.asc] http://packages.ros.org/ros/ubuntu focal main" \
        | sudo tee /etc/apt/sources.list.d/ros-noetic.list >/dev/null
fi
sudo apt-get update
apt_install ros-noetic-desktop-full \
    build-essential tmux xmlstarlet wget gnupg python3-pip \
    python3-catkin-tools python3-vcstool \
    libgoogle-glog-dev libeigen3-dev autoconf automake libtool \
    ros-noetic-mavlink ros-noetic-mavros ros-noetic-mavros-msgs ros-noetic-mavros-extras \
    ros-noetic-gazebo-ros ros-noetic-gazebo-plugins \
    ros-noetic-tf2-geometry-msgs ros-noetic-pcl-ros ros-noetic-cv-bridge

# MAVROS exits at startup without these datasets
[ -e /usr/share/GeographicLib/geoids/egm96-5.pgm ] \
    || sudo /opt/ros/noetic/lib/mavros/install_geographiclib_datasets.sh

step "Installing PX4 build dependencies"
python3 -m pip install --user --upgrade "pip<25"    # 20.04's pip is too old for some wheels
# Run PX4's installer from a copy, so the PX4 checkout stays clean: newer pip rejects
# the "matplotlib>=3.0.*" specifier in its requirements.txt.
local px4_setup; px4_setup="$(mktemp -d)"
cp "$px4"/Tools/setup/{ubuntu.sh,requirements.txt} "$px4_setup/"
sed -i 's/^matplotlib>=3\.0\.\*$/matplotlib>=3.0/' "$px4_setup/requirements.txt"
bash "$px4_setup/ubuntu.sh" --no-nuttx
rm -rf "$px4_setup"

step "Cloning third-party ROS packages"
(cd "$gestelt" && vcs import --recursive --skip-existing < thirdparty.repos)

# ---------------------------------------------------------------- builds
step "Building PX4 SITL with Gazebo Classic"
(cd "$px4" && DONT_RUN=1 make px4_sitl gazebo-classic)

step "Building the catkin workspace"
(
    source /opt/ros/noetic/setup.bash
    cd "$ws"
    [ -d .catkin_tools ] || catkin init
    catkin config --extend /opt/ros/noetic
    catkin build --no-status
)

# ---------------------------------------------------------------- verify
step "Verifying"
local env_script="$gestelt/gestelt_bringup/scripts/charpi_sitl_env.sh"
local build="$px4/build/px4_sitl_default" f
for f in "$build/bin/px4" "$build/build_gazebo-classic/libgazebo_mavlink_interface.so" "$ws/devel/setup.bash"; do
    [ -e "$f" ] || die "Build finished but $f is missing"
done
(
    source "$env_script" "$px4"
    for f in px4 mavros gestelt_bringup trajectory_server; do
        rospack find "$f" || die "ROS can't find package $f"
    done
    roslaunch --files gestelt_bringup sitl_drone.launch >/dev/null
) || die "The workspace is built, but its environment doesn't resolve (see above)."

if $add_bashrc && ! grep -qsF "source $env_script" ~/.bashrc; then
    echo "source $env_script" >> ~/.bashrc
fi

step "Done. To fly the Charpi drone in simulation:"
echo "  source $env_script"
echo "  roslaunch gestelt_bringup sitl_drone.launch"
}

main "$@"
