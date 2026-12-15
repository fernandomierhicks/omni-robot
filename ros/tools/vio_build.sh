#!/usr/bin/env bash
# Builds OpenVINS (rpng/open_vins, GPL-3: the VIO back end omni_vio runs as a black box, ros/src/omni_vio/README.md) in
# its own workspace, ~/ov_ws, beside ~/omni_ws: omni.sh's mirror (rsync --delete of ros/src) never touches it, and
# omni.sh sources ~/ov_ws/install when it is there.
#
# WSL has no DNS (no git or pip there): clone on Windows first, then run this in WSL:
#   git clone --depth 1 https://github.com/rpng/open_vins.git C:\Users\ferna\src\open_vins      (Windows)
#   wsl -d Ubuntu-24.04 -- bash "/mnt/c/Dropbox/Personal Projects/Robotics/omni-robot/ros/tools/vio_build.sh"
# Needs (apt, all present in the Jazzy WSL): libceres-dev, libopencv-dev, libboost-*-dev, libeigen3-dev,
# ros-jazzy-cv-bridge, ros-jazzy-image-transport. ov_eval is skipped (omni_vio scores its own runs).
# On a 4 GB Pi: don't (design.md 4.10: VIO runs on the M5 Ultra only).
set -eo pipefail
SRC="${OV_SRC:-/mnt/c/Users/ferna/src/open_vins}"
WS="${OV_WS:-$HOME/ov_ws}"
JOBS="${OV_JOBS:-6}"                     # OpenVINS's templates take ~1.5 GB a compiler: 6 fit WSL's 15 GB
[ -d "$SRC/ov_msckf" ] || { echo "no OpenVINS source at $SRC (clone it on Windows, see the header)"; exit 1; }
mkdir -p "$WS/src"
rsync -a --delete --exclude '.git' --exclude 'ov_eval' --exclude 'ov_data' --exclude 'docs' "$SRC/" "$WS/src/open_vins/"
# Jazzy dropped the .h headers Humble still had (cv_bridge, image_transport, tf2_geometry_msgs ...): any ROS include
# whose .h is gone and .hpp is there is rewritten to the .hpp
for inc in $(grep -rhoE '#include <[a-z0-9_]+/[a-z0-9_]+\.h>' "$WS/src/open_vins/ov_msckf" | sed -E 's/#include <(.*)\.h>/\1/' | sort -u); do
    pkg="${inc%%/*}"
    if [ ! -f "/opt/ros/jazzy/include/$pkg/$inc.h" ] && [ -f "/opt/ros/jazzy/include/$pkg/$inc.hpp" ]; then
        grep -rl "#include <$inc.h>" "$WS/src/open_vins" | xargs -r sed -i "s#<$inc.h>#<$inc.hpp>#"
        echo "header: $inc.h -> .hpp"
    fi
done
source /opt/ros/jazzy/setup.bash
cd "$WS"
export MAKEFLAGS="-j$JOBS"
python3 -m colcon build --packages-select ov_core ov_init ov_msckf --executor sequential \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DENABLE_ROS=ON -DBUILD_TESTING=OFF --event-handlers console_direct+ 2>&1 \
    | grep -E "error|Error|warning: unused|Finished|Summary|Failed|---" | grep -v "Wno-error" | tail -60
ls "$WS/install/ov_msckf/lib/ov_msckf/" && echo "OpenVINS built: $WS/install (omni.sh sources it)"
