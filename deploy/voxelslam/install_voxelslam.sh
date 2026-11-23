#!/usr/bin/env bash
# Build Voxel-SLAM (hku-mars, GPL-2.0) for offline 3D maps, entirely in user space.
# Runs on the machine that holds the raw LiDAR BAGs (the mini PC in mini PC mapping mode).
#   install_voxelslam.sh [GTSAM_DEB]
# - Source is fetched at a pinned commit, not vendored. Changes: the Livox message package name
#   (livox_ros_driver -> livox_ros_driver2, the driver this robot runs) and a larger LiDAR queue
#   so an offline replay never drops scans.
# - GTSAM: uses /opt/ros/noetic if ros-noetic-gtsam is installed, otherwise extracts the given
#   ros-noetic-gtsam .deb into the prefix (no sudo; its runtime libraries are standard Ubuntu ones).
# Result: ${VOXELSLAM_HOME:-~/.local/share/tron1-voxelslam}/ws/devel/lib/voxel_slam/voxelslam
set -Eeuo pipefail
COMMIT=70fc8a28d63823d5989ff184daeea0787b672398
home="${VOXELSLAM_HOME:-${HOME}/.local/share/tron1-voxelslam}"
ws="${home}/ws"
mkdir -p "${ws}/src"
gtsam_dir=""
if [[ -f /opt/ros/noetic/lib/cmake/GTSAM/GTSAMConfig.cmake ]]; then
    gtsam_dir=/opt/ros/noetic/lib/cmake/GTSAM
elif [[ -n "${1:-}" ]]; then
    rm -rf "${home}/gtsam"; mkdir -p "${home}/gtsam"
    dpkg -x "$1" "${home}/gtsam"
    gtsam_dir="${home}/gtsam/opt/ros/noetic/lib/cmake/GTSAM"
elif [[ -f "${home}/gtsam/opt/ros/noetic/lib/cmake/GTSAM/GTSAMConfig.cmake" ]]; then
    gtsam_dir="${home}/gtsam/opt/ros/noetic/lib/cmake/GTSAM"
else
    echo 'GTSAM not found: install ros-noetic-gtsam or pass its .deb (apt download ros-noetic-gtsam).' >&2; exit 1
fi
src="${ws}/src/Voxel-SLAM"
if [[ ! -d "${src}/.git" ]]; then
    git clone -q https://github.com/hku-mars/Voxel-SLAM.git "${src}"
fi
git -C "${src}" fetch -q --depth 1 origin "${COMMIT}" 2>/dev/null || true
git -C "${src}" checkout -q -f "${COMMIT}"
touch "${src}/VoxelSLAMPointCloud2/CATKIN_IGNORE"   # RViz plugin, not needed offline
grep -rl 'livox_ros_driver\b' "${src}/VoxelSLAM" | xargs -r sed -i 's/livox_ros_driver\b/livox_ros_driver2/g'
# Offline replay: keep every scan queued instead of dropping when processing runs behind the BAG.
sed -i 's/(lid_topic, 1000, pcl_handler)/(lid_topic, 100000, pcl_handler)/' "${src}/VoxelSLAM/src/voxelslam.cpp"
set +u
source /opt/ros/noetic/setup.bash
source "${HOME}/catkin_ws/devel/setup.bash"   # livox_ros_driver2 messages
set -u
cd "${ws}"
catkin_make -DCMAKE_BUILD_TYPE=Release -DGTSAM_DIR="${gtsam_dir}" -j"$(nproc)" >"${home}/build.log" 2>&1 \
    || { tail -30 "${home}/build.log" >&2; exit 1; }
printf 'GTSAM_LIB=%s\n' "$(dirname "$(dirname "$(dirname "${gtsam_dir}")")")/lib/x86_64-linux-gnu" >"${home}/env"
echo "voxel_slam built: ${ws}/devel/lib/voxel_slam/voxelslam"
