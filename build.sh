#!/usr/bin/env bash
# Rebuild lidar_sim from this directory.
#
#   ./build.sh
#       Standalone viewer, no ROS. Then, still in this directory:
#         ./build/lidar_sim_viewer
#
#   ./build.sh -i
#       Same build, then install the viewer for this user:
#         ~/.local/bin/lidar_sim_viewer
#         ~/.local/share/applications/lidar_sim.desktop
#       The desktop entry uses share/lidar_sim.png and starts in this directory,
#       so it opens this checkout's config/params.yaml.
#
#   ./build.sh ros
#       ROS Noetic package (nodes, and the viewer when Qt is installed).
#       Run from a sourced catkin workspace.
#
# Viewer packages on Ubuntu 22.04 / 24.04:
#   sudo apt install build-essential cmake pkg-config libeigen3-dev \
#     libyaml-cpp-dev qt6-base-dev libgl1-mesa-dev

set -euo pipefail
cd "$(dirname "$0")"

usage() {
  echo "Usage: ./build.sh [-i] [ros]" >&2
  echo "  ./build.sh       build the standalone viewer" >&2
  echo "  ./build.sh -i    build it and install it for this user" >&2
  echo "  ./build.sh ros   catkin build from a sourced workspace" >&2
}

install_viewer() {
  local bin_dir="${HOME}/.local/bin"
  local apps_dir="${HOME}/.local/share/applications"
  local icon_dir="${HOME}/.local/share/icons"
  local built="${PWD}/build/lidar_sim_viewer"
  local installed="${bin_dir}/lidar_sim_viewer"
  local icon_src="${PWD}/share/lidar_sim.png"
  local icon_dst="${icon_dir}/lidar_sim.png"
  local desktop="${apps_dir}/lidar_sim.desktop"

  if [[ ! -x "${built}" ]]; then
    echo "No viewer at ${built}" >&2
    exit 1
  fi
  if [[ ! -f "${icon_src}" ]]; then
    echo "No icon at ${icon_src}" >&2
    exit 1
  fi

  mkdir -p "${bin_dir}" "${apps_dir}" "${icon_dir}"
  install -m 755 "${built}" "${installed}"
  install -m 644 "${icon_src}" "${icon_dst}"
  cat > "${desktop}" <<EOF
[Desktop Entry]
Type=Application
Version=1.0
Name=LiDAR Simulator
GenericName=LiDAR simulator
Comment=Simulate a spinning LiDAR against a YAML world or a PLY mesh
Exec=${installed}
Path=${PWD}
Icon=${icon_dst}
Terminal=false
Categories=Science;
StartupNotify=true
StartupWMClass=lidar_sim_viewer
EOF
  chmod 644 "${desktop}"
  if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "${apps_dir}" >/dev/null 2>&1 || true
  fi

  echo
  echo "Installed ${installed}"
  echo "Desktop entry ${desktop}"
  echo "Icon ${icon_dst}"
}

install_flag=0
ros_flag=0
for arg in "$@"; do
  case "${arg}" in
    -i) install_flag=1 ;;
    ros) ros_flag=1 ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown option: ${arg}" >&2
      usage
      exit 2
      ;;
  esac
done

if [[ "${ros_flag}" -eq 1 && "${install_flag}" -eq 1 ]]; then
  echo "-i installs the standalone viewer. It does not apply to ./build.sh ros" >&2
  exit 2
fi

if [[ "${ros_flag}" -eq 1 ]]; then
  echo "Building the ROS package with catkin..."
  catkin build lidar_sim --cmake-args -DCMAKE_BUILD_TYPE=Release
  exit 0
fi

echo "Building the standalone viewer..."
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DLIDAR_SIM_WITH_ROS=OFF
cmake --build build -j"$(nproc)"

echo
echo "Built ./build/lidar_sim_viewer"
echo "Run it from this directory so it opens config/params.yaml:"
echo "  ./build/lidar_sim_viewer"

if [[ "${install_flag}" -eq 1 ]]; then
  install_viewer
fi
