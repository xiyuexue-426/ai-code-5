#!/usr/bin/env bash
# 用 root 权限补齐本项目（题目4 无人机）需要、但当前缺失的系统依赖：
#   1) Gazebo Harmonic（PX4 SITL 只认 Harmonic 的 gz-transport13）
#   2) gz 的 Python 绑定（gz_image_bridge 依赖 gz.transport13 / gz.msgs10）
#   3) MAVROS（drone_mission 的 offboard 接口）
#   4) PX4 编译工具链
#   5) GeographicLib 数据集（MAVROS 全球坐标用）
#
# 用法：
#   bash setup_env_apt.sh --dry-run   # 只看计划，不动系统
#   sudo bash setup_env_apt.sh        # 真正安装
#
# 注意：装 Harmonic 会移除 Gazebo Classic 11 一系的包（gazebo、gazebo_ros、
# turtlebot3_gazebo 等共 9 个），Fortress 的 `ign gazebo` 不受影响。

set -euo pipefail

DRY=""
if [ "${1:-}" = "--dry-run" ]; then DRY="-s"; fi

if [ "$(id -u)" -ne 0 ] && [ -z "$DRY" ]; then
  echo "请用 sudo 运行：sudo bash $0"
  exit 1
fi

APT="apt-get -y ${DRY} -o DPkg::Lock::Timeout=300 -o Dpkg::Options::=--force-confdef -o Dpkg::Options::=--force-confold"
export DEBIAN_FRONTEND=noninteractive

echo "==> [1/5] 刷新软件源"
$APT update

echo "==> [2/5] 配置 Gazebo 官方源（packages.osrfoundation.org）"
$APT install curl gnupg lsb-release
if [ -z "$DRY" ]; then
  curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
    -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=amd64 signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main" \
    > /etc/apt/sources.list.d/gazebo-stable.list
  $APT update
fi

echo "==> [3/5] 安装 Gazebo Harmonic + Python 绑定"
# gz-harmonic 会拉起 gz-tools2，它与 gazebo11 冲突，因此会移除 Gazebo Classic 一系
$APT install gz-harmonic
$APT install python3-gz-transport13 python3-gz-msgs10

echo "==> [4/5] 安装 MAVROS 与编译工具链"
$APT install ros-humble-mavros ros-humble-mavros-msgs ros-humble-geographic-msgs
$APT install build-essential cmake ninja-build ccache git python3-dev python3-pip \
  python3-venv python3-setuptools libxml2-utils astyle rsync zip

echo "==> [5/5] 安装 GeographicLib 数据集（失败不影响本地 ENU 定位）"
if [ -z "$DRY" ]; then
  bash /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh \
    || echo "  ! 数据集下载失败，可忽略：本项目只用本地 ENU 位置"
fi

if [ -z "$DRY" ]; then
  echo
  echo "==> 验证"
  set +u   # ROS 的 setup.bash 引用了未定义变量
  python3 -c "from gz.transport13 import Node; from gz.msgs10.image_pb2 import Image; print('  gz python 绑定: OK')"
  gz sim --versions | head -2 | sed 's/^/  gz: /'
  . /opt/ros/humble/setup.bash
  ros2 pkg prefix mavros | sed 's/^/  mavros: /'
  set -u
  echo "全部完成。"
else
  echo "(以上为 dry-run，未修改系统)"
fi
