#!/usr/bin/env bash
set -euo pipefail

# Target platform: Ubuntu 24.04 LTS + ROS 2 Jazzy + Gazebo Harmonic.
if [[ ! -r /etc/os-release ]]; then
  echo "HATA: /etc/os-release okunamıyor." >&2; exit 1
fi
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "24.04" ]]; then
  echo "Bu proje kurulum betiği Ubuntu 24.04 için hazırlanmıştır. Algılanan sistem: ${PRETTY_NAME:-bilinmiyor}" >&2
  echo "Devam etmek için Ubuntu 24.04 LTS kullanın; farklı sürümde paket eşleşmeleri garanti edilmez." >&2
  exit 2
fi

sudo apt-get update
sudo apt-get install -y software-properties-common curl locales gnupg lsb-release
sudo add-apt-repository -y universe
sudo locale-gen en_US en_US.UTF-8 || true

# ROS'un resmî ros-apt-source paketini kur.
sudo apt-get update
sudo apt-get install -y curl
ROS_APT_SOURCE_VERSION="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | head -n1 | cut -d '"' -f4)"
if [[ -z "${ROS_APT_SOURCE_VERSION}" ]]; then
  echo "ROS apt kaynağı sürümü GitHub API'den alınamadı." >&2; exit 3
fi
CODENAME="${UBUNTU_CODENAME:-${VERSION_CODENAME}}"
ARCH="$(dpkg --print-architecture)"
DEB="/tmp/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
curl -fL -o "${DEB}" "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
sudo dpkg -i "${DEB}"

sudo apt-get update
sudo apt-get install -y \
  ros-jazzy-desktop \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-collision-monitor \
  ros-jazzy-slam-toolbox \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-cv-bridge \
  ros-jazzy-teleop-twist-keyboard \
  python3-opencv \
  python3-colcon-common-extensions \
  python3-rosdep \
  ros-dev-tools \
  git

if ! dpkg -s ros-jazzy-ros-gz-sim >/dev/null 2>&1; then
  echo "UYARI: ros-jazzy-ros-gz meta paketi ros_gz_sim'i getirmedi; paket kaynağını kontrol edin." >&2
fi

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  sudo rosdep init
fi
rosdep update

if ! grep -Fq 'source /opt/ros/jazzy/setup.bash' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'source /opt/ros/jazzy/setup.bash' >> "${HOME}/.bashrc"
fi

echo
echo "Kurulum tamamlandı. Yeni terminal açın veya şu komutu çalıştırın:"
echo "  source /opt/ros/jazzy/setup.bash"
echo "Ardından proje dizininde ./build.sh çalıştırın."
