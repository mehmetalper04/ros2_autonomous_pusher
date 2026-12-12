#!/usr/bin/env bash
set -euo pipefail

# Target platform: Ubuntu 24.04 LTS + ROS 2 Jazzy + Gazebo Harmonic (VMware SVGA3D uyumlu).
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
  ros-jazzy-ros-base \
  libgl1 \
  libglx-mesa0 \
  libgl1-mesa-dri \
  mesa-utils \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-sim-vendor \
  ros-jazzy-gz-gui-vendor \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-regulated-pure-pursuit-controller \
  ros-jazzy-nav2-collision-monitor \
  ros-jazzy-slam-toolbox \
  ros-jazzy-xacro \
  ros-jazzy-rviz2 \
  ros-jazzy-nav2-rviz-plugins \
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

# Gazebo Sim 8 eklenti yollarını bul ve ~/.bashrc dosyasına ekle
GZ_PLUGINS="$(find /opt/ros/jazzy -name "libSceneBroadcaster.so" 2>/dev/null | head -n 1 | xargs -r dirname)"
GZ_GUI_PLUGINS="$(find /opt/ros/jazzy -name "libMinimalScene.so" 2>/dev/null | head -n 1 | xargs -r dirname)"

if ! grep -Fq 'source /opt/ros/jazzy/setup.bash' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'source /opt/ros/jazzy/setup.bash' >> "${HOME}/.bashrc"
fi

if [[ -n "${GZ_PLUGINS}" ]] && ! grep -Fq "GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_PLUGINS}" "${HOME}/.bashrc" 2>/dev/null; then
  echo "export GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_PLUGINS}:\${GZ_SIM_SYSTEM_PLUGIN_PATH}" >> "${HOME}/.bashrc"
fi

if [[ -n "${GZ_GUI_PLUGINS}" ]] && ! grep -Fq "GZ_GUI_PLUGIN_PATH=${GZ_GUI_PLUGINS}" "${HOME}/.bashrc" 2>/dev/null; then
  echo "export GZ_GUI_PLUGIN_PATH=${GZ_GUI_PLUGINS}:\${GZ_GUI_PLUGIN_PATH}" >> "${HOME}/.bashrc"
fi

# VMware SVGA3D / libGL tampon ve titreşim düzeltmeleri (~/.bashrc)
sed -i '/LIBGL_ALWAYS_SOFTWARE/d' "${HOME}/.bashrc" 2>/dev/null || true
sed -i '/MESA_GL_VERSION_OVERRIDE/d' "${HOME}/.bashrc" 2>/dev/null || true
sed -i '/SVGA_VGPU10/d' "${HOME}/.bashrc" 2>/dev/null || true

if ! grep -Fq 'export LIBGL_ALWAYS_SOFTWARE=0' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'export LIBGL_ALWAYS_SOFTWARE=0' >> "${HOME}/.bashrc"
fi

if ! grep -Fq 'export QT_QPA_PLATFORM=xcb' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'export QT_QPA_PLATFORM=xcb' >> "${HOME}/.bashrc"
fi

if ! grep -Fq 'export QT_XCB_GL_INTEGRATION=xcb_glx' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'export QT_XCB_GL_INTEGRATION=xcb_glx' >> "${HOME}/.bashrc"
fi

if ! grep -Fq 'export vblank_mode=0' "${HOME}/.bashrc" 2>/dev/null; then
  echo 'export vblank_mode=0' >> "${HOME}/.bashrc"
fi

# Orijinal gui.config şablonunu kopyala ve VMware kararlılığı için Ogre1 (<engine>ogre</engine>) ayarla
DEFAULT_GUI_CFG="$(find /opt/ros/jazzy /usr/share -name "gui.config" 2>/dev/null | head -n 1)"
if [[ -n "${DEFAULT_GUI_CFG}" ]]; then
  mkdir -p "${HOME}/.gz/sim/8"
  cp "${DEFAULT_GUI_CFG}" "${HOME}/.gz/sim/8/gui.config"
  sed -i 's/<engine>ogre2<\/engine>/<engine>ogre<\/engine>/g' "${HOME}/.gz/sim/8/gui.config"
fi

echo
echo "Kurulum tamamlandı. Yeni terminal açın veya şu komutu çalıştırın:"
echo "  source ~/.bashrc"
echo "Ardından proje dizininde ./build.sh çalıştırın."