#!/usr/bin/env bash
set -euo pipefail

export DEBIAN_FRONTEND=noninteractive
apt-get install -y --no-install-recommends gnupg software-properties-common
add-apt-repository -y universe

# The shared Jazzy job starts from Ubuntu 24.04 without the CUDA repository.
keyring=$(mktemp)
trap 'rm -f "$keyring"' EXIT
curl -fsSL --retry 3 https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb \
  -o "$keyring"
echo "d2a6b11c096396d868758b86dab1823b25e14d70333f1dfa74da5ddaf6a06dba  $keyring" | sha256sum --check
dpkg -i "$keyring"

curl -fsSL --retry 3 https://isaac.download.nvidia.com/isaac-ros/repos.key | \
  gpg --dearmor --yes -o /usr/share/keyrings/nvidia-isaac-ros.gpg
echo "deb [signed-by=/usr/share/keyrings/nvidia-isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-4.6 noble main" \
  > /etc/apt/sources.list.d/nvidia-isaac-ros.list

mkdir -p /etc/apt/keyrings
curl -fsSL --retry 3 https://repo.download.nvidia.com/jetson/jetson-ota-public.asc | \
  gpg --dearmor --yes -o /etc/apt/keyrings/nvidia-jetson.gpg
echo "deb [signed-by=/etc/apt/keyrings/nvidia-jetson.gpg] https://repo.download.nvidia.com/jetson/x86_64/noble r39.2 main" \
  > /etc/apt/sources.list.d/nvidia-jetson-apt-source.list

apt-get update
apt-get -o Dpkg::Options::="--force-confold" install -y --no-install-recommends \
  cuda-toolkit-13-2 \
  ros-jazzy-isaac-ros-cumotion-moveit \
  ros-jazzy-isaac-ros-cumotion-object-attachment \
  ros-jazzy-isaac-ros-cumotion-robot-segmenter \
  ros-jazzy-nvblox-ros

echo /usr/local/cuda-13.2/bin >> "$GITHUB_PATH"
