#!/usr/bin/env bash
# Run from the Fri2 root in a Linux Python 3.12 environment with Torch installed.
set -euo pipefail
root="$PWD/local"
mkdir -p "$root"
if [[ ! -d "$root/GraspGenX" ]]; then
  git clone https://github.com/NVlabs/GraspGenX.git "$root/GraspGenX"
fi
git -C "$root/GraspGenX" checkout --detach 16349a5c5d5cea1da6c3b0541d60c8312f0b0db6
python -m pip install -r train/gazebo/requirements.txt trimesh==4.5.3 omegaconf==2.4.0 \
    diffusers==0.43.0 addict==2.4.0 tqdm==4.70.1 PyYAML==6.0.3 Pillow==13.0.0
model=https://huggingface.co/adithyamurali/GraspGenXModel/resolve/7c834043c11a11417e31d6d5ea9355801e40a2c1
for path in gen/config.yaml gen/epoch_736.pth dis/config.yaml dis/epoch_1056.pth; do
  dest="$root/weights/release/$path"
  if [[ ! -f "$dest" ]]; then
    curl --create-dirs --retry 3 -fsSL "$model/release/$path" -o "$dest.part"
    mv "$dest.part" "$dest"
  fi
done
# The loader verifies SHA-256 before loading either network.
