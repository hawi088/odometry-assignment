# Odometry assignment: KISS-ICP on Newer College 01_short_experiment

## Setup
- WSL 2, Ubuntu 22.04.5, ROS 2 Humble
- Intel i5-1334U, 8 GB RAM (WSL: 5 GB + 8 GB swap), no NVIDIA GPU
- KISS-ICP commit 1ffa7d7512f10bfc8b1185095011fa31184019e3
- evo 1.38.0

## Data (not included)
Newer College, 2020 OS1-64 set: raw_format/ouster_zip_files and ground_truth.
Convert: python3 scripts/pcd2bag.py ~/ncd_short ouster_scan-0??.zip

## Problems and fixes
1. Build failed: CMake 3.24+ required (had 3.22.1). Installed CMake 3.28.3
   in a separate virtual environment and put it first on PATH.
2. Full rosbags were about 92 GB, so used the raw LiDAR zips and converted them.

## Data preparation result
- Converted bag: 15301 scans, 1530 s, 18.7 GiB, topic /os1_cloud_node/points
- Ground truth: 15301 poses, converted with scripts/gt_to_tum.sh
