# LiDAR Odometry with KISS-ICP on Newer College `01_short_experiment`

This project runs [KISS-ICP](https://github.com/PRBonn/kiss-icp) on the Newer College `01_short_experiment` sequence (Ouster OS1-64, 2020 set) and evaluates the estimated trajectory against ground truth. It compares two ways of running it: the Python pipeline and the ROS 2 node.

## Results

| Metric | Python pipeline | ROS 2 node |
|---|---|---|
| Poses evaluated | 15301 | 15201 |
| APE translation RMSE (m) | 0.744 | 0.751 |
| APE translation mean (m) | 0.651 | 0.646 |
| APE translation max (m) | 2.030 | 5.575 |
| RPE translation RMSE, per 100 m (m) | 0.947 | 1.033 |
| KITTI translation error (%) | 0.636 | 0.650 |
| KITTI rotation error (deg per 100 m) | 0.68 | 0.70 |

APE and RPE are computed with evo using SE(3) Umeyama alignment. All values use the frame-aligned trajectories (see [Frame alignment](#frame-alignment)).

**Observations**

- Average accuracy is very similar for the two runs.
- The ROS 2 run has a much larger maximum APE.
- The ROS 2 output has 100 fewer poses than there are input scans, including gaps in time of up to 6.4 s. These may be related to the larger maximum error, but this was not tested.
- The Python pipeline averaged 442 ms per scan (about 2 Hz), slower than the sensor's 10 Hz. The full run took about 2 h 15 min.

### Trajectory error maps

| Python pipeline | ROS 2 node |
|---|---|
| ![APE map, Python pipeline](results/full_default/ape_map.png) | ![APE map, ROS 2 node](results/ros2_full/ape_map.png) |

## Environment

- WSL 2, Ubuntu 22.04.5, ROS 2 Humble
- Intel i5-1334U, 8 GB RAM (WSL: 5 GB + 8 GB swap), no NVIDIA GPU
- KISS-ICP commit `1ffa7d7512f10bfc8b1185095011fa31184019e3`
- evo 1.38.0

## Data

The dataset is not included. From the Newer College 2020 OS1-64 set, download:

- `raw_format/ouster_zip_files`
- `ground_truth`

The full rosbags are about 92 GB, so the raw LiDAR zips were converted instead.

| Item | Value |
|---|---|
| Scans | 15301 |
| Duration | 1530 s |
| Bag size | 18.7 GiB |
| Point cloud topic | `/os1_cloud_node/points` |
| Ground truth poses | 15301 |

## Repository layout

```
config/config.yaml         KISS-ICP parameters
scripts/pcd2bag.py         Converts raw PCD zips to a ROS 2 bag
scripts/gt_to_tum.sh       Converts ground truth to TUM format
scripts/align_frames.py    Aligns LiDAR and base frames, computes KITTI errors
results/full_default/      Python pipeline results
results/ros2_full/         ROS 2 results
```

## How to reproduce

### 1. Prepare the data

```bash
python3 scripts/pcd2bag.py ~/ncd_short ouster_scan-0??.zip
./scripts/gt_to_tum.sh ground_truth.zip > ~/gt.tum
```

`align_frames.py` expects the ground truth at `~/gt.tum`.

### 2a. Run the Python pipeline

```bash
kiss_icp_pipeline --config results/full_default/results/2026-12-21_21-42-08/config.yml --topic /os1_cloud_node/points ~/ncd_short
```

### 2b. Run the ROS 2 node

In separate terminals:

```bash
ros2 launch kiss_icp odometry.launch.py topic:=/os1_cloud_node/points
ros2 bag record /kiss/odometry -o kiss_bag
ros2 bag play ~/ncd_short
```

Convert the recorded odometry to TUM format:

```bash
evo_traj bag2 kiss_bag /kiss/odometry --save_as_tum
```

### 3. Align frames

```bash
python3 scripts/align_frames.py estimate.tum aligned.tum
```

### 4. Evaluate

```bash
evo_ape tum ~/gt.tum aligned.tum -a
evo_rpe tum ~/gt.tum aligned.tum -a --delta 100 --delta_unit m --all_pairs
```

## Key parameters

| Parameter | Value |
|---|---|
| Deskew | enabled |
| Range | 0 to 100 m |
| Voxel size | 1.0 m |
| Max points per voxel | 20 |
| Initial threshold | 2.0 |
| Minimum motion threshold | 0.1 |
| Max ICP iterations | 500 |
| Convergence criterion | 0.0001 |

## Frame alignment

KISS-ICP estimates motion in the LiDAR frame, while the ground truth uses the base frame. The two differ mainly by a yaw of about 135°.

`align_frames.py` estimates this rotation by comparing relative motion in the two trajectories, then applies it to the estimate. It only corrects rotation, not any translation offset. Because the rotation is fitted using ground truth, it is not an independent calibration.

| Python pipeline | Before alignment | After alignment |
|---|---|---|
| RPE RMSE, per 100 m (m) | 86.75 | 0.947 |
| KITTI translation error (%) | 64.16 | 0.636 |

## Problems and fixes

1. **Build failed:** CMake 3.24 or newer was required, but 3.22.1 was installed. CMake 3.28.3 was installed in a separate virtual environment and put first on `PATH`.
2. **Dataset size:** the full rosbags were too large, so the raw LiDAR zips were converted with `scripts/pcd2bag.py`.

## References

- Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP," IEEE RA-L, 2023.
- Ramezani et al., "The Newer College Dataset," IROS, 2020.
