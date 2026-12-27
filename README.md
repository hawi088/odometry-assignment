# LiDAR Odometry with KISS-ICP on Newer College `01_short_experiment`

This project runs [KISS-ICP](https://github.com/PRBonn/kiss-icp) on the Newer College `01_short_experiment` sequence (Ouster OS1-64, 2020 set) and evaluates the estimated trajectory against ground truth. It compares two ways of running it: the Python pipeline and the ROS 2 node. As an additional analysis, the Python pipeline is also run on the [first segment of `05_quad_with_dynamics`](#second-sequence-05_quad_with_dynamics-first-segment).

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
- KISS-ICP Python package 1.3.0 (Python runs)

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
scripts/align_quad.py      Same, using ~/quad_gt.tum (rotation fitted on sequence 05)
scripts/align_quad_fixed.py  Same, applying the sequence 01 rotation (used for results)
results/full_default/      Python pipeline results
results/ros2_full/         ROS 2 results
results/quad/              Sequence 05 segment results
```

## How to reproduce

### 0. Install

```bash
# ROS 2 node
sudo apt install ros-humble-rmw-cyclonedds-cpp
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/PRBonn/kiss-icp.git
git -C kiss-icp checkout 1ffa7d7512f10bfc8b1185095011fa31184019e3
cd ~/ros2_ws && source /opt/ros/humble/setup.bash && colcon build

# Python pipeline and evaluation (in a virtual environment)
pip install kiss-icp==1.3.0 evo==1.38.0 rosbags
```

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

Raise the receive buffer first (the setting is lost when WSL restarts):

```bash
sudo sysctl -w net.core.rmem_max=67108864
```

Then use three terminals. In each one, run:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source ~/ros2_ws/install/setup.bash
```

```bash
# Terminal 1: odometry node
ros2 launch kiss_icp odometry.launch.py topic:=/os1_cloud_node/points use_sim_time:=true visualize:=false
# Terminal 2: recorder
ros2 bag record -o kiss_bag /kiss/odometry --use-sim-time
# Terminal 3: player (the full sequence takes about 2 h 10 min)
ros2 bag play ~/ncd_short --clock --read-ahead-queue-size 50 -r 0.2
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

## Second sequence: `05_quad_with_dynamics` (first segment)

Only the first bag, `rooster_2020-07-10-09-13-52_0.bag` (1,670 scans), was used. Download it and `ground_truth/registered_poses.csv` from the [dataset on Hugging Face](https://huggingface.co/datasets/ori-drs/newer_college_dataset), folder `2020-ouster-os1-64-realsense/05_quad_with_dynamics`.

```bash
awk -F, '!/^#/ {printf "%d.%09d %s %s %s %s %s %s %s\n",$1,$2,$3,$4,$5,$6,$7,$8,$9}' registered_poses.csv > ~/quad_gt.tum
kiss_icp_pipeline --config results/full_default/results/2026-12-21_21-42-08/config.yml --topic /os1_cloud_node/points rooster_2020-07-10-09-13-52_0.bag
python3 scripts/align_quad_fixed.py results/latest/rooster_2020-07-10-09-13-52_0_poses_tum.txt aligned_fixed.tum
evo_ape tum ~/quad_gt.tum aligned_fixed.tum -a --t_max_diff 0.05
evo_rpe tum ~/quad_gt.tum aligned_fixed.tum -a --t_max_diff 0.05 --delta 100 --delta_unit m --all_pairs
```

| Metric | Sequence 01 (full) | Sequence 05 (first segment) |
|---|---|---|
| APE translation RMSE (m) | 0.744 | 0.413 |
| APE translation max (m) | 2.030 | 2.011 |
| RPE translation RMSE, per 100 m (m) | 0.947 | 0.948 |
| KITTI translation error (%) | 0.636 | 0.52 |
| KITTI rotation error (deg per 100 m) | 0.68 | 2.34 |

![APE map, sequence 05 segment](results/quad/ape_fixed_map.png)

The LiDAR-to-base rotation fitted on sequence 01 (roll 0.34°, pitch 0.64°, yaw 135.02°) is applied here. A rotation fitted on this short segment (3.64°, 5.68°, 134.07°) gave an RPE of 3.580 m and a KITTI error of 1.36%. `align_quad_fixed.py` still prints the fitted angles, but uses the sequence 01 rotation. Files without `_fixed` in `results/quad/` come from the fitted rotation and are kept for comparison.

The lower APE does not by itself mean better accuracy, because the segment is much shorter.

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
3. **Missing poses in ROS 2:** only about 30 to 60% of poses were saved at first. Cyclone DDS, a 64 MB receive buffer and 0.2x playback gave 600 of 600 in a one-minute test. The full run still lost 100 of 15301 poses; the cause is not confirmed.
4. **Python pipeline rejected `config/config.yaml`:** that file uses the ROS 2 node format. Use the configuration saved by the sequence 01 Python run.
5. **evo found no matching timestamps on sequence 05:** the gaps are 12 to 25 ms, so `--t_max_diff 0.05` is needed.

## References

- Vizzo et al., "KISS-ICP: In Defense of Point-to-Point ICP," IEEE RA-L, 2023.
- Ramezani et al., "The Newer College Dataset," IROS, 2020.
