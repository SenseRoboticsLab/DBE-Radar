---
venue: ICRA
year: 2025
repo: SenseRoboticsLab__DBE-Radar
url: https://github.com/SenseRoboticsLab/DBE-Radar
commit: 36263bf
paper: Digital Beamforming Enhanced Radar Odometry
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, Dockerfile.dockerignore, docker/fetch_data.py, docker/gtsam_catkin/, docker/demo/
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "bundled (authors' bags of the 4 sequences of Table III, 143 MB) + downloaded (ColoRadar raw single-chip ADC of the same 4 complete sequences, 3 GB by HTTP ranges, no account)"
demo: "Table III: EKF and graph radar-inertial odometry on the authors' DBE and FFT point clouds, 4 sequences; second script regenerates the DBE clouds from raw ADC data and compares them with the authors' bags"
run_command: docker build -t osrr/senseroboticslab__dbe-radar:demo . && docker run --rm osrr/senseroboticslab__dbe-radar:demo
result: partial
result_detail: "DBE clouds from raw data bitwise identical to the authors' (4861 of 4861 frames); with zero-velocity handling off as the README says (chosen after the published files had failed), DBE beats FFT in 8 of 8 pairs and 12 of 16 drifts are within 1.5 points of Table III (graph + DBE: within 0.3 points); with the published parameter files as they are only 5 of 16; Table II (Chamfer) not run"
fixes: "Python 3.9 and scipy added; GTSAM built from its https URL without tests; missing message dependency added to ethz-asl/rio; zero-velocity handling turned off in both odometries (README says unused, published files leave it on); radar scans delivered 20 ms later to the graph odometry, which otherwise drops them all; lockstep feeding; missing calib_coloradar.yaml replaced by ekf_rio_coloradar.yaml"
image_size: 4.8 GB
build_minutes: 36
work_minutes: 305
date: "2026-12-24"
---

## Summary

DBE-Radar turns raw ADC data of a single-chip 4D radar into point clouds with Capon beamforming instead of the FFT chain. The paper then feeds both kinds of cloud to two existing radar-inertial odometry (RIO) packages and compares the drift (Table III, four ColoRadar sequences).

- **Point clouds: reproduced exactly.** The authors' code on the raw data of the four complete sequences gives the same bytes as the bags they published: 4861 of 4861 frames.
- **Main claim: reproduced.** The DBE clouds give less drift than the FFT clouds in 8 of 8 sequence/odometry pairs (the paper: 7 of 8).
- **Numbers: the DBE rows match well, some FFT rows do not.** 12 of 16 cells are within 1.5 percentage points of the paper, exactly the number the criterion asked for. The DBE rows of the graph odometry are within 0.22 m of the paper.
- **This needed changes to the published setup.** With the published parameter files as they are, only 5 of 16 cells are close. The README says zero-velocity tracking was not used, but the files leave it on.

The result is `partial`, not `success`: the configuration that passes was chosen after the published one had failed, two Table III cells of the FFT baseline are far off (8.7 and 3.9 m too much), and Table II was not run.

## Repository

- `core/radar.py`, `showPointcloudFromRawBF()`: the method (range FFT, Capon range-azimuth map, CFAR, Capon elevation, beamformed Doppler). `core/dsp/` comes from OpenRadar, the rest of `core/` from azinke/coloradar.
- `tools/generate_bag.py`: point clouds, IMU and ground truth to a ROS 1 bag.
- `bags/`: the authors' bags for both odometries, both clouds and all four sequences, with ground truth.
- `config/`: launch and parameter files for the odometries.
- Not in the repository: the odometry itself (`christopherdoer/rio`, EKF; `ethz-asl/rio`, graph) and the evaluation (`rpg_trajectory_evaluation`). The README links all three, and the image builds or includes them.

## Steps

1. **Data.** The four sequences of Table III are `ec_hallways_run0`, `outdoors_run0`, `aspen_run11` and `edgar_army_run2`. ColoRadar's page links a public SharePoint folder that opens without an account and accepts HTTP ranges. The zips are 4.0 to 5.5 GB each; `docker/fetch_data.py` reads only the ADC, IMU, ground truth, Vicon and FFT cloud folders: 3 GB for all four, every frame included.
2. **Pass criterion**, written at 19:53 before the first run:
   - A: regenerated clouds equal the authors' bags (>= 99 % of frames with the same point count, < 1 cm difference).
   - B: same winner (DBE or FFT) as the paper in >= 7 of 8 pairs.
   - C: final XYZ drift within 1.5 points of path length of Table III in >= 12 of 16 cells.
   - D: all IMU messages and >= 99 % of the scans processed.
   - Three runs per cell, using the mean. The thresholds never changed. The configuration did (steps 5 and 6).
3. **Build.** The code needs Python 3.9 (`dict[str, ...]` annotations; the README says 3.8+) and `scipy`, which `requirements.txt` omits. `gtsam_catkin` clones GTSAM over ssh, so the same commit is built from https instead. `ethz-asl/rio` failed with `fatal error: rio/Timing.h: No such file or directory`, a missing dependency on its own messages. `-march=native` was removed from the EKF packages.
4. **Point clouds.** `docker/demo/make_pointclouds.py` makes the same call as `core/record.py`, but without its Tk window. (`coloradar.py` forces TkAgg and starts `cpu_count() - 4` workers. The README's batch command writes only pictures; `--pointcloud` is needed for `.bin` files.)
5. **EKF odometry.**
   - The launch file asks for `calib_coloradar.yaml`, which is not published. The authors answered in issue 1 that the values are in `ekf_rio_coloradar.yaml`, so that file is used.
   - First run, published parameters, 3 runs per cell: drift far from the paper, with yaw errors up to 50 degrees at the end. The yaw error grows in about the last 15 s, when the platform slows down and stops; before that it is close to that of the second configuration. The zero-velocity detector (`thresh_zero_velocity: 0.05`) is the cause in the sense that it is the only change: with it off, the final yaw error is below 3 degrees.
   - The README says "zero-velocity tracking ... not included in the evaluation". The second configuration sets the threshold to 0.
6. **Graph odometry.**
   - With a plain `rosbag play`, 0 % of the scans were used (`Failed to split propagation, skipping CFAR detections`). The node needs an IMU message newer than the scan, and in these bags a scan arrives about 5 ms before it (record time equals header stamp). The demo delivers scans 20 ms later with unchanged stamps. No setting of the published launch file avoids this.
   - At real-time rate on the loaded host (load about 40) the FFT run showed 30 position jumps. The demo now feeds the node in lockstep, so the result does not depend on the load.
   - With the published files the FFT runs then ended 105 to 174 degrees off in yaw. `landmark_tracker.cpp` tracks points with `velocity == 0.0f` as static landmarks. FFT clouds contain exact zeros; in the DBE clouds the zero bin is 3.55e-15, so the tracker acts on the baseline only. The second configuration sends exact zeros as 1e-9 m/s, which keeps the tracker off, as the README describes. `radar/track_age: 0` in the parameter file has the same effect (see the reviewer note).
7. **A mistake of mine, corrected.** I first read Table III from the PDF text and swapped the EKF and graph rows. The page image showed it, after the EKF runs and three graph runs. The paper values in the script were corrected; the runs and thresholds were not affected.

## Result

**Point clouds** (`run_pointclouds.sh`, one sequence per run, 27 to 40 min each with 2 workers at host load 27 to 32):

| Sequence | Frames | Points | Bitwise identical to the authors' bag |
| --- | --- | --- | --- |
| hallways0 | 1047 | 74588 | 1047 |
| outdoors0 | 1104 | 93180 | 1104 |
| aspen11 | 1263 | 111773 | 1263 |
| army2 | 1447 | 113268 | 1447 |

The scan stamps and IMU messages of the regenerated bags are identical too.

**Table III**, zero-velocity handling off. Final XYZ drift after position-yaw alignment on the first ground-truth pose; APE RMSE after position-yaw alignment on all poses. EKF: mean of 4 runs (3 planned plus the default demo). Graph: mean of 3 runs.

| Sequence | RIO | Cloud | Drift here [m] | Paper [m] | Here [%] | Paper [%] | Within 1.5 | APE here [m] | Paper [m] |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| outdoors0 | Graph | DBE | 5.44 | 5.658 | 4.7 | 4.9 | yes | 1.835 | 1.807 |
| outdoors0 | Graph | FFT | 14.83 | 6.087 | 12.9 | 5.3 | no | 4.548 | 2.377 |
| outdoors0 | EKF | DBE | 4.31 | 1.513 | 3.7 | 1.3 | no | 1.476 | 0.678 |
| outdoors0 | EKF | FFT | 12.60 | 13.426 | 10.9 | 11.6 | yes | 4.156 | 4.314 |
| aspen11 | Graph | DBE | 7.87 | 7.791 | 10.0 | 9.9 | yes | 2.489 | 2.488 |
| aspen11 | Graph | FFT | 9.42 | 5.482 | 11.9 | 6.9 | no | 3.012 | 1.704 |
| aspen11 | EKF | DBE | 6.13 | 6.821 | 7.8 | 8.6 | yes | 2.027 | 2.264 |
| aspen11 | EKF | FFT | 9.64 | 10.768 | 12.2 | 13.6 | yes | 2.860 | 3.314 |
| army2 | Graph | DBE | 2.80 | 2.959 | 2.2 | 2.3 | yes | 1.303 | 1.281 |
| army2 | Graph | FFT | 16.68 | 18.889 | 12.9 | 14.6 | no | 5.846 | 6.114 |
| army2 | EKF | DBE | 4.71 | 5.724 | 3.6 | 4.4 | yes | 1.790 | 2.051 |
| army2 | EKF | FFT | 21.67 | 23.159 | 16.8 | 17.9 | yes | 6.906 | 7.359 |
| hallways0 | Graph | DBE | 1.96 | 1.980 | 1.8 | 1.8 | yes | 1.448 | 1.450 |
| hallways0 | Graph | FFT | 15.49 | 15.488 | 13.9 | 13.9 | yes | 4.776 | 4.667 |
| hallways0 | EKF | DBE | 1.93 | 1.360 | 1.7 | 1.2 | yes | 1.378 | 1.337 |
| hallways0 | EKF | FFT | 14.49 | 15.879 | 13.0 | 14.3 | yes | 4.685 | 5.007 |

The default demo was run once more during review: again 8 of 8 pairs, 12 of 16 cells and `PASS` (not in the means above).

Two of the 12 cells are close to the limit of 1.5 points (EKF + FFT on hallways0 and aspen11, 1.3 and 1.4), and graph + FFT on army2 is just outside (1.7).

Spread between runs: graph at most 3 mm in these runs (13 mm in the review); EKF up to 0.67 m (its RANSAC is seeded at random).

**Both configurations against the criterion:**

| Configuration | A | B (>= 7 of 8) | C (>= 12 of 16) | D | Verdict |
| --- | --- | --- | --- | --- | --- |
| Published files as they are | yes | 7 | 5 | yes | FAIL |
| Zero-velocity handling off (README), chosen after the first had failed | yes | 7 | 12 | yes | PASS |

The published EKF files were run 3 times per cell; the published graph files once per cell. In both rows the graph odometry has the 20 ms scan delay and lockstep feeding; without the delay it uses no scans.

End of the default demo (one run per cell, about 16 min):

```
DBE cloud better than FFT cloud in 8 of 8 pairs; same winner as the paper in 7 of 8 (criterion >= 7 of 8)
within 1.5 points of the paper's drift: 12 of 16 cells (criterion >= 12 of 16)
all IMU messages and scans processed (>= 99 %): True
[demo] RESULT: PASS
```

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SenseRoboticsLab__DBE-Radar.git
cd SenseRoboticsLab__DBE-Radar
docker build -t osrr/senseroboticslab__dbe-radar:demo .
# Table III, zero-velocity handling off
docker run --rm osrr/senseroboticslab__dbe-radar:demo
# the same with the published files as they are
docker run --rm -e ZERO_VELOCITY=1 osrr/senseroboticslab__dbe-radar:demo
# point clouds from the raw data (3 GB download, about 2.3 h for all four with 2 workers)
python3 docker/fetch_data.py <data>
mkdir -p <out> && chmod 777 <out>
docker run --rm -v <data>:/data:ro -v <out>:/out osrr/senseroboticslab__dbe-radar:demo /demo/run_pointclouds.sh
```

`RUNS=3` repeats every cell; add `LIMIT=7200`, because the script stops after 3500 s by default. `ODOMETRY` and `SEQUENCES` select a part.

## Limitations / notes

- **FFT baseline.** Graph + FFT on outdoors0 and aspen11 drifts much more here than in the paper (14.8 against 6.1 m, 9.4 against 5.5 m). The paper says that radar-related parameters were adjusted; whether they were different for the FFT clouds is not known. In the paper FFT wins on aspen11 with the graph odometry; here DBE does.
- **Missing FFT file.** `EKF_coloradar.launch` has a commented-out `ekf_rio_coloradar_FFT` configuration that is not in the repository. It belongs to the EKF, whose FFT cells are within 1.5 points here, so it does not explain the graph cells.
- **Version of the graph package.** `GRAPH_coloradar.launch` sets `save_results` and has arguments for a bag and a `sleep_time`. No branch of the public `ethz-asl/rio` contains `save_results` or `sleep_time`, so the authors may have used a modified version. That could explain the tracking, the unused scans and the FFT cells. Not confirmed.
- **EKF + DBE on outdoors0** drifts 4.3 m against 1.5 m in the paper. The cause was not found.
- **Final yaw** does not match everywhere (graph: 0.6, 12.0, 3.1 and 5.5 degrees on outdoors0, aspen11, army2 and hallways0 for both clouds; paper 0.4 to 1.1). The cause was not found. It was not part of the criterion.
- **APE yaw** in Table III may be in radians, although the header says degrees: for graph + DBE the paper has 0.158, 0.144, 0.149 and 0.167; here it is 0.157, 0.153, 0.156 and 0.160 rad (9.0, 8.7, 8.9 and 9.2 degrees). The function in `rpg_trajectory_evaluation` returns radians.
- **Why FFT drifts in z** (own quick analysis, not in the paper, not repeated in the review): ego velocity fitted to the FFT clouds has a constant vertical offset of -0.11 to -0.20 m/s; for the DBE clouds it is -0.06 to 0.07 m/s. The vertical velocity from the DBE clouds hardly correlates with the true one (-0.03 to 0.07). So the gain seems to come from a smaller bias.
- **Not run:** Table II (Chamfer distance, needs 3.2 GB of lidar data and Cloud_Map_Evaluation) and the RPE plots of Fig. 5.
- The README swaps the two `roslaunch` commands, and the one for the graph package (`rio`) should name `GRAPH_coloradar.launch`.
- No GPU is used. Times are from a loaded machine and are not speed measurements.
- About 2.7 h of `work_minutes` were unattended runs.

## Reviewer note (2026-12-24)

Repeated on a second computer, with an image built there from the same files (18 min with 2 jobs):

- **Default demo:** 8 of 8 pairs, 12 of 16 cells, `PASS`, with the same four cells outside the limit. Every graph drift is within 5 mm of the table above; the EKF drifts differ by up to 0.54 m (random RANSAC). These runs are not in the means above.
- **Published files as they are** (`ZERO_VELOCITY=1`, one run per cell): 5 of 16 cells, same winner as the paper in 7 of 8 pairs (DBE better in 6), `FAIL`. Final yaw error up to 50 degrees with the EKF and 105 to 174 degrees for graph + FFT.
- **Error computation:** a separate script, without `rpg_trajectory_evaluation`, gives the same drift (XYZ, XY, Z) and APE for all 32 trajectories to the millimetre. The values of Table III were compared with the page image.
- **`radar/track_age: 0`** instead of the changed Doppler values: same graph drift within 13 mm on all eight sequence/cloud pairs.
- **Scan delay:** plain `rosbag play` of the first 40 s of hallways0 (DBE), 400 scans: 0 used at rate 1 and 0.3, 13 at rate 3. With only the record time of the scans moved by 20 ms: 343 used, the other 57 come before the initial state.
- **Point clouds:** only hallways0 was downloaded again and processed (643 MB, 215 s with 3 workers). All 1047 clouds have the same bytes as in both of the authors' DBE bags, checked with a separate script. The other three sequences were not repeated.
- **Python:** `core/calibration.py` fails to import with Python 3.8.10 (`'type' object is not subscriptable`) and works with 3.9.
