---
venue: ICRA
year: 2024
repo: zhongshp__Co-LRIO
url: https://github.com/zhongshp/Co-LRIO
commit: 1d3439f
paper: "CoLRIO: LiDAR-Ranging-Inertial Centralized State Estimation for Robotic Swarms"
languages: C++
ros: ROS 2 Foxy
upstream_docker: none (third-party ROS2Rep Dockerfile, 2025, builds but its demo does not run - libgtsam.so.4 not found)
replication_files: Dockerfile, docker/run_demo.sh, docker/headless.launch.py, docker/s3e_player.py, docker/fetch_s3e.sh
base_image: osrf/ros:foxy-desktop
gpu_required: "no"
data: downloaded S3E dataset (Hugging Face PengYu-Team/S3E) - S3Ev2 Playground_3 1.8 GB (default), S3Ev1 Playground_2 6.7 GB (paper Table II)
demo: "headless 3-robot CoLRIO (3x co_lrio_lidar_odometry + co_lrio_concentrated_mapping) on an S3E bag with topic remapping and /clock, trajectories saved via /save_files, ATE per robot with evo vs GNSS ground truth"
run_command: docker build -t osrr/zhongshp__co-lrio:demo . && docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo
result: success
result_detail: "S3E Playground_2 (paper Table II, 0.63 m): ATE 0.69/0.49/0.39 m, mean 0.52 m at rate 0.25; Playground_3: 0.35/0.33/0.36 and 0.35/0.33/1.64 m in two runs; at rate 0.5 Playground_2 robot_0 diverged (GTSAM exception)"
fixes: "add xacro (undeclared); ldconfig after installing GTSAM to /usr/local (missing in ROS2Rep image, nodes die with libgtsam.so.4 not found); own sqlite bag player remapping /Alpha|/Bob|/Carol to /robot_0|1|2 and publishing /clock (Foxy ros2 bag play has no --clock, README omits remapping; upstream issue #7); headless launch without RViz; evo 1.26 needs rosbags==0.9.16; bag played at 0.25-0.5x on 3 CPUs"
image_size: 4.62 GB
build_minutes: 12
work_minutes: 110
date: "2026-12-09"
---

## Summary

CoLRIO builds unmodified on ROS 2 Foxy with GTSAM 4.2a8 and, once the S3E bags are fed to it correctly,
reproduces the paper's accuracy. On the paper's S3E Playground_2 sequence, the full 3-robot system
(three front ends plus the central server) gives per-robot ATE of 0.69, 0.49 and 0.39 m (mean 0.52 m).
Table II reports 0.63 m for CoLRIO (0.48 m for the front end). On the smaller S3Ev2 Playground_3 sequence
(the default demo, not in the paper) the ATE is 0.30-0.36 m per robot; one of two runs had 1.64 m for
Carol.

The README's own instructions (`ros2 launch co_lrio run.launch.py` + `ros2 bag play <bag>`) cannot
work. The bags publish `/Alpha|/Bob|/Carol/...` while the nodes subscribe to `/robot_0|1|2/...`. The
parameters set `use_sim_time: true`, and Foxy's `ros2 bag play` cannot publish `/clock`. This is
upstream issue #7 ("nothing shows in RViz"). I added a small sqlite bag player that remaps the topics and
publishes `/clock`.

The ROS2Rep Dockerfile (ref. paper, 2025) still builds as-is. Its demo does not work: all four CoLRIO
processes die at once with `libgtsam.so.4: cannot open shared object file`. The 2025 image published on
GHCR has the same defect. With `ldconfig` added, the nodes start but process 0 frames, because of the
topic/clock problem above.

## Repository

- `src/lidarOdometry.cpp` → `co_lrio_lidar_odometry`: the per-robot front end (GICP LiDAR-inertial
  odometry, IMU preintegration, UWB ranges).
- `src/concentratedMapping.cpp` → `co_lrio_concentrated_mapping`: the central server (ScanContext loop
  detection, PCM/GNC outlier rejection, ISAM2 global optimisation, `/save_files` service that writes TUM
  trajectories, pose graphs and maps).
- `launch/run.launch.py` (3 robots + server + RViz) and `run_sim.launch.py` (10-drone simulator; its
  data was never released). Third-party code is vendored in `include/third_parties`.
- README: Foxy, PCL, Eigen, GTSAM 4.2a8. Data: the S3E dataset, now on Hugging Face
  (`PengYu-Team/S3E`, S3Ev1 and S3Ev2, 1.8-31 GB per sequence). The authors' own campus sequences
  (Archway, Large_Loop, ...) are not published.

## Steps

1. **ROS2Rep as-is** (github.com/RobInLabUJI/ROS2Rep `co-lrio/`, commit dfe3954): `docker build` of its
   Dockerfile, unchanged. The build was capped at 3 CPUs; its GTSAM `make` has no `-j`, so it took 40 min.
   It **builds without errors**: the GTSAM clone, `colcon build` (3 min 54 s, warnings only), the 1.8 GB
   S3E_Playground_3 download from Hugging Face and the `ros-foxy-xacro` install all work. apt now uses
   `snapshots.ros.org/foxy/final` in `osrf/ros:foxy-desktop`, so the expired ROS key is not a problem.
   Running its CMD (`ros2 launch /root/demo.launch.py`, headless here):
   ```
   [ERROR] [co_lrio_lidar_odometry-3]: process has died [pid 49, exit code 127, ...]
   ... (same for -6, -9 and co_lrio_concentrated_mapping-10)
   [co_lrio_lidar_odometry-3] .../co_lrio_lidar_odometry: error while loading shared libraries: libgtsam.so.4: cannot open shared object file: No such file or directory
   ```
   GTSAM is installed into `/usr/local/lib`, but `ldconfig` is never run, so the dynamic linker cannot
   find it. Both binaries have `libgtsam.so.4 => not found` in `ldd`. RViz has no display here, so it
   respawns in a loop (13 000 lines of `could not connect to display` in about 3 min). The errors are
   buried in that output. `ros2 bag play` itself starts (`Opened database ... S3E_Playground_3.db3`).
2. **Published ROS2Rep image** `ghcr.io/robinlabuji/ros2rep/co-lrio:foxy` (created 2025-07-24): pulled and
   inspected. It is the same: `libgtsam.so.4 => not found`, and `/etc/ld.so.cache` predates the GTSAM
   install. So the 2025 run also had dead estimator nodes, which explains "RViz does not show the topics
   of the bag". I removed the image after the check.
3. **ROS2Rep image + `ldconfig` only**: all four nodes start, but after about 170 s every monitor still
   reports `avg opt time: 0.00 ms for 0 frames`. No `wait for imu` message appears, so no robot ever gets
   a scan. The bag publishes `/Alpha/velodyne_points`, etc., and nothing publishes `/robot_i/...` or
   `/clock`.
4. **Own image** (`Dockerfile`): `osrf/ros:foxy-desktop` + `ros-foxy-xacro` + evo + GTSAM 4.2a8
   (shallow clone, tests off, `make -j3`, then `ldconfig`) + `colcon build --parallel-workers 3`.
   The build took about 6 min at 2 CPUs.
   - Foxy's `ros2 bag play` has `--remap` but no `--clock`, and `rosbag2_py` is not packaged for Foxy.
     I wrote `docker/s3e_player.py`, which reads the `.db3` with sqlite3 and `rclpy.serialization`. It
     publishes only the LiDAR, IMU and UWB topics, remapped Alpha→robot_0, Bob→robot_1, Carol→robot_2.
     This mapping matches the per-robot IMU noise and extrinsics in `co_lrio_params.yaml`, which equal
     `odom_params_s3e_a/b/c.yaml` and the S3E calibration files. The player also publishes `/clock` from
     the bag timestamps at a configurable rate.
   - `docker/headless.launch.py`: the nodes of `run.launch.py` without RViz.
   - `docker/run_demo.sh` launches the nodes, plays the bag, calls
     `ros2 service call /save_files co_lrio/srv/SaveFiles "{destination: ''}"`, then runs
     `evo_ape tum <gt> robot_i_tum_trajectory.txt -a --t_max_diff 0.5` per robot and prints PASS/FAIL.
   - Errors fixed along the way: `AMENT_TRACE_SETUP_FILES: unbound variable` (I had `set -u` before
     sourcing ROS), and `ModuleNotFoundError: No module named 'rosbags.serde.serdes'` (evo 1.26 needs
     `rosbags==0.9.16`).
5. **Runs** (`--cpus=3`, host otherwise lightly loaded):
   - Playground_3 (S3Ev2, 112 s, with UWB) at rate 0.5: two runs, PASS both times (below).
   - Playground_2 (S3Ev1, 223 s, no UWB) at rate 0.5: robot_0 (Alpha) fell behind (optimisation time per
     frame rose from 138 to 264 ms), then got repeated `Reset imu preintegration`, then
     `pcl::VoxelGrid ... Integer indices would overflow`. It died with
     `gtsam::IndeterminantLinearSystemException ... (Symbol: x1084)`, exit code -6. ATE was
     robot_0 1131 m, robot_1 0.56 m, robot_2 4.14 m, so the result was FAIL. This matches the
     divergence reported in upstream issue #6.
   - Playground_2 at rate 0.25: PASS, close to the paper.

## Result

Default demo, S3E_Playground_3 (S3Ev2), rate 0.5:
```
[player] published   8886 msgs from /Alpha/imu/data
[player] published    888 msgs from /Alpha/velodyne_points
...
[demo] playback took 231 s; waiting for the back end
[demo] calling /save_files
co_lrio.srv.SaveFiles_Response(success=True)
[demo] robot_0 (alpha): 105 keyframes (GT poses: 5077), ATE RMSE = 0.353754 m
[demo] robot_1 (bob): 92 keyframes (GT poses: 6308), ATE RMSE = 0.328992 m
[demo] robot_2 (carol): 150 keyframes (GT poses: 5627), ATE RMSE = 1.639575 m
[demo] mean ATE over 3 robots = 0.774 m (threshold 2.0 m)
[demo] RESULT: PASS
```
The first run of the same sequence gave 0.354 / 0.303 / 0.362 m. The two runs differ in the number of
"GICP not converged" events for Carol (multithreaded and timing-dependent).

Paper sequence, S3E_Playground_2 (S3Ev1), rate 0.25:
```
[demo] robot_0 (alpha): 355 keyframes (GT poses: 220), ATE RMSE = 0.687209 m
[demo] robot_1 (bob): 299 keyframes (GT poses: 218), ATE RMSE = 0.485261 m
[demo] robot_2 (carol): 479 keyframes (GT poses: 219), ATE RMSE = 0.385284 m
[demo] mean ATE over 3 robots = 0.519 m (threshold 2.0 m)
[demo] RESULT: PASS
```

Comparison with the paper (Table II, ATE in m, S3E Playground 2):

| method | paper | replication |
|---|---|---|
| CoLRIO (= w/o UWB; S3Ev1 has no UWB) | 0.63 | 0.52 (mean of 3 robots: 0.69 / 0.49 / 0.39) at 0.25x; diverged at 0.5x |
| CoLRIO front end only | 0.48 | not run separately |

The paper's other S3E sequences (Square_1 19 GB, College, Laboratory_1/2 10-14 GB) and its own campus
datasets (not released) were not run.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/zhongshp__Co-LRIO.git
cd zhongshp__Co-LRIO
docker build -t osrr/zhongshp__co-lrio:demo .
mkdir -p <data>
# default: downloads S3Ev2 Playground_3 (1.8 GB) into <data> on first run, then runs and evaluates
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo
# paper sequence (6.7 GB download)
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=37 -v <data>:/data osrr/zhongshp__co-lrio:demo \
    /colcon_ws/src/Co-LRIO/docker/run_demo.sh S3E_Playground_2 0.25
```
Outputs are written to `<data>/results/<SEQ>/`: TUM trajectories, pose graphs, maps (.pcd), node log and
evo results. They are owned by root.

## Limitations / notes

- Only 2 of the 11 Table II sequences were attempted (one from the paper). Larger S3E bags are 10-31 GB.
  The authors' campus datasets and the 10-drone simulation data are not public.
- Accuracy depends on the playback rate and on CPU. The paper ran in real time on an i7-10700K. With 3
  CPUs for 3 front ends and the server, 0.5x works on Playground_3 but not reliably on Playground_2. Runs
  are not deterministic (multithreaded GICP).
- ATE uses SE(3) Umeyama alignment per robot, against the S3E GNSS ground truth (1 Hz in S3Ev1, ~50 Hz in
  S3Ev2). The paper does not give its exact alignment. Per-robot alignment hides inter-robot frame errors,
  so it is not a check of the collaborative global frame.
- The estimator logs some "GICP not converged" errors and a few TF "unconnected trees" errors at
  start-up; both are harmless here.
- The authors' S3E launch path needs remapping and a clock that the README does not mention. The README
  also says nothing about xacro, and the shared GTSAM lib needs `ldconfig`.
- The ROS2Rep image used for the check was built locally as `osrr/zhongshp__co-lrio:ros2rep`, then
  removed.

## Comparison with Reproducibility of Robotics Research Papers With ROS 2 (2027)

- **Still the same:** the ROS2Rep Dockerfile (Listing 1) builds unmodified in December 2026. The
  `osrf/ros:foxy-desktop` image, the GTSAM 4.2a8 tag, the Co-LRIO HEAD (1d3439f, unchanged since 2024)
  and the Hugging Face S3E files are all still available. apt works through the Foxy snapshot repository.
  `xacro` is still missing from the README and package.xml.
- **Changed / new problems:** the demo does not "execute without errors". All CoLRIO processes die at
  once with `libgtsam.so.4: cannot open shared object file` (no `ldconfig` after `make install`).
  Like the xacro error in the paper, this is easy to miss, here among thousands of RViz respawn lines in a
  headless run. The 2025 GHCR image has the same unresolved library, so the paper's demo was already
  only running RViz and the bag player. With `ldconfig`, the estimator still receives nothing: the S3E
  bag publishes `/Alpha|/Bob|/Carol/...` and the launch file expects `/robot_i/...`. The parameters
  require `use_sim_time`, and Foxy's `ros2 bag play` has no `--clock`. This is the root cause of the
  "RViz does not show the topics" status and of upstream issue #7, which is still open, as are #4 and #5;
  the repository has not changed since 2024.
- **Does the paper's demo still run?** It builds and launches, but the estimator does not run. With three
  fixes (`ldconfig`, topic remapping, `/clock`), the same code on the same data runs headless and
  reproduces the paper's accuracy. On Playground_2 the mean ATE is 0.52 m against 0.63 m in Table II.
