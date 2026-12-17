# CLAUDE.md

## What this is

`sam_slam` (repo name `sss_farm_slam`): ROS 1 Python package implementing the online factor-graph SLAM of
"Side Scan Sonar-based SLAM for Autonomous Algae Farm Monitoring" (Valdez et al., IROS 2025). The SAM AUV
surveys a seaweed farm (buoys joined by ropes) with a side-scan sonar (SSS); buoy and rope detections in
the sonar plus dead reckoning (DR) are fused in a GTSAM iSAM2 graph (Pose2 vehicle poses, Point2 buoys,
rope detections as landmarks with an elongated prior along the rope).

## Layout

- `scripts/sam_listener_online_slam_node.py` - main node: builds `online_slam_2d` + `sam_slam_listener`, runs
  the end-of-run analysis (`analyze_slam`) once DR stops for 10 s.
- `src/sam_slam_utils/sam_slam_ros_classes.py` - `sam_slam_listener`: subscriptions (GT/DR odometry, buoy and
  rope map markers, `vision_msgs/Detection2DArray` detections, sidescan, cameras), rate limiting, logging.
- `src/sam_slam_utils/sam_slam_proc_classes.py` - `online_slam_2d` (iSAM2 graph, data association,
  rope priors, batching by line / swath), `offline_slam_2d`, `analyze_slam` (CSV outputs, figures).
- `src/sam_slam_utils/sam_slam_mapping.py` - offline camera/sonar mapping utilities (not used online).
- `launch/experiments/iros_method_{1,2,3}.launch` - IROS experiments: 1 = one landmark per rope,
  2 = one landmark per rope detection (proposed), 3 = buoys only. They expect a rosbag of the real survey
  plus SMaRC nodes (`sss_object_detection`, `sam_dead_reckoning`) and RViz.
- `processing scripts/` - offline plotting/ATE scripts (`plot_ate_error_iros.py` needs the run outputs in
  `processing scripts/data/iros_method_*`, not in the repo). `testing scripts/` - early prototypes.

## Dependencies

ROS Noetic (rospy, tf, tf2_geometry_msgs, vision_msgs, visualization_msgs, nav_msgs), GTSAM Python
(`pip install gtsam==4.2` on Python 3.8), numpy, scipy, matplotlib, networkx, opencv. External SMaRC
packages: `smarc_msgs` (Sidescan msg) and `sss_object_detection` (only `consts.ObjectID`).

## Data

The survey rosbag is on Zenodo record 17246234, which is access-restricted (no files without an approved
request). Nothing runnable is bundled.

## Docker (replication)

- `Dockerfile` - `ros:noetic-ros-base-focal`, apt deps, `gtsam==4.2` wheel, catkin workspace with the repo
  as `sam_slam` plus two helper packages linked from `docker/`; runs as non-root user `slam`.
- `docker/stubs/smarc_msgs` - minimal `smarc_msgs/Sidescan` message; `docker/stubs/python/sss_object_detection`
  - `ObjectID` enum (nadir 0, rope 1, buoy 2, pipe 3), on `PYTHONPATH`.
- `docker/sss_farm_slam_demo` - catkin package: `farm_sim_node.py` (synthetic survey of the real farm
  geometry from `algae_map_markers.py`: lawnmower path, biased DR, noisy buoy priors, SSS rope/buoy
  detections; drives `/clock`), `evaluate_node.py` (waits for the analysis output, RMSE of DR / online /
  final vs ground truth, ends the launch), `launch/demo.launch` (`method:=1|2|3`, parameters from the IROS
  launch files).
- `docker/run_demo.bash [methods]` - runs the methods in turn, prints a table and `[demo] RESULT: PASS|FAIL`
  (PASS if every method ran to its analysis and the proposed method 2 has final RMSE below DR). Env: `SSS_DEMO_OUTPUT`,
  `SSS_DEMO_SEED`, `SSS_DEMO_RTF`.

```
docker build -t sss_farm_slam .
docker run --rm sss_farm_slam
```
