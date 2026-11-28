# Development Log

## 2026-11-07 – Session 1: Project setup
- Created private GitHub repo and project folder structure
- Set up Python 3.14 virtual environment (numpy, scipy, matplotlib, pandas, pytest)
- Saved exact library versions in requirements.txt
- Ran src/check_setup.py successfully; saved first plot (noisy measurements vs true value)
- Next: build 2D differential-drive robot simulator


## 2026-11-08 – Session 2: Robot simulator and ground truth
- Implemented differential-drive kinematics (forward, inverse, midpoint pose update)
- Created square, circle and figure-8 trajectories (straight, rotation, curved motion)
- Generated ground-truth CSVs and plot; 5 unit tests passing
- Next: simulate noisy sensors (wheel odometry, IMU)


## 2026-11-08 – Session 3: Sensor simulation
- Implemented wheel encoder model (Gaussian noise + 1% right-wheel scale error)
- Implemented gyroscope model (Gaussian noise + constant bias)
- Generated sensor CSVs for 3 trajectories (seed 1); measured errors match configured values
- 9 unit tests passing
- Next: dead-reckoning baselines (odometry-only, gyro-only heading)


## 2026-11-08 – Session 4: Dead-reckoning baselines and metrics
- Implemented odometry-only and odometry + gyro-heading dead reckoning
- Implemented metrics: position RMSE, heading RMSE, final and max position error
- Ran baselines on 3 trajectories (seed 1); gyro heading roughly halved position RMSE
- Observation: figure-8 final error is small while max error is large (drift partly cancels) -> final error alone is misleading
- 13 unit tests passing
- Next: Extended Kalman Filter fusing odometry and gyroscope


## 2026-11-08 – Session 5: Extended Kalman Filter
- Implemented EKF, state [x, y, theta, v, omega]; predict with motion model; updates from wheel odometry and gyro
- R matrices derived from sensor noise settings
- EKF vs baselines (seed 1): ~50% lower RMSE than odometry-only, but slightly worse than odometry + gyro heading
- Consistency check: heading error inside EKF's ±2σ only 1% of time -> EKF overconfident; systematic errors (gyro bias, wheel scale) not modelled
- 17 unit tests passing
- Next: experiments over multiple seeds and noise levels


## 2026-11-08 – Session 6: Repeated experiments (10 seeds)
- Exp A (nominal), Exp B (noise only, systematic errors off), Exp C (noise levels 0.5x–4x)
- Systematic errors cause most drift: removing them cut position RMSE ~10–20x
- EKF consistency: 1.5–4% inside ±2σ with systematic errors vs 90–98% with noise only -> confirms cause
- EKF matched but did not beat odom + gyro heading: gyro ~4x more precise for omega, so fusion adds little
- Error scales roughly linearly with sensor noise
- Config saved to experiments/configs/session6_config.json
- Next: sensor-failure test (temporary sensor outage)


## 2026-11-08 – Session 7: Temporary sensor failure (Experiment 4)
- Added faults.py (sensor outage injection, missing readings = NaN)
- Baselines: hold-last-value for wheels, wheel-omega fallback for gyro; EKF skips updates for silent sensors
- Square, 10 seeds: gyro off 15 s -> EKF +0.18 m extra final error (graceful degradation)
- Wheels off 5 s during a turn -> odometry-only +1.80 m (hold-last-value fails); EKF +0.32 m (gyro still sees the turn)
- No recovery after outages: motion-only sensors cannot correct past error; EKF uncertainty correctly rises and stays high
- 21 unit tests passing
- Next: Ubuntu + ROS 2 + Gazebo installation (Session 8)
## 2026-11-08/09 – Session 8: Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (dual boot, Laptop 1)
- Dual-boot Ubuntu 24.04.5 installed on 100 GB of the 1 TB HDD; Windows untouched
- Windows shrink blocked by unmovable $Mft::$BITMAP -> decrypted D:, shrank with GParted
- Manual partitioning (ext4 / + separate EFI on HDD); BIOS boot order set to ubuntu first; BitLocker on C: resumed
- ROS 2 Jazzy desktop installed; talker/listener test passed
- Gazebo Harmonic + TurtleBot3 Burger running (real-time factor ~85%)
- Topics: /scan ~4 Hz (below 5 Hz nominal, hardware limit), /imu ~200 Hz, /odom ~50 Hz
- Repo cloned via GitHub CLI; 21 unit tests pass on Ubuntu (Python 3.12.3)
- Next: Session 9 – connect Python EKF to ROS 2 topics

## Session 9 - EKF as a live ROS 2 node (25 Nov 2026)
- Installed VS Code on Ubuntu; repo up to date, 21 tests passing.
- Created ROS 2 workspace ros2_ws/ and ament_python package rpse_ekf.
- Wrote ekf_node.py: subscribes /odom (v, omega) and /imu (gyro omega), predicts to each message timestamp, updates the Session 5 EKF (imported from src/ekf.py, not copied), publishes /ekf/odom at 50 Hz (sim time). R values are ROS parameters, same as Session 5.
- Rates: odom updates 50 Hz, gyro updates 200 Hz (4:1 ratio, no messages dropped). /ekf/odom ~27.5 Hz wall clock = 50 Hz sim time at a 56% real-time factor.
- Test 1 (turtlebot3_world): robot hit an obstacle; /odom and /ekf/odom ended ~2 m apart because wheels slipped and wheel heading disagreed with gyro heading.
- Test 2 (empty_world, no collisions): /odom (1.177, 0.189) vs /ekf/odom (1.154, 0.031), ~16 cm apart while the robot was still circling (readings taken at slightly different moments).
- Errors: ekf_node.py saved in the outer rpse_ekf/ folder -> ModuleNotFoundError; fixed by moving it into rpse_ekf/rpse_ekf/.
- Next: compare both against Gazebo ground truth (Session 10).

## Session 10 - Ground truth from Gazebo and accuracy measurement (28 Nov 2026)
- Found Gazebo's true pose on /world/default/dynamic_pose/info (entry 0 = "burger", sim-time stamps).
- Bridged it to ROS: ros2 run ros_gz_bridge parameter_bridge "/world/default/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V" --ros-args -r /world/default/dynamic_pose/info:=/ground_truth/poses (~58 Hz). The bridge drops names and timestamps, so the recorder takes entry 0 and uses the latest true pose at each EKF message.
- New ROS node gt_recorder.py (rpse_ekf): writes t, ground truth, /odom and /ekf/odom to one CSV at 50 Hz sim time. Added tf2_msgs dependency.
- New src/analyze_ros_run.py: moves ground truth into the start frame, trims the idle start, scores with metrics.py, plots paths and error.
- Runs (empty world): run1 straight + 63 deg turn (0.54 m), run2 straight + 173 deg turn (0.62 m), run3 spin on the spot (661 deg).
- Raw errors 0.8-1.8 cm grew with the angle turned, not the distance (error / 2 sin(turn/2) = 0.89 and 0.90 cm in runs 1 and 2). Spin test: max "error" 1.80 cm while /odom said the robot had not moved.
- Cause: Gazebo's model point is 0.90 cm sideways from the turning centre. New src/calibrate_gt_offset.py fits p_model = c + R(theta) b by least squares on run3: bx = 0.03 cm, by = 0.90 cm, residual 0.00 mm (saved in experiments/configs/gt_offset.json).
- After correction (validated on runs 1 and 2, not used in calibration): position RMSE /odom 0.3 / 0.2 mm, EKF 0.2 / 0.5 mm; heading RMSE EKF 0.036 / 0.038 deg vs /odom 0.048 / 0.052 deg.
- Finding: Gazebo's wheel odometry is near-perfect without collisions, so robustness must be tested by injecting noise and faults (Session 14). Collisions (Session 9) are the only real error source seen so far.
- Errors: Step 15 file not saved at first (old results reprinted); fixed by re-pasting and checking with grep.
- Next: Session 11 - LiDAR scan matching.
