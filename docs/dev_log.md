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

## Session 11 - LiDAR scan matching (28 Nov 2026)
- /scan: 360 beams (1 deg), range 0.12-3.5 m, inf = nothing in range, 1-2 cm noise. LiDAR at x = -0.032 m (3.2 cm behind the turning centre), from tf2_echo base_footprint base_scan.
- New src/icp.py (NumPy only): scan_to_points, point-to-line ICP (normals from 5 nearest neighbours, pairs > 0.3 m rejected, linearised least squares), compose/relative. Plain point-to-point ICP was biased (~6 mm, 0.4 deg) by the gaps between LiDAR dots, so point-to-line was used. New tests/test_icp.py: 7 tests, 28 passed in total.
- New ROS node scan_matcher.py (rpse_ekf): publishes /scan_odom (~5 Hz), sensor-data QoS on /scan, 120-250 ms per match on this laptop with Gazebo running.
- Problem 1: matching every scan to the previous one drifted ~5 cm in a minute while standing still. Fix: keyframes (new reference only after 10 cm or 10 deg). Drift while still: none (+-3 mm, +-0.1 deg over 80 s); gap to /odom after a drive 9 cm -> 1.3 cm.
- Recorder: added scan_t, scan_x, scan_y, scan_theta. analyze_ros_run.py scores /scan_odom at its own scan times against ground truth interpolated to those times.
- Runs in turtlebot3_world (robot is still entry 0 = burger). Before contact (run1, first 42 s, 1.0 m): /odom 0.02 cm, EKF 0.02 cm, scan matching 0.76 cm RMSE (2.2 cm after 1 m).
- Problem 2: both run1 and run2 had collisions (wheels slipped). With the /odom guess, scan matching jumped to a 53 deg heading error at the moment of impact (run2) because raw /odom heading was ~40 deg wrong. Fix: guess from /ekf/odom (gyro heading) and reject matches that turn > 15 deg differently from the guess.
- Run3 (collision, fixed): final error /odom 68.6 cm, EKF 69.9 cm, scan matching 2.9 cm; heading RMSE 30.7 / 0.43 / 0.18 deg; 706 matches, 0


## Session 12 - LiDAR scan matching fused into the EKF (29 Nov 2026)
- ekf.py: new update_pose(x, y, theta, R) with wrapped heading innovation. 3 new tests (31 passed).
- src/sim_scan_fusion.py (offline, 20 s): robot stuck with wheels slipping at 0.05 m/s. No scan fusion 100 cm; scan fusion with q_pos 1e-6 27 cm, 1e-4 4.9 cm, 1e-3 2.0 cm, 1e-2 1.2 cm. Normal driving 0.3 cm without scans, ~1.5 cm with (follows scan drift). Chosen q_pos = 1e-3 for the fused EKF.
- ekf_node.py: parameters use_scan, scan_topic, var_scan_xy (2 cm)^2, var_scan_theta (1 deg)^2, q_pos, output_topic, scan_delay_comp. Two copies run together: ekf_node (wheels + gyro, /ekf/odom, also the scan matcher's guess) and ekf_fused (-r __node:=ekf_fused, use_scan, q_pos 0.001, /ekf_fused/odom). Guess from the non-LiDAR copy avoids a feedback loop.
- Finding: scan poses arrive ~100-140 ms late (ICP time). Using them as "now" made the fused EKF lag (run1: 1-2 cm spikes while moving, 0.65 cm vs 0.46 cm for scan matching). Fix: ~1.6 s pose history, measurement moved forward by compose(z, relative(pose_at_scan_time, pose_now)). Offline 0.77 -> 0.33 cm; run3: fused 1.19 cm = scan 1.18 cm, no spikes.
- Recorder: fused_x, fused_y, fused_theta columns. analyze_ros_run.py scores the fused EKF when present.
- Runs (position RMSE, cm; /odom, EKF, scan, fused): run1 clean 0.02/0.03/0.46/0.65; run2 turning (named collision but no contact, renamed) 0.02/0.03/2.96/2.94; run3 clean + delay comp 0.02/0.03/1.18/1.19; run4 (planned collision, no contact) 0.02/0.02/3.34/3.33; run5 reversed into the wall 40.7/35.5/22.5/22.2 (final 62.0/51.3/27.3/28.7).
- Run5: at contact the robot was spun ~260 deg by the wall while the wheels reported no turn; the gyro saw it but the EKF heading lagged 25-35 deg (wheels vs gyro conflict), which misled the scan matcher's guess. Fusion halves the wheel error but a sensor conflict is not detected -> Session 15.
- Session 11 run3 CSV had kept recording after the first scoring; the committed 243.7 s version is now official (scan 2.64 cm / 0.12 deg / final 2.76 cm vs /odom 68.6 cm, EKF 69.9 cm).
- Next: Session 13 - robot_localization baseline.

## Session 13 - robot_localization baseline (29 Nov / 4 Dec 2026)
- Installed ros-jazzy-robot-localization 3.8.4.
- Sensor check: /odom twist covariance all zeros; /imu covariance 4e-8 and frame 'burger/imu_link/tb3_imu' (not in the TF tree, TF has imu_link at -0.032, 0, 0.078); /scan_odom had no covariance. All would bias or break robot_localization.
- New node cov_relay.py: republishes /odom_cov, /imu_cov (frame imu_link), /scan_odom_cov with the same variances as our EKF (vx 1.25e-5, vyaw odom 1.95e-3, gyro 1e-4, scan xy (2 cm)^2, yaw (1 deg)^2).
- New config/robot_localization.yaml: rl_ekf (wheels vx + vyaw, gyro vyaw) and rl_fused (+ scan x, y, yaw, smooth_lagged_data, history 1 s); two_d_mode, publish_tf false, default process noise.
- New launch/estimators.launch.py: bridge, ekf_node, ekf_fused, scan_matcher, cov_relay, rl_ekf, rl_fused in one terminal (4 terminals per run instead of 8). setup.py installs launch/ and config/; package.xml exec_depend robot_localization, ros_gz_bridge, launch_ros.
- Recorder: rl_x..rl_theta, rlf_x..rlf_theta. analyze_ros_run.py scores fused, rl, rlf in one loop.
- Problem: rl_fused gave the same result as rl_ekf (runs 1-2). Cause: scans configured as pose0 (expects PoseWithCovarianceStamped) but published as Odometry; the topic had two types and rl_fused received nothing. Fix: odom1 instead of pose0.
- Run 3 first attempt saved 0 rows (estimators not running); Run 4 first attempt stopped 2 s after contact. Both redone.
- Results, position RMSE cm (ours vs robot_localization): run3 clean wheels+gyro 0.02 vs 0.05, fused 0.54 vs 0.56 (heading 0.08 vs 0.13 deg); run4 wall wheels+gyro 54.8 vs 54.8, fused 50.2 vs 50.8; run2 wall wheels+gyro 23.3 vs 23.3 (rl fused invalid).
- Run4: contact made the robot wobble violently (true heading jumping by 100-180 deg); every method failed (~50 cm), including scan matching.
- Findings: our EKF matches robot_localization within ~0.6 cm on identical inputs; neither detects sensor failure -> Session 15.
- Next: Session 14 - fault injection node.

## Session 14 – Fault injection (4 December 2026)

**Goal:** Make sensors fail on purpose and measure how each estimator copes.

**What was built**
- `src/live_faults.py`: FaultConfig and FaultInjector (wheel bias/noise/dropout/outliers, gyro bias/noise/dropout/outliers, LiDAR dropout/blind sector/noise). Faults are active 10–30 s after the robot first moves.
- `fault_injector` ROS node: /odom → /odom_f, /imu → /imu_f, /scan → /scan_f, plus /fault_active.
- Four scenario files in `config/`: wheel_slip (v bias 0.05 m/s), gyro_bias (0.05 rad/s), scan_dropout, outliers (5% wheel and gyro outliers, seed 1).
- `estimators.launch.py scenario:=<name>` starts the injector and remaps the estimators' inputs.
- gt_recorder logs fault_active; analyze_ros_run.py shades the fault window and adds pos_rmse_fault_m.
- tests/test_live_faults.py: 6 tests (37 total, all pass).

**Results: final position error (cm), straight drive ~1.7–2.0 m**

| Fault | EKF | RL | Scan | EKF fused | RL fused |
|---|---|---|---|---|---|
| Wheel slip | 100.0 | 100.0 | 1.5 | 1.6 | 1.5 |
| Gyro bias | 85.3 | 85.2 | 1.7 | 1.7 | 1.7 |
| Scan dropout | 0.2 | 0.2 | 0.7 | 0.8 | 0.8 (peak 41.6) |
| Outliers | 26.1 | 26.3 | 0.7 | 0.7 | 0.7 |

**Findings**
- Wheel/gyro-only estimators follow the faulty sensor exactly (0.05 m/s × 20 s = 1.0 m; 0.05 rad/s × 20 s = 57° heading).
- LiDAR fusion keeps position at ~1–2 cm while the LiDAR is healthy.
- Our fused EKF trusts the gyro too much for heading: up to 17° off under gyro bias (RL fused < 1°); heading RMSE 3.0° vs 0.6° with outliers.
- RL fused drifted 40 cm sideways during scan dropout; likely cause: vy not fused from the wheels in our RL config.
- No estimator detects a fault → motivates Session 15 (fault-aware EKF).

**Problems:** dropout test expected 1 dropped message but got 2 (first-motion message is inside the window), so the test was corrected; gt_recorder prints a RuntimeError on Ctrl+C after saving (harmless).

## Session 15 – Fault-aware EKF (4 December 2026)

**Goal:** An EKF that detects sensor faults and protects the estimate (main contribution).

**What was built**
- `src/fault_aware_ekf.py`: 7-state EKF [x, y, θ, v, ω, b_g, b_v].
  - Innovation gate (NIS vs chi-square 99.9 %) rejects outliers; wheel speed and wheel turn rate gated separately.
  - Real motion is not rejected: a turn rate accepted at once if wheels and gyro agree; re-sync after too many rejections in a row; rejections only counted as outliers if the sensor returns to the old value.
  - Bias states: gyro bias b_g (from wheels vs gyro), wheel slip b_v (only with LiDAR).
  - Fault flags: wheel/gyro outlier, scan rejected, gyro bias, wheel slip, scan missing.
- `tests/test_fault_aware_ekf.py` (7 tests, 44 total pass); `src/sim_fault_aware.py` offline check.
- `ekf_node.py`: `fault_aware` option + `/…/faults` (Int32); launch: `ekf_fa`, `ekf_fa_fused` (q_pos 1e-4).
- `gt_recorder.py` rewritten (fa, faf, fa_flags, faf_flags; quiet Ctrl+C); analysis: detection report.

**Results: final position error (cm)**

| Run | EKF | FA EKF | EKF fused | FA fused |
|---|---|---|---|---|
| Clean | 0.41 | 0.41 | 1.43 | 1.44 |
| Wheel slip | 100.5 | 100.5 | 1.59 | 1.50 |
| Gyro bias | 83.7 | 0.62 | 1.78 | 1.80 |
| Scan dropout | 0.15 | 0.15 | 1.57 | 1.55 |
| Outliers | 13.6 | 0.63 | 1.47 | 1.45 |

Heading RMSE, gyro bias: EKF 35.7°, FA 0.02°, EKF fused 10.8°, FA fused 0.44°. Outliers: EKF 4.5°, FA 0.01°.
Detection delay: gyro bias 0.66 s, outliers 0.08 s (gyro) / 0.74 s (wheels), scan missing 0.98 s, wheel slip 2.34 s. False alarms: 0 (none in the clean run). Outliers rejected: 53 wheel + 206 gyro = all injected, 0 re-syncs.

**Limitations:** wheel slip not detectable without LiDAR (no other speed sensor); after the slip ends, b_v takes ~2 s to return to 0 (max error 3.9 cm, 1.7 s after the fault).

## Session 16 – Repeated experiments with an auto-driver (4 December 2026)

**Goal:** Replace single hand-driven runs with repeatable, unattended runs and report mean ± std.

**What was built**
- `src/drive_profiles.py`: scripted drives (straight, weave ±30°, 47 s, ~2 m); 6 tests.
- `auto_driver` ROS node: drives the profile on /cmd_vel (Twist or TwistStamped, detected), stops and exits.
- `scripts/run_batch.sh`: Gazebo + estimators + recorder + driver per run, then stops everything; skips finished runs.
- Launch option `seed:=` (different random outliers per repeat).
- `src/summarize_runs.py`: mean ± std tables, detection summary, bar chart.
- Fix: fault-aware EKF bias flags must persist 0.5 s (`bias_hold`) — a 0.04 s false "gyro bias" appeared on the weave test run.

**Batch:** 5 scenarios × 3 repeats (weave), 15 runs in 34 min, 2,431–2,569 rows each.

**Results (mean ± std over 3 repeats)**

| Scenario | EKF final (cm) | FA EKF final (cm) | EKF fused heading (°) | FA fused heading (°) |
|---|---|---|---|---|
| Clean | 0.12 ± 0.12 | 0.15 ± 0.09 | 0.14 | 0.17 |
| Wheel slip | 92.96 ± 0.04 | 92.96 ± 0.03 | 0.39 | 0.44 |
| Gyro bias | 101.17 ± 0.06 | 0.29 ± 0.05 | 9.88 | 0.56 |
| Scan dropout | 0.07 ± 0.03 | 0.13 ± 0.06 | 0.26 | 0.36 |
| Outliers | 20.35 ± 10.70 | 0.18 ± 0.04 | 2.66 | 0.19 |

Detection: 3/3 in every expected case; 0 false alarms in 15 runs. Delay: outliers 0.13 s, scan missing 1.09 ± 0.11 s, gyro bias 1.15 ± 0.01 s, wheel slip (fused) 2.80 ± 0.12 s.

**Costs / limitations:** FA heading on clean weave 0.13° vs 0.02°; FA fused position RMSE in scan dropout 1.83 vs 0.90 cm (likely: wheel-slip state absorbs LiDAR drift and applies it during the gap — to check in Session 17); wheel slip undetectable without LiDAR.

## Session 17 – Combined faults, wall collision, two fixes (4 December 2026)

**Goal:** Test harder cases (two faults at once, a real collision) and fix the weakness found in Session 16.

**Changes**
- Fault-aware EKF: when the LiDAR goes missing, an unconfirmed wheel-slip estimate is reset to 0 (confirmed slip kept). Offline: scan-dropout FA fused 1.26 ± 0.25 → 1.07 ± 0.05 cm.
- New fault configs: gyro_outliers, gyro_dropout, slip_dropout. New drive profile: reverse_wall.
- summarize_runs.py: any scenario name, several expected flags, runs without a fault window.
- Launch: the scan matcher's initial guess now comes from the fault-aware EKF (`guess_topic: /ekf_fa/odom`).
- Tests: 56 pass.

**Batch:** 4 scenarios × 3 repeats (weave), 12 runs in 33 min, + 1 wall run, + gyro_dropout × 3 after the guess fix.

**Results (mean ± std, 3 repeats)**
- Scan dropout (fix check): FA fused RMSE 0.86 ± 0.39 cm vs EKF fused 0.79 ± 0.38 (Session 16: 1.83 vs 0.90).
- Gyro bias + outliers: EKF final 120.55 ± 14.34 cm, FA EKF 0.38 ± 0.11; heading EKF fused 12.56°, FA fused 0.59°.
- Gyro bias + LiDAR gap: FA EKF final 0.34 ± 0.08 cm vs EKF 101.08. With the old scan-matcher guess all LiDAR estimators ended ~101 cm off (ICP lost after the gap); with the guess from the FA EKF: scan 0.80 cm, FA fused RMSE 1.16 cm / 1.48° vs EKF fused 13.94 cm / 23.60°.
- Wheel slip + LiDAR gap: all estimators ~93 cm (expected: no sensor can see the slip).
- Detection: all expected faults 3/3; delays gyro bias 1.15 s, outliers 0.15 s, scan missing ~1 s; 0 false alarms in 15 runs.

**Wall collision (1 run):** robot tipped and spun ~200° against the wall; wheels reported no turning, gyro was right. The FA EKF blamed the gyro ("gyro bias" 31 s) and ended worse (180 cm, 79°) than the EKF (79 cm, 35°). Limitation: the FA EKF uses the wheels as the turn reference, so it cannot tell bad wheels from a biased gyro. Not repeated (chaotic, robot tipped). Future work: let the LiDAR or wheel-speed consistency decide which turn sensor is wrong.

## Session 18 – Analysis: final tables and figures (5 December 2026)

**Goal:** Turn Sessions 14–17 into the final results for the report.

**Built:** `src/make_report_figures.py` → `report/tables/` (final error, heading, detection, headline) and `report/figures/` (fig1 final error without/with LiDAR, fig2 fused heading, fig3 detection delay, fig4 gyro-bias timeline). Uses the latest version per scenario: Session 16 (clean, wheel_slip, gyro_bias, outliers), Session 17 (scan_dropout, gyro_outliers, slip_dropout), Session 17g (gyro_dropout).

**Headline (30 weave runs, 3 per scenario):**
- 42/42 observable faults detected; 0 s false alarms.
- Final error without LiDAR, EKF → FA EKF: gyro bias 101.2 → 0.29 cm; outliers 20.4 → 0.18 cm; gyro bias + outliers 120.6 → 0.38 cm; gyro bias + LiDAR gap 101.1 → 0.66 cm.
- Heading with LiDAR (EKF fused / RL fused / FA fused): gyro bias 9.88 / 0.43 / 0.56°; outliers 2.66 / 0.57 / 0.19°; gyro bias + LiDAR gap 23.60 / 21.83 / 1.48°.
- Detection delay: outliers ~0.14 s, scan missing ~1.0 s, gyro bias ~1.16 s, wheel slip 2.80 s.
- No fault: EKF 0.12 cm, FA EKF 0.15 cm.

**Limitations:** comparable to (not better than) robot_localization fused for gyro bias alone; ~0.13° heading cost while turning; wheel slip during a LiDAR gap not observable (~93 cm for all); wall collision (wrong wheels blamed on the gyro); results combine Session 16 and 17 versions.