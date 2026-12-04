# Headline results (Sessions 16-17, weave drive, 3 runs per scenario)

- Gyro bias, filters without LiDAR: EKF 101.2 cm -> fault-aware EKF 0.29 cm final error (350x smaller)
- Outliers, filters without LiDAR: EKF 20.4 cm -> fault-aware EKF 0.18 cm final error (111x smaller)
- Gyro bias + outliers, filters without LiDAR: EKF 120.6 cm -> fault-aware EKF 0.38 cm final error (320x smaller)
- Gyro bias + LiDAR dropout, filters without LiDAR: EKF 101.1 cm -> fault-aware EKF 0.66 cm final error (154x smaller)
- Gyro bias, filters with LiDAR: heading RMSE EKF fused 9.88 deg, robot_localization fused 0.43 deg, fault-aware fused 0.56 deg
- Outliers, filters with LiDAR: heading RMSE EKF fused 2.66 deg, robot_localization fused 0.57 deg, fault-aware fused 0.19 deg
- Gyro bias + LiDAR dropout, filters with LiDAR: heading RMSE EKF fused 23.60 deg, robot_localization fused 21.83 deg, fault-aware fused 1.48 deg
- Detection: 42/42 expected fault reports (observable faults, both fault-aware filters)
- False alarms: 0.0 s in total over all scenarios
- No fault: EKF 0.12 cm, fault-aware EKF 0.15 cm (no cost when nothing is wrong)
- Limitation: wheel slip during a LiDAR dropout: every estimator ends 93-93 cm off (no sensor can observe it)
