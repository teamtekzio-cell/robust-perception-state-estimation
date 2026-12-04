"""
live_faults.py - Sensor fault models for live (ROS) experiments (Session 14).

Pure Python/NumPy, so the models can be unit-tested; the fault_injector ROS node uses them.

Faults are active only inside a time window [start, end), in seconds of simulation time
after the robot FIRST MOVES (so every run is comparable however long you wait before driving).
Per sensor:
  wheels (v, omega) : bias, extra noise, dropout, outliers
  gyro   (omega)    : bias, extra noise, dropout, outliers
  LiDAR  (ranges)   : dropout (whole scans missing), blind sector (beams set to inf), extra noise
An outlier replaces the reading with reading +/- outlier_size (random sign).
"""
from dataclasses import dataclass

import numpy as np


@dataclass
class FaultConfig:
    start: float = 10.0            # s after the robot first moves
    end: float = 30.0
    odom_v_bias: float = 0.0       # m/s added to the wheel speed (e.g. slip: wheels claim more)
    odom_w_bias: float = 0.0       # rad/s added to the wheel turn rate
    odom_noise_v: float = 0.0      # extra Gaussian noise (std)
    odom_noise_w: float = 0.0
    odom_dropout: bool = False
    odom_outlier_prob: float = 0.0
    odom_outlier_size: float = 0.5     # m/s (applied to v)
    gyro_bias: float = 0.0         # rad/s
    gyro_noise: float = 0.0
    gyro_dropout: bool = False
    gyro_outlier_prob: float = 0.0
    gyro_outlier_size: float = 2.0     # rad/s
    scan_dropout: bool = False
    scan_blind_from_deg: float = 0.0   # beams with angle in [from, to) are set to inf
    scan_blind_to_deg: float = 0.0
    scan_noise: float = 0.0            # m, extra Gaussian noise on valid ranges
    seed: int = 0


class FaultInjector:
    def __init__(self, cfg: FaultConfig):
        self.cfg = cfg
        self.rng = np.random.default_rng(cfg.seed)
        self.t_motion = None           # time the robot first moved
        self.counts = {"odom_changed": 0, "odom_dropped": 0, "odom_outliers": 0,
                       "gyro_changed": 0, "gyro_dropped": 0, "gyro_outliers": 0,
                       "scan_changed": 0, "scan_dropped": 0}

    # ---------- timing ----------
    def notice_motion(self, t, v_true):
        """Call with every wheel message: the window clock starts when the robot first moves."""
        if self.t_motion is None and abs(v_true) > 0.005:
            self.t_motion = t

    def active(self, t):
        if self.t_motion is None:
            return False
        return self.cfg.start <= t - self.t_motion < self.cfg.end

    def _outlier(self, size):
        return size if self.rng.random() < 0.5 else -size

    # ---------- sensors ----------
    def odom(self, t, v, w):
        """Wheel speed and turn rate -> faulty values, or None if the message is dropped."""
        self.notice_motion(t, v)
        if not self.active(t):
            return v, w
        c = self.cfg
        if c.odom_dropout:
            self.counts["odom_dropped"] += 1
            return None
        v = v + c.odom_v_bias + (self.rng.normal(0, c.odom_noise_v) if c.odom_noise_v > 0 else 0.0)
        w = w + c.odom_w_bias + (self.rng.normal(0, c.odom_noise_w) if c.odom_noise_w > 0 else 0.0)
        if c.odom_outlier_prob > 0 and self.rng.random() < c.odom_outlier_prob:
            v += self._outlier(c.odom_outlier_size)
            self.counts["odom_outliers"] += 1
        self.counts["odom_changed"] += 1
        return v, w

    def gyro(self, t, w):
        """Gyro turn rate -> faulty value, or None if the message is dropped."""
        if not self.active(t):
            return w
        c = self.cfg
        if c.gyro_dropout:
            self.counts["gyro_dropped"] += 1
            return None
        w = w + c.gyro_bias + (self.rng.normal(0, c.gyro_noise) if c.gyro_noise > 0 else 0.0)
        if c.gyro_outlier_prob > 0 and self.rng.random() < c.gyro_outlier_prob:
            w += self._outlier(c.gyro_outlier_size)
            self.counts["gyro_outliers"] += 1
        self.counts["gyro_changed"] += 1
        return w

    def scan(self, t, ranges, angle_min, angle_increment):
        """LiDAR ranges -> faulty ranges (new array), or None if the scan is dropped."""
        if not self.active(t):
            return np.asarray(ranges, dtype=float)
        c = self.cfg
        if c.scan_dropout:
            self.counts["scan_dropped"] += 1
            return None
        r = np.asarray(ranges, dtype=float).copy()
        if c.scan_blind_to_deg > c.scan_blind_from_deg:
            angles = np.degrees(angle_min + angle_increment * np.arange(len(r))) % 360.0
            blind = (angles >= c.scan_blind_from_deg % 360.0) & (angles < c.scan_blind_to_deg)
            r[blind] = np.inf
        if c.scan_noise > 0:
            ok = np.isfinite(r)
            r[ok] += self.rng.normal(0, c.scan_noise, ok.sum())
        self.counts["scan_changed"] += 1
        return r