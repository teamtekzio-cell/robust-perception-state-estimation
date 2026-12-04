"""
fault_aware_ekf.py - Fault-aware EKF (Session 15, the main contribution).

Same inputs and the same public methods as ekf.py (predict, update_odometry, update_gyro,
update_pose), so the ROS node can use either. Three additions make it robust to the faults
of Session 14:

1. Innovation gate (outliers)
   Before each update, measure how surprising the reading is compared with the prediction:
       d2 = y^T S^-1 y      (normalised innovation squared, "NIS")
   If d2 is above the chi-square 99.9 % limit for that many values, the reading is rejected.
   A real, sudden change of motion (starting a turn) also surprises the filter, so:
     - turn rate has two sensors (wheels and gyro): a rejected turn rate is accepted at once
       if the OTHER sensor's latest reading agrees with it (two sensors outvote the prediction);
     - after too many rejections in a row the filter assumes IT is wrong, not the sensor:
       it inflates its own uncertainty and accepts the reading (re-sync), so it can never lock
       out a sensor for ever.
   Rejections only count as outliers when the sensor then agrees with the filter again
   (an isolated bad reading). Rejections ended by agreement or re-sync were real motion.

2. Bias states (slow faults: gyro bias, wheel slip)
   The state gets two extra values:
       b_g : gyro bias        (gyro reads omega + b_g)
       b_v : wheel speed bias (wheels read v + b_v; e.g. slip, or spinning against a wall)
   They are allowed to change slowly (random walk). When two sensors keep disagreeing, the
   filter explains the difference with a bias instead of averaging the error into the pose.
   b_g is observable from wheels vs gyro; b_v needs an independent position (LiDAR), so it is
   only estimated when estimate_wheel_bias=True.

3. Fault flags
   A bias is reported as a fault when it is both large and clearly non-zero
   (|b| > min size and |b| > 3 sigma) for at least bias_hold seconds in a row (Session 16:
   short blips while turning are not faults). Rejections and missing scans are also reported.

State  s = [x, y, theta, v, omega, b_g, b_v]
"""
import numpy as np

from robot_model import wrap_angle

X, Y, TH, V, W, BG, BV = 0, 1, 2, 3, 4, 5, 6
N = 7

# Chi-square 99.9 % limits for 1, 2, 3 measured values
CHI2_999 = {1: 10.83, 2: 13.82, 3: 16.27}

# Fault flag bits (published as one integer)
F_ODOM_OUTLIER = 1      # a wheel reading was rejected in the last second
F_GYRO_OUTLIER = 2      # a gyro reading was rejected in the last second
F_SCAN_REJECTED = 4     # a LiDAR pose was rejected in the last second
F_GYRO_BIAS = 8         # gyro bias detected
F_WHEEL_BIAS = 16       # wheel speed bias (slip) detected
F_SCAN_MISSING = 32     # no LiDAR pose for longer than scan_timeout


class FaultAwareEKF:
    def __init__(self, q_pos=1e-6, q_theta=1e-6, q_v=0.05, q_omega=0.5,
                 q_bg=1e-5, q_bv=1e-4, estimate_wheel_bias=False,
                 gate=True, max_rejects=(10, 40, 5),
                 bias_min=(0.01, 0.01), bias_hold=0.5, scan_timeout=1.0):
        self.s = np.zeros(N)
        self.P = np.eye(N) * 1e-6
        self.P[BG, BG] = 1e-4                      # gyro bias unknown at start (~0.01 rad/s)
        self.P[BV, BV] = 1e-4 if estimate_wheel_bias else 0.0
        self.q = np.array([q_pos, q_pos, q_theta, q_v, q_omega, q_bg,
                           q_bv if estimate_wheel_bias else 0.0])
        self.gate = gate
        # readings in a row before re-sync: wheels (50 Hz), gyro (200 Hz), LiDAR (10 Hz);
        # about 0.2 s for wheels and gyro, 0.5 s for the LiDAR
        self.max_rejects = {"wheel_v": max_rejects[0], "wheel_w": max_rejects[0],
                            "gyro": max_rejects[1], "scan": max_rejects[2]}
        self.bias_min_g, self.bias_min_v = bias_min
        self.scan_timeout = scan_timeout
        self.bias_hold = bias_hold
        self.bias_since = {F_GYRO_BIAS: None, F_WHEEL_BIAS: None}   # when the condition began
        self.n_bv_resets = 0
        self.scan_gap_handled = False   # Session 17: wheel-slip estimate reset once per LiDAR gap
        self.estimate_wheel_bias = estimate_wheel_bias
        # bookkeeping
        self.t = 0.0                               # filter time (sum of dt)
        names = ("wheel_v", "wheel_w", "gyro", "scan")
        self.rejects_in_row = dict.fromkeys(names, 0)
        self.pending = dict.fromkeys(names, 0)       # rejected, not yet confirmed as outliers
        self.n_rejected = dict.fromkeys(names, 0)    # confirmed outliers
        self.n_resync = dict.fromkeys(names, 0)
        self.last_reject_t = dict.fromkeys(names, -1e9)
        self.last_nis = dict.fromkeys(names, 0.0)
        self.rej_z = {}                              # first rejected reading of a run ...
        self.rej_pred = {}                           # ... and what the filter expected then
        self.last_scan_t = None
        self.last_w = {"wheel_w": None, "gyro": None}   # latest turn rate from each sensor
        self.var_w = {"wheel_w": None, "gyro": None}

    # ---------------- PREDICT ----------------
    def predict(self, dt):
        x, y, th, v, w = self.s[:5]
        self.s[X] = x + v * np.cos(th) * dt
        self.s[Y] = y + v * np.sin(th) * dt
        self.s[TH] = wrap_angle(th + w * dt)
        # v, omega and both biases are assumed constant over one small step
        F = np.eye(N)
        F[X, TH] = -v * np.sin(th) * dt
        F[X, V] = np.cos(th) * dt
        F[Y, TH] = v * np.cos(th) * dt
        F[Y, V] = np.sin(th) * dt
        F[TH, W] = dt
        self.P = F @ self.P @ F.T + np.diag(self.q * dt)
        self.t += dt
        self._track_bias()
        self._handle_scan_gap()

    # ---------------- UPDATE with gate ----------------
    def _update(self, sensor, y, H, R, confirmed=False):
        """Gated update. y = innovation (already wrapped). Returns True if the reading was used.

        confirmed=True: another sensor agrees with this reading, so it is real motion.
        """
        S = H @ self.P @ H.T + R
        nis = float(y @ np.linalg.solve(S, y))
        self.last_nis[sensor] = nis
        if self.gate and nis > CHI2_999[len(y)]:
            self.rejects_in_row[sensor] += 1
            if not confirmed and self.rejects_in_row[sensor] <= self.max_rejects[sensor]:
                if self.pending[sensor] == 0:
                    z_pred = H @ self.s
                    self.rej_z[sensor], self.rej_pred[sensor] = z_pred + y, z_pred
                self.pending[sensor] += 1          # an outlier, unless the change turns out real
                return False
            # Real change (other sensor agrees) or too many in a row (the filter is probably
            # the one that is wrong). Re-sync: make the filter unsure about the measured
            # values, then accept the reading. The earlier rejections were not outliers.
            self.P = self.P + H.T @ np.diag(y ** 2) @ H
            S = H @ self.P @ H.T + R
            self.n_resync[sensor] += 1
            self.pending[sensor] = 0
            if confirmed:                           # the other turn-rate sensor was right too
                other = "gyro" if sensor == "wheel_w" else "wheel_w"
                self.pending[other] = 0
        elif self.pending[sensor]:
            # Accepted again after some rejections. If the reading went BACK to what was expected
            # before, the rejected ones were isolated outliers. If it stayed at the new value,
            # the change was real (the filter's uncertainty simply grew enough to accept it).
            z = H @ self.s + y
            if np.linalg.norm(z - self.rej_pred[sensor]) < np.linalg.norm(z - self.rej_z[sensor]):
                self.n_rejected[sensor] += self.pending[sensor]
                self.last_reject_t[sensor] = self.t
            self.pending[sensor] = 0
        self.rejects_in_row[sensor] = 0
        K = self.P @ H.T @ np.linalg.inv(S)
        self.s = self.s + K @ y
        self.s[TH] = wrap_angle(self.s[TH])
        I_KH = np.eye(N) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T     # Joseph form: stays symmetric
        return True

    def update_odometry(self, v_meas, omega_meas, R):
        """Wheels measure speed + wheel bias, and the true turn rate.

        Done as two single-value updates (same result, R is diagonal) so that each value has its
        own gate: an outlier in the speed must not throw away a good turn rate, and vice versa.
        """
        H = np.zeros((1, N)); H[0, V] = 1; H[0, BV] = 1
        ok_v = self._update("wheel_v", np.array([v_meas]) - H @ self.s, H, R[:1, :1])
        H = np.zeros((1, N)); H[0, W] = 1
        ok_w = self._update("wheel_w", np.array([omega_meas]) - H @ self.s, H, R[1:, 1:],
                            self._agrees("wheel_w", omega_meas, R[1, 1]))
        self.last_w["wheel_w"], self.var_w["wheel_w"] = omega_meas, R[1, 1]
        return ok_v and ok_w

    def update_gyro(self, omega_meas, R):
        """Gyro measures turn rate + gyro bias."""
        H = np.zeros((1, N)); H[0, W] = 1; H[0, BG] = 1
        y = np.array([omega_meas]) - H @ self.s
        w_true = omega_meas - self.s[BG]
        ok = self._update("gyro", y, H, R, self._agrees("gyro", w_true, R[0, 0]))
        self.last_w["gyro"], self.var_w["gyro"] = w_true, R[0, 0]
        return ok

    def _agrees(self, sensor, w, var):
        """Does the other turn-rate sensor's latest reading agree with this one (3 sigma)?"""
        other = "gyro" if sensor == "wheel_w" else "wheel_w"
        if self.last_w[other] is None:
            return False
        return abs(w - self.last_w[other]) < 3 * np.sqrt(var + self.var_w[other])

    def update_pose(self, x_meas, y_meas, theta_meas, R):
        """LiDAR scan-matching pose [x, y, theta]."""
        H = np.zeros((3, N)); H[0, X] = 1; H[1, Y] = 1; H[2, TH] = 1
        y = np.array([x_meas - self.s[X], y_meas - self.s[Y],
                      wrap_angle(theta_meas - self.s[TH])])
        self.last_scan_t = self.t
        self.scan_gap_handled = False
        return self._update("scan", y, H, R)

    # ---------------- FAULT REPORT ----------------
    def flags(self):
        f = 0
        recent = lambda k: self.t - self.last_reject_t[k] < 1.0
        if recent("wheel_v") or recent("wheel_w"):
            f |= F_ODOM_OUTLIER
        if recent("gyro"):
            f |= F_GYRO_OUTLIER
        if recent("scan"):
            f |= F_SCAN_REJECTED
        for bit in (F_GYRO_BIAS, F_WHEEL_BIAS):
            since = self.bias_since[bit]
            if since is not None and self.t - since >= self.bias_hold:
                f |= bit
        if self.estimate_wheel_bias:
            if self.last_scan_t is not None and self.t - self.last_scan_t > self.scan_timeout:
                f |= F_SCAN_MISSING
        return f


    def _handle_scan_gap(self):
        """Session 17: when the LiDAR goes missing, drop an unconfirmed wheel-slip estimate.

        Without the LiDAR, b_v cannot be checked any more. A small b_v that was never reported
        as a fault is mostly noise and the LiDAR's own drift; applying it to the wheels for the
        whole gap makes the position drift. So it is set back to 0 (its uncertainty is kept).
        A confirmed wheel slip (flag already raised) is real and is kept.
        """
        if (not self.estimate_wheel_bias or self.scan_gap_handled or self.last_scan_t is None
                or self.t - self.last_scan_t <= self.scan_timeout):
            return
        confirmed = (self.bias_since[F_WHEEL_BIAS] is not None
                     and self.t - self.bias_since[F_WHEEL_BIAS] >= self.bias_hold)
        if not confirmed:
            self.s[BV] = 0.0
            self.n_bv_resets += 1
        self.scan_gap_handled = True

    def _track_bias(self):
        """Called every predict: remember since when each bias has looked like a fault."""
        bg, sg = self.s[BG], np.sqrt(self.P[BG, BG])
        bv, sv = self.s[BV], np.sqrt(self.P[BV, BV])
        looks_faulty = {
            F_GYRO_BIAS: abs(bg) > self.bias_min_g and abs(bg) > 3 * sg,
            F_WHEEL_BIAS: self.estimate_wheel_bias and abs(bv) > self.bias_min_v and abs(bv) > 3 * sv,
        }
        for bit, faulty in looks_faulty.items():
            if not faulty:
                self.bias_since[bit] = None
            elif self.bias_since[bit] is None:
                self.bias_since[bit] = self.t


def describe(flags):
    names = [(F_ODOM_OUTLIER, "wheel outlier"), (F_GYRO_OUTLIER, "gyro outlier"),
             (F_SCAN_REJECTED, "scan rejected"), (F_GYRO_BIAS, "GYRO BIAS"),
             (F_WHEEL_BIAS, "WHEEL SLIP"), (F_SCAN_MISSING, "scan missing")]
    return ", ".join(n for b, n in names if flags & b) or "ok"
