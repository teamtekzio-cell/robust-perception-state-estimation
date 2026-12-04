"""
drive_profiles.py - Scripted drives for repeatable experiments (Session 16).

A profile turns "seconds since the driver started" into a speed command (v, omega).
It returns None when the drive is finished. Every run with the same profile drives the
same path, so results from different runs and scenarios can be compared and averaged.

Both profiles: wait IDLE s (filters settle), speed up gently over RAMP s, drive DRIVE s
at SPEED m/s, slow down over RAMP s, then stop. The fault window (10-30 s after the first
motion) is always inside the drive.

  straight  a straight line (as in Sessions 14-15)                   ~2.0 m
  weave     gentle weave: heading follows -H sin(2 pi tau / T), so omega = -A cos(2 pi tau / T)
            (A = 2 pi H / T). Two full periods during the drive, so it ends facing forward.
            Heading swings +-30 deg; the path dips at most ~0.2 m to one side (-y) and comes
            back, so turns are tested without going near the pillars.
  reverse_wall  (Session 17) straight BACKWARDS at the same speed. From the TurtleBot3 world
            start the robot reaches the wall behind it after a short way and keeps pushing:
            the wheels turn but the robot does not move - a real, unplanned wheel slip.
"""
import math

IDLE = 3.0          # s, standing still at the start
RAMP = 2.0          # s, speeding up / slowing down
DRIVE = 40.0        # s, at full speed (fault window 10-30 s is inside)
SPEED = 0.05        # m/s, as with teleop (w pressed 5 times)
WEAVE_A = 0.15      # rad/s, peak turn rate of the weave (heading swing +-30 deg)
WEAVE_T = 22.0      # s, one weave; DRIVE + 2 RAMP = 44 s = exactly two weaves

PROFILES = ("straight", "weave", "reverse_wall")


def total_time():
    return IDLE + DRIVE + 2 * RAMP


def command(profile, t):
    """(v, omega) to send t seconds after the driver started, or None when finished."""
    if profile not in PROFILES:
        raise ValueError(f"unknown profile {profile!r}, use one of {PROFILES}")
    if t < IDLE:
        return 0.0, 0.0
    tau = t - IDLE                                   # time since starting to move
    end = DRIVE + 2 * RAMP
    if tau >= end:
        return None
    scale = min(1.0, tau / RAMP, (end - tau) / RAMP)  # 0 -> 1 -> 0 (gentle start and stop)
    v = SPEED * scale
    if profile == "reverse_wall":
        v = -v
    w = 0.0
    if profile == "weave":
        # not scaled by the ramp: the heading must follow -H sin(...) exactly to end at 0
        w = -WEAVE_A * math.cos(2 * math.pi * tau / WEAVE_T)
    return v, w


def simulate_path(profile, dt=0.01):
    """Ideal path of a profile (for tests and for checking it stays clear of obstacles)."""
    x = y = th = 0.0
    t, path = 0.0, [(0.0, 0.0, 0.0)]
    while True:
        cmd = command(profile, t)
        if cmd is None:
            return path
        v, w = cmd
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        path.append((x, y, th))
        t += dt
