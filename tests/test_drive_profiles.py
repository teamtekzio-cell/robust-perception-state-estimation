"""Tests for drive_profiles.py (Session 16)."""
import math

import pytest

from drive_profiles import IDLE, PROFILES, command, simulate_path, total_time


@pytest.mark.parametrize("profile", PROFILES)
def test_stands_still_first_and_finishes(profile):
    assert command(profile, 0.0) == (0.0, 0.0)
    assert command(profile, IDLE - 0.01) == (0.0, 0.0)
    assert command(profile, total_time() + 0.01) is None


@pytest.mark.parametrize("profile", PROFILES)
def test_drive_is_long_enough_for_the_fault_window(profile):
    # faults are active 10-30 s after the first motion; the robot must still be moving at 31 s
    v, _ = command(profile, IDLE + 31.0)
    assert abs(v) > 0.04


def test_weave_ends_facing_forward_and_stays_near_the_line():
    path = simulate_path("weave")
    x, y, th = path[-1]
    assert x == pytest.approx(1.95, abs=0.1)
    assert abs(math.degrees(th)) < 1.0
    assert max(abs(p[1]) for p in path) < 0.2          # never more than 20 cm off the line
    assert max(abs(math.degrees(p[2])) for p in path) < 31.0


def test_unknown_profile_is_refused():
    with pytest.raises(ValueError):
        command("zigzag", 0.0)


def test_reverse_wall_drives_straight_backwards():
    v, w = command("reverse_wall", IDLE + 10.0)
    assert v == pytest.approx(-0.05) and w == 0.0
