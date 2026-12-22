import numpy as np

from vortex_autonomy.geometry import Pose
from vortex_autonomy.path_reference import PathReference, SmoothReference


def test_keeps_moving_and_stops_at_the_end():
    p, dt, v = PathReference(), 0.05, []
    p.start([(4, 0, 1), (6, 1, 1), (8, 1, 1)], (0, 0, 1))
    at = p.at
    for _ in range(1200):
        new = p.step(dt, p.at)
        v.append(np.linalg.norm(new - at) / dt)
        at = new
    assert np.allclose(at, (8, 1, 1), atol=0.01)
    assert v[-1] == 0
    assert max(v) < 0.301
    moving = v[60 : v.index(0.0, 60)]
    assert min(moving[:-60]) > 0.2  # no stop at the corners
    assert len(moving) * dt < 35


def test_waits_for_the_vehicle():
    p = PathReference()
    p.start([(10, 0, 0)], (0, 0, 0))
    for _ in range(2000):
        p.step(0.05, np.zeros(3))
    assert p.at[0] < 1.3


def test_new_path_keeps_the_speed():
    p = PathReference()
    p.start([(5, 0, 0)], (0, 0, 0))
    for _ in range(100):
        p.step(0.05, p.at)
    x, v = p.at.copy(), p.v
    p.start([(9, 0, 0)], (0, 0, 0))
    assert np.allclose(p.at, x)
    assert abs(p.v - v) < 1e-9


def test_smooth_reference_velocity_matches_its_motion():
    r = SmoothReference()
    r.start([Pose(3, 0, 1, 0.0), Pose(3, 3, 1, 1.5)], Pose(0, 0, 1, 0.0))
    for k in range(1500):
        p, yaw = r.p.copy(), r.yaw
        r.step(0.02, r.p)
        assert np.allclose((r.p - p) / 0.02, r.vel, atol=0.02)
        assert abs(r.yaw_vel) < 0.36
        if k == 1000:
            assert abs(yaw) > 0.5
    assert np.allclose(r.p, (3, 3, 1), atol=0.02)
    assert abs(r.yaw - 1.5) < 0.02


def test_slows_beside_the_line_but_never_stops():
    def far(side):
        p = PathReference()
        p.start([(50, 0, 0)], (0, 0, 0))
        for _ in range(400):
            p.step(0.05, p.at + np.array([0, side, 0]))
        return p.at[0]

    assert far(0.1) > 4.5
    assert 0.5 < far(0.35) < 1.5
