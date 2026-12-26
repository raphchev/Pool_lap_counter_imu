"""Turn detection from 6-axis IMU data, independent of how the IMU is mounted.

For each sliding window the gyro samples are chained into one net rotation, so
back-and-forth motion cancels. A turn is a large net rotation about the vertical.
The firmware does the same in turn_detector.h: keep the two in step.
"""
import numpy as np

WINDOW_S = 3.0      # long enough to contain a whole turn
MIN_ANGLE = 140.0   # net rotation, degrees (the maximum possible is 180)
MIN_VERTICAL = 0.7  # |cos| between rotation axis and gravity: within 45 deg of vertical
MIN_GAP_S = 5.0     # between two turns; a pool length takes longer than this
GRAVITY_S = 0.5     # averaging time for the gravity direction


def _qmul(a, b):
    w, v = a[:, :1], a[:, 1:]
    x, u = b[:, :1], b[:, 1:]
    return np.hstack([w * x - (v * u).sum(1, keepdims=True), w * u + x * v + np.cross(v, u)])


def _gyro_offset(gyr, n):
    """Mean of the quietest second, or zero if the IMU was never at rest."""
    if len(gyr) < n:
        return np.zeros(3)
    blocks = gyr[:len(gyr) // n * n].reshape(-1, n, 3)
    spread = blocks.std(axis=1).max(axis=1)
    best = spread.argmin()
    offset = blocks[best].mean(axis=0)
    return offset if spread[best] < 1 and np.abs(offset).max() < 5 else np.zeros(3)


def net_rotation(t, acc, gyr):
    """Return window centre times (s), net rotation (deg) and |axis . gravity|."""
    empty = np.array([])
    if len(t) < 2:
        return empty, empty, empty
    period = np.median(np.diff(t))
    n = round(WINDOW_S / period)
    count = len(t) - n + 1
    if count < 1:
        return empty, empty, empty

    # One small rotation quaternion per sample.
    rot = np.radians(gyr - _gyro_offset(gyr, round(1 / period))) * period
    angle = np.linalg.norm(rot, axis=1, keepdims=True)
    power = np.hstack([np.cos(angle / 2), rot / 2 * np.sinc(angle / 2 / np.pi)])

    # Product of n consecutive quaternions from every start, by repeated doubling.
    q, done, size = None, 0, 1
    while True:
        if n & size:
            q = power[:count] if q is None else _qmul(q, power[done:done + count])
            done += size
        if done == n:
            break
        power = _qmul(power[:-size], power[size:])
        size *= 2

    v = np.linalg.norm(q[:, 1:], axis=1)
    net = np.degrees(2 * np.arctan2(v, np.abs(q[:, 0])))
    k = min(round(GRAVITY_S / period), len(t))
    pad = np.pad(acc, ((k // 2, k - 1 - k // 2), (0, 0)), mode="edge")
    down = np.stack([np.convolve(pad[:, i], np.ones(k) / k, "valid") for i in range(3)], axis=1)[:count]
    vertical = np.abs((q[:, 1:] * down).sum(1)) / np.maximum(v * np.linalg.norm(down, axis=1), 1e-9)
    return t[:count] + (n - 1) * period / 2, net, vertical


def find_turns(tc, net, vertical):
    """Times of detected turns: the middle of each stretch above MIN_ANGLE.

    The axis is judged by its median over the stretch, as body roll makes it wobble."""
    ok = np.concatenate([[False], net >= MIN_ANGLE, [False]])
    edges = np.flatnonzero(ok[1:] != ok[:-1])
    turns = []
    for start, end in zip(edges[::2], edges[1::2]):
        if np.median(vertical[start:end]) < MIN_VERTICAL:
            continue
        mid = (tc[start] + tc[end - 1]) / 2
        if not turns or mid - turns[-1] >= MIN_GAP_S:
            turns.append(mid)
    return turns
