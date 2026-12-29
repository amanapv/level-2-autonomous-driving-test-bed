"""Pick a steering target angle from a 2D LiDAR scan (pure Python, no ROS)."""
import math


def find_free_runs(angles, ranges, free_distance, inflate_half_width=0.0):
    """Return contiguous runs of beams that are free, as (start, end) angles.

    A beam is blocked if its range is <= free_distance. Each blocked beam also
    blocks its neighbours within the angle the vehicle's half-width subtends at
    that range (inflate_half_width), so a gap must be wide enough for the car,
    not just for a thin line. `angles` must be in ascending order.
    """
    n = len(angles)
    if n == 0:
        return []
    inc = (angles[1] - angles[0]) if n > 1 else 0.0
    blocked = [r <= free_distance for r in ranges]
    if inflate_half_width > 0.0 and inc > 0.0:
        base = list(blocked)
        for i, hit in enumerate(base):
            if not hit:
                continue
            d = math.asin(min(1.0, inflate_half_width / max(ranges[i], 1e-3)))
            k = int(math.ceil(d / inc))
            for j in range(max(0, i - k), min(n, i + k + 1)):
                blocked[j] = True

    runs = []
    start = None
    for i, b in enumerate(blocked):
        if not b:
            if start is None:
                start = i
        elif start is not None:
            runs.append((angles[start] - inc / 2, angles[i - 1] + inc / 2))
            start = None
    if start is not None:
        runs.append((angles[start] - inc / 2, angles[-1] + inc / 2))
    return runs


def choose_target_angle(angles, ranges, free_distance, min_free_width,
                        edge_margin, prev_side=0, tie_band=math.radians(5.0),
                        inflate_half_width=0.0):
    """Choose the angle to steer toward, or None if no free gap exists.

    Prefers the free gap needing the smallest turn, aims just inside its
    nearer edge (edge_margin) instead of its far centre, and on a near-tie
    keeps the previous side (prev_side = +1 left, -1 right, 0 none) so the
    car does not flip between left and right.
    """
    runs = find_free_runs(angles, ranges, free_distance, inflate_half_width)
    if not runs:
        return None

    wide = [r for r in runs if (r[1] - r[0]) >= min_free_width]
    if not wide:
        widest = max(runs, key=lambda r: r[1] - r[0])
        if (widest[1] - widest[0]) < min_free_width / 2:
            return None                      # even the best gap is too narrow
        wide = [widest]

    def target(run):
        lo, hi = run
        if lo <= 0.0 <= hi:
            return 0.0                       # straight ahead is already free
        if lo > 0.0:                         # gap on the left
            return min((lo + hi) / 2, lo + edge_margin)
        return max((lo + hi) / 2, hi - edge_margin)   # gap on the right

    targets = [target(r) for r in wide]
    best = min(abs(t) for t in targets)
    near = [t for t in targets if abs(t) - best <= tie_band]
    if len(near) > 1 and prev_side != 0:
        same_side = [t for t in near if t * prev_side > 0]
        if same_side:
            return min(same_side, key=abs)
    return min(near, key=lambda t: (abs(t), -t))   # tie -> left
