"""Nearest LiDAR return inside the vehicle's driving corridor (pure Python)."""
import math


def nearest_in_corridor(angles, ranges, half_width, max_angle,
                        range_min, range_max, near_half_width=None,
                        taper_range=0.75):
    """Return (distance, angle) of the nearest return ahead of the car whose
    sideways offset is within +/-half_width, or (inf, 0.0) if there is none.

    A cone 1 m to the side is not "in the way"; one straight ahead is.
    Close to the car the corridor narrows to `near_half_width` (about the car's
    own half-width plus a little), widening to `half_width` by `taper_range`.
    An obstacle already alongside the car, such as the side of a box being
    passed, then no longer counts as "ahead", so the car is not stopped by
    something it is already clearing.
    """
    best = float('inf')
    best_angle = 0.0
    for a, r in zip(angles, ranges):
        if abs(a) > max_angle:
            continue
        if not (range_min <= r <= range_max):   # skips inf / NaN / out of range
            continue
        if near_half_width is None:
            allowed = half_width
        else:
            allowed = near_half_width + (half_width - near_half_width) * min(
                1.0, r / taper_range)
        if r * math.cos(a) > 0.0 and abs(r * math.sin(a)) <= allowed and r < best:
            best = r
            best_angle = a
    return best, best_angle
