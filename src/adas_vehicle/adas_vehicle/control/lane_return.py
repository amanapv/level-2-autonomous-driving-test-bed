"""Lane-return steering (pure Python): Stanley law toward a lane centre line,
plus a check that the intended direction is not blocked by an obstacle."""
import math


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def stanley_direction(y, yaw, speed, lane_y, k, soft_speed, lane_yaw=0.0):
    """Desired travel direction relative to the car's heading (rad, +left).

    Equals the Stanley steering law: heading error plus a cross-track term.
    Returns (direction, cross_track_error, heading_error).
    """
    e = y - lane_y                      # + means the car is left of the lane
    heading_err = wrap(lane_yaw - yaw)
    direction = heading_err + math.atan2(-k * e, speed + soft_speed)
    return direction, e, heading_err


def lane_steering(y, yaw, speed, lane_y, wheelbase, time_constant,
                  position_rate, max_approach, max_steer, min_speed=1.0):
    """Gentle lane-return steering, built to stay stable when the heading and
    position readings are delayed.

    Outer loop: aim at a small approach angle toward the lane (proportional to
    the sideways error, capped at max_approach). Inner loop: steer so the
    heading closes on that aim with time constant `time_constant`. The inner
    gain is scaled by 1/speed, because a fast car turns faster per unit of
    steering, so a fixed gain would become unstable at speed.

    Returns (steer, direction, cross_track_error, heading_error_to_lane):
    `direction` is the desired heading change relative to the car (rad, +left).
    """
    e = y - lane_y                              # + means left of the lane
    v = max(speed, min_speed)
    approach = max(-max_approach, min(max_approach,
                                      -(position_rate / v) * e))
    direction = wrap(approach - yaw)
    steer = (wheelbase / (v * time_constant)) * direction
    steer = max(-max_steer, min(max_steer, steer))
    return steer, direction, e, wrap(-yaw)


def speed_limit_for_heading(heading_error, v_max, v_min, start, full):
    """Speed cap that tightens as the car points further away from the lane.

    No cap (v_max) while |heading_error| <= start; falls linearly to v_min at
    |heading_error| >= full (angles in rad). Keeps the car from racing away
    from the lane centre while it is still turning back toward it.
    """
    h = abs(heading_error)
    if h <= start:
        return v_max
    if h >= full:
        return v_min
    return v_max - (v_max - v_min) * (h - start) / (full - start)


def direction_clear(angles, ranges, direction, lookahead, half_width,
                    margin, range_min):
    """True if nothing within `lookahead` blocks the given direction.

    A return blocks it if it lies within `margin` plus the angle the vehicle's
    half-width subtends at that range, on either side of the direction.
    """
    for a, r in zip(angles, ranges):
        if not (range_min <= r <= lookahead):     # also skips inf / NaN
            continue
        spread = margin + math.asin(min(1.0, half_width / r))
        if abs(wrap(a - direction)) <= spread:
            return False
    return True
