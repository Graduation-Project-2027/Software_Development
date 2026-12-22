"""Where a robot is on the lane curve it follows (no ROS imports, so it can be tested anywhere).

The controller follows a lane curve without the planner, so nothing would publish /plan. The
mission manager publishes what is left of the curve there itself: fleet traffic control
(fleet_server.py) reserves the next metres of it, and the GUI draws it.
"""
import math

SEARCH_AHEAD = 2.0      # m past the last known spot that are searched for the robot
ON_CURVE = 0.2          # m off the curve that still counts as being on it


def progress_index(pts, x, y, start=0):
    """Index of the point of pts closest to (x, y), searched from start up to SEARCH_AHEAD
    further on. Never goes back, and never jumps to a later part of a route that crosses or
    returns to the same spot (a loop starts and ends in one place)."""
    best, best_d, along = start, math.inf, 0.0
    for i in range(start, len(pts)):
        if i > start:
            along += math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1])
            if along > SEARCH_AHEAD:
                break
        d = math.hypot(pts[i][0] - x, pts[i][1] - y)
        if d < best_d:
            best, best_d = i, d
    return best


def resume(pts, x, y, k, back=13.0, step=0.1):
    """(route, index) to go on from after a fleet hold at index k. A back-off may have taken the
    robot up to `back` metres back along its route: then from there, so the stretch in between
    is driven along the lane, and claimed, instead of cut across. The spot closest to k counts,
    as a route may have passed the same place before. A robot that is off the route (backed off
    past its start or into another lane) first gets points on the way back to it."""
    k = _resume_index(pts, x, y, k, back)
    gap = math.hypot(pts[k][0] - x, pts[k][1] - y)
    if gap < ON_CURVE:
        return pts, k
    n = int(math.ceil(gap / step))
    way = [(x + (pts[k][0] - x) * i / n, y + (pts[k][1] - y) * i / n) for i in range(n)]
    return pts[:k] + way + pts[k:], k


def _resume_index(pts, x, y, k, back):
    def off(i):
        return math.hypot(pts[i][0] - x, pts[i][1] - y)

    ahead = progress_index(pts, x, y, k)
    if off(ahead) < ON_CURVE:
        return ahead
    best, along = ahead, 0.0
    for i in range(k - 1, -1, -1):
        along += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
        if along > back or (off(best) < ON_CURVE and off(i) > off(best)):
            break
        if off(i) < off(best):
            best = i
    return best
