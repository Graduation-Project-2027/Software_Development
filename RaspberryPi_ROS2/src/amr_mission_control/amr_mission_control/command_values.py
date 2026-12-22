"""Checked numbers out of GUI / fleet JSON commands (no ROS imports, so it can be tested anywhere).

json.loads accepts NaN and Infinity, and a field can be missing, null or a string. Every number
that ends up in a motion, lift or Nav2 command goes through number(), which raises BadCommand
instead of letting a NaN through (min()/max() do not catch NaN: min(0.5, nan) is 0.5).
"""
import math


class BadCommand(ValueError):
    pass


def number(cmd, key, default=None, lo=None, hi=None):
    """cmd[key] as a finite float, clamped to [lo, hi]. Missing -> default (if given)."""
    value = cmd.get(key, default)
    if value is None:
        raise BadCommand(f"'{key}' is missing")
    if isinstance(value, bool):
        raise BadCommand(f"'{key}' must be a number, not {value!r}")
    try:
        value = float(value)
    except (TypeError, ValueError):
        raise BadCommand(f"'{key}' must be a number, not {value!r}") from None
    if not math.isfinite(value):
        raise BadCommand(f"'{key}' must be a finite number, not {value}")
    if lo is not None:
        value = max(lo, value)
    if hi is not None:
        value = min(hi, value)
    return value


def site(obj, what):
    """A GUI location {x, y, yaw?, ...} as a copy with x, y, yaw finite floats.

    Racks, drop zones, the dock and task ends go into rack obstacles, Nav2 goals and the
    closed-loop drives; a NaN there would become a NaN wheel speed. A missing or null yaw is 0.
    """
    if not isinstance(obj, dict):
        raise BadCommand(f"{what} must be an object")
    out = dict(obj)
    try:
        out["x"] = number(obj, "x")
        out["y"] = number(obj, "y")
        out["yaw"] = number(obj, "yaw", 0.0) if obj.get("yaw") is not None else 0.0
    except BadCommand as e:
        raise BadCommand(f"{what}: {e}") from None
    return out
