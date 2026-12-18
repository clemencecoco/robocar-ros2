"""One priority arbiter for all of the Batmobile's drive commands.

Pure Python (no ROS imports), so the logic can be unit tested on a laptop.

Built on Team 4's three per-feature arbiters (cmd_arbiter.py,
cmd_arbiter_lidar.py, cmd_arbiter_color.py in final_project_batmobile).
Each of those chose between /constant_cmd and one detector. This class keeps
their hold times and override styles and merges them into one priority order:

    base watchdog > stop sign > LiDAR > color > base command

and adds speed clamps and an acceleration limit on the final output.
"""
from dataclasses import dataclass
from enum import Enum


@dataclass(frozen=True)
class Twist2D:
    linear: float = 0.0   # m/s, Twist.linear.x
    angular: float = 0.0  # rad/s, Twist.angular.z


ZERO = Twist2D()


class Mode(Enum):
    ZERO = 'zero'    # any message means stop (team cmd_arbiter.py)
    FULL = 'full'    # use the message as is (team cmd_arbiter_lidar.py)
    SPEED = 'speed'  # message speed, base steering (team cmd_arbiter_color.py)


@dataclass(frozen=True)
class Rule:
    name: str
    mode: Mode
    hold_sec: float  # how long one message stays in effect


@dataclass(frozen=True)
class Limits:
    max_linear: float = 1.0        # m/s
    max_angular: float = 2.0       # rad/s
    max_accel: float = 1.0         # m/s^2, only when speeding up
    base_timeout_sec: float = 0.5  # stop if /constant_cmd goes quiet


# Highest priority first. Hold times are the team's values.
DEFAULT_RULES = (
    Rule('stop_sign', Mode.ZERO, 3.0),
    Rule('lidar', Mode.FULL, 0.2),
    Rule('color', Mode.SPEED, 2.0),
)


def _clamp(x, limit):
    return max(-limit, min(limit, x))


class Arbiter:
    def __init__(self, rules=DEFAULT_RULES, limits=Limits()):
        self.rules = tuple(rules)
        self.limits = limits
        self._by_name = {r.name: r for r in self.rules}
        self._active = {}         # rule name -> (Twist2D, expires_at)
        self._base = None         # (Twist2D, received_at)
        self._last_linear = 0.0

    # ---------- Inputs ----------
    def update_base(self, cmd, now):
        self._base = (cmd, now)

    def update(self, name, cmd, now):
        rule = self._by_name[name]  # KeyError on an unknown detector
        self._active[name] = (cmd, now + rule.hold_sec)

    # ---------- Selection ----------
    def select(self, now):
        """Pick the winning command before limits. Returns (Twist2D, source)."""
        if self._base is None or now - self._base[1] > self.limits.base_timeout_sec:
            return ZERO, 'no_base'
        base = self._base[0]

        for rule in self.rules:
            entry = self._active.get(rule.name)
            if entry is None or now >= entry[1]:
                continue
            cmd = entry[0]
            if rule.mode is Mode.ZERO:
                return ZERO, rule.name
            if rule.mode is Mode.FULL:
                return cmd, rule.name
            return Twist2D(cmd.linear, base.angular), rule.name

        return base, 'base'

    # ---------- Output ----------
    def step(self, now, dt):
        """Select, clamp and rate-limit. Call once per control tick."""
        cmd, source = self.select(now)
        linear = _clamp(cmd.linear, self.limits.max_linear)
        angular = _clamp(cmd.angular, self.limits.max_angular)
        linear = self._limit_accel(linear, dt)
        self._last_linear = linear
        return Twist2D(linear, angular), source

    def _limit_accel(self, target, dt):
        prev = self._last_linear
        # Slowing down (same direction) is never delayed.
        if prev * target >= 0.0 and abs(target) <= abs(prev):
            return target
        # Reversing direction: drop to zero at once, then accelerate.
        start = prev if prev * target > 0.0 else 0.0
        max_step = self.limits.max_accel * dt
        return start + _clamp(target - start, max_step)
