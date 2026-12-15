"""The arm brain's ROS-free half (design.md 11): what arm_brain.py and the v11 sim's tidy harness (sil_pick.py) both do
between the tidy task (pick.py) and omni_cpp's C++ arm driver, so the sim drives the arm the way the robot does.

  ArmState     the arm as the task sees it, built from the driver's joint states each cycle
  MotionSync   what the task now wants, as the driver's commands: a new motion whole (quintic waypoints at times), or a
               held goal; nothing when it hasn't changed (the driver keeps playing what it has)
  HEALTH_GRACE how long a tidy rides through unhealthy servo feedback before it stops with the arm holding
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from omni_arm.motion import cap_speed

MOVE, HOLD, RELAX = 0, 1, 2       # omni_interfaces/ArmMotion's commands
HEALTH_GRACE = 0.5                # s of unhealthy /arm/hw (5 Hz on the robot: two or three in a row) a tidy rides through


@dataclass
class ArmState:
    t: float = 0.0
    q: np.ndarray = field(default_factory=lambda: np.zeros(6))
    dq: np.ndarray = field(default_factory=lambda: np.zeros(6))
    load: np.ndarray = field(default_factory=lambda: np.zeros(6))     # fraction of each servo's torque limit
    volts: float = 0.0
    temp_c: np.ndarray = field(default_factory=lambda: np.zeros(6))
    ok: bool = False                   # every servo answered, none with an error (overload, heat, voltage, ...)
    missing: tuple = ()                # the ids that didn't answer: their joints keep the last values read
    errors: tuple = ()                 # the ids that answered with an error
    current: np.ndarray | None = None  # A, each servo (the driver's /arm/servo, Dec 6: the jaw's grip); None: not read


def state_from_joints(t: float, q, dq, load) -> ArmState:
    """The task's ArmState from one joint-state message (position, velocity, effort = load); its health comes from
    the driver's hardware report (see HEALTH_GRACE), so ok here."""
    return ArmState(t=t, q=np.asarray(q, float), dq=np.asarray(dq, float), load=np.asarray(load, float), ok=True)


class MotionSync:
    """Tell the driver what the task wants: commands() after each task step returns [(command, times, waypoints,
    linear)] to send (empty: unchanged). vmax (rad/s, None: none): the speed mode's arm speed (Dec 14), every new
    motion slowed to it in place (motion.cap_speed), the task's copy too."""

    def __init__(self):
        self.vmax: float | None = None
        self.reset()

    def reset(self):
        self._sent, self._sent_t = None, ()

    def commands(self, task, t: float) -> list:
        """t: now, after the task's step. A new motion that starts before it (planned at the step's start, and the
        step took long: 5 s planning a grasp on the Pi) is shifted to start now, the task's copy too. Sent as planned,
        the driver plays it from where it has got to by now: the arm jumps to its end at the servos' full speed (Dec 14,
        the robot's first tidy swung over the object fast at a 20 % speed setting)."""
        m = task.motion
        if m is not None:
            if self._sent is not m and m.t and m.t[0] < t:
                dt = t - m.t[0]
                m.t = [x + dt for x in m.t]
            if self._sent is not m:
                cap_speed(m, self.vmax)
            if self._sent is not m or self._sent_t != tuple(m.t):
                self._sent, self._sent_t = m, tuple(m.t)
                linear = type(m).__name__ == "Linear"            # motion.Linear (a task's straight tool line)
                return [(MOVE, list(m.t), [np.asarray(q, float) for q in m.q], linear)]
        elif task.goal is not None:
            key = tuple(np.round(task.goal, 9))
            if self._sent != key:
                self._sent = key
                g = np.asarray(task.goal, float)
                return [(MOVE, [t, t], [g, g], True)]             # a held goal: a zero-length straight move
        return []
