"""Spin a Python node on rclpy's EventsExecutor where this rclpy has it (Jazzy 7.1+: rclpy.experimental), else the
default SingleThreadedExecutor (Dec 2).

Why: on the robot's Pi 4 the console's mission_node and loc_monitor each spent ~80% of their CPU (35-64% and ~37% of a
core) inside the default executor's _wait_for_ready_callbacks: it rebuilds the whole wait set (every subscription,
timer, client and their QoS event handlers) on each wake-up, and these nodes wake ~100+ times a second (/tf alone).
The EventsExecutor queues callbacks from the middleware's events instead. OMNI_RCLPY_EXECUTOR=single brings the old one
back (to compare, or if the experimental executor misbehaves).

    from omni_params.spin import spin
    spin(node)            # until Ctrl-C or shutdown; the caller's finally destroys the node
"""

from __future__ import annotations

import os

import rclpy


def make_executor():
    """The executor spin() uses, and its name."""
    if os.environ.get("OMNI_RCLPY_EXECUTOR", "events").lower() != "single":
        try:
            from rclpy.experimental.events_executor import EventsExecutor
            return EventsExecutor(), "events"
        except ImportError:
            pass
    return rclpy.executors.SingleThreadedExecutor(), "single"


def spin(node, *more) -> str:
    """Spin node (and more nodes) until shutdown. Returns the executor's name (for a log line)."""
    ex, name = make_executor()
    for n in (node, *more):
        ex.add_node(n)
    node.get_logger().info(f"spinning on rclpy's {'EventsExecutor' if name == 'events' else 'SingleThreadedExecutor'}")
    try:
        ex.spin()
    finally:
        try:
            ex.shutdown()
        except Exception:                 # noqa: BLE001  (already shut down with the context)
            pass
    return name
