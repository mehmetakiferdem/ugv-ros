"""Spins a node with the cheapest executor available.

rclpy's default executor rebuilds its wait set on every wake-up. On the
T3 Gemstone O1 (Cortex-A53) that cost dominated the CPU time of the Python
nodes: py-spy showed ~70 % of line_sensor_node in wait_for_ready_callbacks
and only ~10 % in the node's own code. The EventsExecutor (rclpy.experimental,
Jazzy) dispatches callbacks from C++ and does not rebuild a wait set.

UGV_EXECUTOR=default falls back to rclpy.spin (for comparison or if the
EventsExecutor misbehaves). Nodes that block in a callback while waiting for
another callback (map_manager_node) need a multi-threaded executor and must
not use this helper.
"""

import os

import rclpy


def events_executor():
    """The EventsExecutor class, or None if unavailable or disabled."""
    if os.environ.get('UGV_EXECUTOR', 'events') == 'default':
        return None
    try:
        from rclpy.experimental import EventsExecutor
    except ImportError:
        return None
    return EventsExecutor


def spin(node):
    executor_class = events_executor()
    if executor_class is None:
        rclpy.spin(node)
        return
    executor = executor_class()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
