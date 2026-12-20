"""Planar 3-DOF robot arm kinematics and control simulation."""

from .kinematics import forward_kinematics, inverse_kinematics, is_reachable

__all__ = ["forward_kinematics", "inverse_kinematics", "is_reachable"]
