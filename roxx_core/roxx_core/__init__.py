"""ROXX-AirMouse mission kernel.

Pure-python, dependency-light implementations of the parts of the NIDAR AirMouse
mission that are *scored*, so they can be exercised without ROS 2, Gazebo or a
drone.  Every ROS node in ``ros2_ws/src`` is a thin wrapper around one of these
modules.

Modules
-------
grid       1 m x 1 m reference grid: wall / opening / corridor classification.
occupancy  log-odds occupancy mapping with ray casting + frontier extraction.
survivor   depth projection, spatial NMS and grid-cell tagging for survivors.
frontier   frontier clustering and FUEL-style TSP tour ordering.
explorer   exploration policy and the mission state machine.
scoring    Phase 4D score + penalty model (the 600-point rubric).
sim        raycasting maze simulator used for offline regression + CI.
"""

__version__ = "0.9.0"
__all__ = [
    "grid",
    "occupancy",
    "survivor",
    "frontier",
    "explorer",
    "scoring",
    "sim",
]
