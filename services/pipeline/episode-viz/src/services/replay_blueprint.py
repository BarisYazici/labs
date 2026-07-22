"""Rerun blueprint for episode replay: the viewer layout baked into every produced .rrd.

Layout (per the Task 4 brief):

+---------------------------------------+-----------+
|                                       |  wrist    |
|            3D robot view              |-----------|
|            (origin: robot)            | exterior_1|
|                                       |-----------|
|                                       | exterior_2|
+---------------------------------------+-----------+
| ext_wrench TimeSeriesView    | gripper knuckle angle (rad) |
+---------------------------------------+-----------+

The brief pins the 3D view (left, large), the vertical camera stack (right), and an
external-wrench TimeSeriesView at the bottom -- the Cartesian external wrench expressed in BASE
frame axes (libfranka's O_F_ext_hat_K, plots/ext_wrench_base/*, force N / torque Nm), which
reads more directly than per-joint tau_ext for judging contact/interaction forces, and puts
wrench components on the same (world) axes as the robot's motion rather than the
end-effector-attached stiffness frame. The SAME physical wrench expressed in the stiffness
frame (K_F_ext_hat_K, plots/ext_wrench/*) and tau_ext are both still logged into the .rrd
(selectable manually in the Rerun viewer) but dropped from the default layout -- see
mcap_episode_reader.py's "External wrench, K-frame vs base-frame" for how ext_wrench_base is
recorded/derived. The gripper plot gets its own small TimeSeriesView next to it rather than
sharing its axis: wrench components are ~single-digit N/Nm while the raw Robotiq 2F-85 knuckle
angle (plots/gripper/knuckle_angle_rad -- ground truth, unconverted radians, NOT a Franka Hand
width in metres; see docs/design/episode-replay-viewer.md "Gripper caveat") is 0..~0.8, so a
shared y-axis would flatten it into an unreadable line.

Panels are collapsed by default so the replay opens on the data, not the blueprint tree.
"""

import rerun.blueprint as rrb

# Must match mcap_episode_reader.CAMERA_KEYS ordering (wrist first: it's the action view).
_CAMERA_NAMES = ("wrist", "exterior_1", "exterior_2")


def replay_blueprint() -> rrb.Blueprint:
    """Build the episode-replay viewer layout; passed to `rr.save(default_blueprint=...)`."""
    camera_stack = rrb.Vertical(
        *[rrb.Spatial2DView(origin=f"cameras/{name}", name=name) for name in _CAMERA_NAMES]
    )
    top = rrb.Horizontal(
        rrb.Spatial3DView(origin="robot", name="Robot"),
        camera_stack,
        column_shares=[3, 1],
    )
    plots = rrb.Horizontal(
        rrb.TimeSeriesView(origin="plots/ext_wrench_base", name="External wrench — base frame (N, Nm)"),
        rrb.TimeSeriesView(origin="plots/gripper", name="Gripper knuckle angle (rad)"),
        column_shares=[3, 1],
    )
    return rrb.Blueprint(
        rrb.Vertical(top, plots, row_shares=[3, 1]),
        collapse_panels=True,
    )
