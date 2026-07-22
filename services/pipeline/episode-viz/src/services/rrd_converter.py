"""Convert one episode MCAP into a self-contained Rerun .rrd (data + baked-in blueprint).

Logging layout (rerun-sdk 0.34.1, APIs verified by introspection against the installed
package -- 0.34 has no `rr.Scalar`, no `rr.new_recording`, and no `rr.dataframe`):

* Timeline: ONE timestamp timeline named ``capture_time`` shared by every modality, fed with
  ``np.datetime64[ns]`` capture stamps (``header.stamp`` basis, from the episode reader).
* Robot: static ``rr.Asset3D`` per link visual at the FLAT ``robot/<link>`` entity paths from
  ``Fr3Kinematics`` (the FR3 meshes are COLLADA ``.dae``; the 0.34 viewer ships a COLLADA
  loader but the Python SDK's ``MediaType.guess_from_path`` does not know the extension, so
  the media type is set explicitly). Per-sample WORLD-ABSOLUTE ``rr.Transform3D`` chunks are
  sent per link via the columnar API. The FR3 URDF declares every visual origin as identity
  and no mesh scale, so meshes are logged directly at the link entity; a non-identity origin
  would be baked as a static ``Transform3D`` on a ``robot/<link>/visual`` child instead --
  that branch is implemented but unexercised by the FR3 assets (fail-loud is not needed: any
  origin is representable).
* Cameras: per camera, one static ``rr.VideoStream(codec=...)`` declaration plus the encoded
  packets sent byte-for-byte (NEVER decoded/re-encoded) as ``VideoStream.columns(sample=...,
  is_keyframe=...)``. Codec strings map h264->H264 / av1->AV1; anything else raises.
* Scalars: ``rr.Scalars.columns`` per joint under ``plots/tau_ext/joint{1..7}`` (still logged,
  though the default blueprint no longer surfaces it -- see ``replay_blueprint.py``), the
  Cartesian external wrench in the stiffness frame (``K_F_ext_hat_K``) as six components under
  ``plots/ext_wrench/{force_x,force_y,force_z,torque_x,torque_y,torque_z}`` (N / Nm), the SAME
  physical wrench expressed in base frame axes (``O_F_ext_hat_K``, see
  ``mcap_episode_reader.EpisodeData.ext_wrench_base``) under
  ``plots/ext_wrench_base/{force_x,force_y,force_z,torque_x,torque_y,torque_z}`` (the default
  blueprint layout shows THIS series -- see ``replay_blueprint.py``), and the raw Robotiq 2F-85
  knuckle angle (radians, ground truth, unconverted) under ``plots/gripper/knuckle_angle_rad``.
  See the gripper caveat below.
* Blueprint: ``replay_blueprint.replay_blueprint()`` is passed to ``rr.save`` so the layout
  ships inside the .rrd.
* Contact-force arrow: ``episode.ext_wrench_base`` (BASE-frame external force, see
  ``mcap_episode_reader``'s "External wrench, K-frame vs base-frame") is rendered as a single
  ``rr.Arrows3D`` glyph at ``robot/contact_force`` -- under the SAME ``robot`` entity subtree the
  ``Spatial3DView`` in ``replay_blueprint.py`` already points at, so it appears with no blueprint
  change. The arrow is anchored at ``robot/fr3_hand_tcp``'s FK translation (the exact kinematics
  chain that drives the mesh) rather than the recorded ``current_pose`` topic, which has a known
  rigid offset from FK -- see ``_log_contact_force_arrow``. Column-batched via
  ``rr.Arrows3D.columns`` + ``rr.send_columns`` (verified against the installed 0.34.1 package by
  introspection: it exists and round-trips through ``rr.send_columns``/the ``rrd print`` CLI).

Everything temporal goes through ``rr.send_columns`` (one chunk per entity instead of one row
per log call): a 17 s episode converts in seconds, and the .rrd stays compact.

Downsampling policy
-------------------
``measured_joint_states``, ``external_joint_torques``, and
``external_wrench_in_stiffness_frame`` arrive at ~1 kHz on this deployment. Replaying them at
full rate would multiply the .rrd size (13 link transforms x 17k samples) for no visual
benefit, so all are downsampled to <= ``MAX_ROBOT_HZ`` (100 Hz) by a uniform stride computed
from each series' own average rate -- same policy for the gripper series. The contact-force
arrow is downsampled separately to <= ``ARROW_MAX_HZ`` (30 Hz): a single glyph updating faster
than that adds no visible information and needlessly bloats the .rrd.
100 Hz is comfortably above both the viewer's display rate and the 15 Hz camera streams that
gate perceived smoothness. Camera packets are NEVER downsampled (every encoded frame is
passed through; dropping non-keyframe packets would corrupt H.264 decode).

Gripper caveat (Robotiq 2F-85)
------------------------------
``/fr3/follower/gripper/joint_states`` on this deployment carries ONE revolute knuckle angle
in radians for a Robotiq 2F-85 gripper (0 = open, ~0.8 = closed; measured range 0.0-0.79) --
it is NOT a Franka Hand finger position in metres, even though the URDF/FK model a Franka
Hand's 2-DOF prismatic fingers. Two consequences, kept deliberately separate:

* ``plots/gripper/knuckle_angle_rad`` logs the raw angle unconverted (ground truth, no
  invented units).
* The 3D Franka-Hand finger animation is driven by ``_approx_width_from_knuckle_angle``, a
  documented linear approximation purely so open/close motion is visible; it is NOT a
  calibrated conversion of the Robotiq's actual linkage geometry. See
  ``docs/design/episode-replay-viewer.md`` "Gripper caveat" for the accepted MVP mismatch.

Every gripper sample is asserted to have exactly 1 entry (``_knuckle_angle``); this
deployment records exactly one Robotiq joint, so any other arity is a hard error rather than
a silent guess.
"""

import logging
import math
import time
from collections.abc import Sequence
from pathlib import Path

import numpy as np
import rerun as rr

from models.episode_data import EpisodeData
from services.fr3_kinematics import Fr3Kinematics, _rpy_to_matrix
from services.mcap_episode_reader import read_episode
from services.replay_blueprint import replay_blueprint

logger = logging.getLogger(__name__)

TIMELINE = "capture_time"
MAX_ROBOT_HZ = 100.0

# Contact-force arrow (see the module docstring's "Contact-force arrow" bullet).
ARROW_MAX_HZ = 30.0
FORCE_ARROW_SCALE_M_PER_N = 0.02  # m of arrow length per N of force
FORCE_ARROW_DEADBAND_N = 0.5  # below this magnitude, log a zero-length (invisible) arrow
FORCE_ARROW_COLOR_MAX_N = 10.0  # magnitude at/above which the color ramp is fully red
FORCE_ARROW_RADIUS_M = 0.004  # arrow shaft radius, visible but not fat
_FORCE_ARROW_COLOR_LOW = (0, 200, 0)  # green at 0 N
_FORCE_ARROW_COLOR_HIGH = (220, 0, 0)  # red at >= FORCE_ARROW_COLOR_MAX_N
_FORCE_ARROW_ENTITY = "robot/contact_force"
# The FK site the mesh chain ends at (fr3_hand -> fr3_hand_tcp, a fixed/zero-length joint):
# anchoring here means the arrow uses the EXACT SAME kinematics as the rendered robot, never
# the recorded `current_pose` topic (known rigid offset from FK -- see the module docstring).
_FORCE_ARROW_TCP_ENTITY = "robot/fr3_hand_tcp"

# Robotiq 2F-85 knuckle angle -> approximate Franka-Hand total finger width, for the FK
# visualization ONLY (see the module docstring's "Gripper caveat"). 0 rad = fully open,
# ~0.8 rad = fully closed; the Franka Hand's FK clamps its own total width to [0, 0.08] m.
_ROBOTIQ_2F85_FULL_CLOSED_RAD = 0.8
_APPROX_FRANKA_HAND_MAX_WIDTH_M = 0.085
_FK_GRIPPER_WIDTH_CLAMP_M = (0.0, 0.08)

# The 0.34 viewer sniffs COLLADA from the blob's `<COLLADA` magic too, but be explicit: the
# Python SDK's MediaType.guess_from_path returns None for .dae (verified by introspection).
_MEDIA_TYPE_BY_SUFFIX = {
    ".dae": "model/vnd.collada+xml",
    ".glb": "model/gltf-binary",
    ".gltf": "model/gltf+json",
    ".obj": "model/obj",
    ".stl": "model/stl",
}


def video_codec_for(codec: str) -> rr.VideoCodec:
    """Map a `VideoPacketStream.codec` string to the rerun codec enum; fail loud on unknown."""
    if codec == "h264":
        return rr.VideoCodec.H264
    if codec == "av1":
        return rr.VideoCodec.AV1
    raise ValueError(f"unsupported video codec {codec!r} (expected 'h264' or 'av1')")


def _downsample_stride(stamps_ns: list[int], max_hz: float = MAX_ROBOT_HZ) -> int:
    """Uniform stride bringing a series' average rate down to <= max_hz (1 = keep all)."""
    if len(stamps_ns) < 2:
        return 1
    duration_s = (stamps_ns[-1] - stamps_ns[0]) * 1e-9
    if duration_s <= 0:
        return 1
    rate_hz = (len(stamps_ns) - 1) / duration_s
    return max(1, math.ceil(rate_hz / max_hz))


def _time_column(stamps_ns: list[int]) -> rr.TimeColumn:
    return rr.TimeColumn(TIMELINE, timestamp=np.asarray(stamps_ns, dtype="datetime64[ns]"))


def _is_identity_origin(xyz: np.ndarray, rpy: np.ndarray) -> bool:
    return bool(np.allclose(xyz, 0.0) and np.allclose(rpy, 0.0))


def _log_static_meshes(rec: rr.RecordingStream, kin: Fr3Kinematics) -> None:
    """Static Asset3D per link visual; origin baked as a static child transform if non-identity."""
    for entity_path, ref in kin.link_meshes().items():
        suffix = ref.mesh_file.suffix.lower()
        media_type = _MEDIA_TYPE_BY_SUFFIX.get(suffix)
        if media_type is None:
            raise ValueError(f"unsupported mesh format {suffix!r} for {ref.mesh_file}")
        asset = rr.Asset3D(path=ref.mesh_file, media_type=media_type)
        if _is_identity_origin(ref.origin_xyz, ref.origin_rpy):
            # All FR3 visuals take this branch (identity origins throughout the URDF).
            rr.log(entity_path, asset, static=True, recording=rec)
        else:
            # Hang the mesh on a child entity carrying the visual origin, so the per-frame
            # link transform at `entity_path` composes with it via rerun's hierarchy.
            rr.log(
                f"{entity_path}/visual",
                rr.Transform3D(translation=ref.origin_xyz, mat3x3=_rpy_to_matrix(ref.origin_rpy)),
                static=True,
                recording=rec,
            )
            rr.log(f"{entity_path}/visual", asset, static=True, recording=rec)


def _knuckle_angle(gripper_sample: Sequence[float]) -> float:
    """Extract the single Robotiq 2F-85 knuckle angle (radians) from one gripper sample.

    This deployment's `/fr3/follower/gripper/joint_states` always carries exactly one
    revolute joint (the Robotiq knuckle) -- fail loud on any other arity instead of
    silently summing or averaging unrelated values.
    """
    if len(gripper_sample) != 1:
        raise ValueError(
            f"expected exactly 1 gripper joint (Robotiq 2F-85 knuckle angle), got {len(gripper_sample)}"
        )
    return float(gripper_sample[0])


def _approx_width_from_knuckle_angle(angle_rad: float) -> float:
    """Approximate a Franka-Hand total finger width (metres) from a Robotiq 2F-85 knuckle angle.

    This deployment's physical gripper is a Robotiq 2F-85 (1-DOF revolute knuckle, radians),
    not the Franka Hand the URDF/FK model (2-DOF prismatic fingers, metres) -- two different
    mechanisms. This is a DOCUMENTED LINEAR APPROXIMATION used ONLY to drive visible open/close
    motion in the 3D replay's finger animation; it is not a calibrated conversion of the
    Robotiq's actual linkage geometry, and the visual mismatch (a Robotiq gripper rendered as a
    Franka Hand) is an accepted MVP scope limitation -- see
    `docs/design/episode-replay-viewer.md` "Gripper caveat". Never use this for the raw
    `plots/gripper/knuckle_angle_rad` plot, which logs the ground-truth angle unconverted.
    """
    width = _APPROX_FRANKA_HAND_MAX_WIDTH_M * (1.0 - angle_rad / _ROBOTIQ_2F85_FULL_CLOSED_RAD)
    return float(np.clip(width, *_FK_GRIPPER_WIDTH_CLAMP_M))


def _gripper_width_at(stamp_ns: int, gripper_stamps: np.ndarray, gripper_widths: np.ndarray) -> float | None:
    """FK-approximated Franka-Hand width in metres derived from Robotiq knuckle angle at the latest gripper sample <= stamp (None before the first)."""
    idx = int(np.searchsorted(gripper_stamps, stamp_ns, side="right")) - 1
    if idx < 0:
        return None
    return float(gripper_widths[idx])


def _nearest_index(sorted_stamps_ns: np.ndarray, stamp_ns: int) -> int:
    """Index of the sample in `sorted_stamps_ns` nearest in time to `stamp_ns`.

    Same nearest-neighbor `np.searchsorted` pattern as
    `mcap_episode_reader._derive_ext_wrench_base`: find the insertion point, then compare the
    two straddling samples and pick whichever is closer.
    """
    idx = int(np.searchsorted(sorted_stamps_ns, stamp_ns))
    idx = min(idx, len(sorted_stamps_ns) - 1)
    if idx > 0 and abs(int(sorted_stamps_ns[idx - 1]) - stamp_ns) <= abs(int(sorted_stamps_ns[idx]) - stamp_ns):
        idx -= 1
    return idx


def _force_arrow_color(magnitude_n: float) -> tuple[int, int, int, int]:
    """Linear green (0 N) -> red (>= FORCE_ARROW_COLOR_MAX_N) RGBA ramp, clamped above."""
    t = float(np.clip(magnitude_n / FORCE_ARROW_COLOR_MAX_N, 0.0, 1.0))
    r = round(_FORCE_ARROW_COLOR_LOW[0] + t * (_FORCE_ARROW_COLOR_HIGH[0] - _FORCE_ARROW_COLOR_LOW[0]))
    g = round(_FORCE_ARROW_COLOR_LOW[1] + t * (_FORCE_ARROW_COLOR_HIGH[1] - _FORCE_ARROW_COLOR_LOW[1]))
    b = round(_FORCE_ARROW_COLOR_LOW[2] + t * (_FORCE_ARROW_COLOR_HIGH[2] - _FORCE_ARROW_COLOR_LOW[2]))
    return (r, g, b, 255)


def _force_arrow_vector(force_xyz: Sequence[float]) -> np.ndarray:
    """Force (N, base-frame xyz) -> arrow vector (m).

    Scaled by FORCE_ARROW_SCALE_M_PER_N; magnitudes under FORCE_ARROW_DEADBAND_N collapse to a
    zero-length vector rather than being omitted, so the entity stays present at every sample
    (simple column batching, invisible arrow when there's no meaningful contact force).
    """
    force = np.asarray(force_xyz, dtype=np.float64)
    magnitude = float(np.linalg.norm(force))
    if magnitude < FORCE_ARROW_DEADBAND_N:
        return np.zeros(3)
    return force * FORCE_ARROW_SCALE_M_PER_N


def _log_contact_force_arrow(rec: rr.RecordingStream, kin: Fr3Kinematics, episode: EpisodeData) -> None:
    """Single Arrows3D glyph at the FK TCP, downsampled to <= ARROW_MAX_HZ.

    Origin: `robot/fr3_hand_tcp`'s FK translation at the nearest-in-time joint_states sample
    (same kinematics object/site `_log_robot_transforms` uses to drive the mesh chain -- NOT
    `current_pose`, which has a known rigid offset from FK). Vector: `_force_arrow_vector`.
    Color: `_force_arrow_color`. No-ops cleanly if either source series is empty.
    """
    wrench_stamps = episode.ext_wrench_base.stamps_ns
    joint_stamps = episode.joint_states.stamps_ns
    if not wrench_stamps or not joint_stamps:
        logger.warning(
            "episode has no ext_wrench_base or joint_states samples; contact-force arrow skipped"
        )
        return

    stride = _downsample_stride(wrench_stamps, max_hz=ARROW_MAX_HZ)
    stamps = wrench_stamps[::stride]
    wrench_values = episode.ext_wrench_base.values[::stride]

    joint_stamps_arr = np.asarray(joint_stamps, dtype=np.int64)
    joint_values = episode.joint_states.values

    origins = np.empty((len(stamps), 3), dtype=np.float64)
    vectors = np.empty((len(stamps), 3), dtype=np.float64)
    colors = np.empty((len(stamps), 4), dtype=np.uint8)

    for i, (stamp_ns, values) in enumerate(zip(stamps, wrench_values, strict=True)):
        q = joint_values[_nearest_index(joint_stamps_arr, stamp_ns)]
        translation, _rotmat = kin.joint_transforms(q, None)[_FORCE_ARROW_TCP_ENTITY]
        origins[i] = translation

        force_xyz = values[:3]
        vectors[i] = _force_arrow_vector(force_xyz)
        colors[i] = _force_arrow_color(float(np.linalg.norm(force_xyz)))

    rr.send_columns(
        _FORCE_ARROW_ENTITY,
        indexes=[_time_column(stamps)],
        columns=rr.Arrows3D.columns(
            vectors=vectors,
            origins=origins,
            colors=colors,
            radii=np.full(len(stamps), FORCE_ARROW_RADIUS_M, dtype=np.float32),
        ),
        recording=rec,
    )
    logger.info(
        "contact-force arrow: %d/%d wrench samples (stride %d, <= %g Hz) anchored at %s",
        len(stamps),
        len(wrench_stamps),
        stride,
        ARROW_MAX_HZ,
        _FORCE_ARROW_TCP_ENTITY,
    )


def _log_robot_transforms(rec: rr.RecordingStream, kin: Fr3Kinematics, episode: EpisodeData) -> None:
    """Per-link world-absolute Transform3D columns, downsampled to <= MAX_ROBOT_HZ."""
    stamps = episode.joint_states.stamps_ns
    values = episode.joint_states.values
    if not stamps:
        logger.warning("episode has no joint_states samples; robot will not animate")
        return

    stride = _downsample_stride(stamps)
    stamps = stamps[::stride]
    values = values[::stride]

    if episode.gripper is not None and episode.gripper.stamps_ns:
        gripper_stamps = np.asarray(episode.gripper.stamps_ns)
        # Robotiq 2F-85 knuckle angle (rad) -> approximate Franka-Hand width (m) for the FK
        # finger animation ONLY; see the module docstring's "Gripper caveat".
        gripper_widths = np.asarray(
            [_approx_width_from_knuckle_angle(_knuckle_angle(v)) for v in episode.gripper.values]
        )
    else:
        gripper_stamps = gripper_widths = None

    # FK per downsampled sample; collect per-link column arrays. Poses are world-absolute,
    # so only mesh-bearing links need transforms -- the URDF's non-visual frames (fr3_link8,
    # hand_tcp, the *_sc collision frames) would just bloat the .rrd and the 3D view tree.
    mesh_entities = set(kin.link_meshes())
    per_link: dict[str, tuple[list[np.ndarray], list[np.ndarray]]] = {}
    for stamp_ns, q in zip(stamps, values, strict=True):
        width = (
            _gripper_width_at(stamp_ns, gripper_stamps, gripper_widths)
            if gripper_stamps is not None
            else None
        )
        for entity_path, (translation, rotmat) in kin.joint_transforms(q, width).items():
            if entity_path not in mesh_entities:
                continue
            translations, rotmats = per_link.setdefault(entity_path, ([], []))
            translations.append(translation)
            rotmats.append(rotmat.reshape(9))

    times = _time_column(stamps)
    for entity_path, (translations, rotmats) in per_link.items():
        rr.send_columns(
            entity_path,
            indexes=[times],
            columns=rr.Transform3D.columns(
                translation=np.asarray(translations),
                mat3x3=np.asarray(rotmats),
            ),
            recording=rec,
        )
    logger.info(
        "robot transforms: %d/%d joint samples (stride %d, <= %g Hz), %d links",
        len(stamps),
        len(episode.joint_states.stamps_ns),
        stride,
        MAX_ROBOT_HZ,
        len(per_link),
    )


def _log_cameras(rec: rr.RecordingStream, episode: EpisodeData) -> None:
    """Static codec declaration + per-frame encoded packets, byte-for-byte (no re-encode)."""
    for name, stream in episode.cameras.items():
        if not stream.packets:
            logger.warning("camera %r has no packets; skipping", name)
            continue
        entity_path = f"cameras/{name}"
        rr.log(entity_path, rr.VideoStream(codec=video_codec_for(stream.codec)), static=True, recording=rec)
        rr.send_columns(
            entity_path,
            indexes=[_time_column(stream.stamps_ns)],
            columns=rr.VideoStream.columns(sample=stream.packets, is_keyframe=stream.keyframe_flags),
            recording=rec,
        )


_EXT_WRENCH_COMPONENTS = ("force_x", "force_y", "force_z", "torque_x", "torque_y", "torque_z")


def _log_scalars(rec: rr.RecordingStream, episode: EpisodeData) -> None:
    """tau_ext/ext_wrench/ext_wrench_base components + raw Robotiq knuckle angle, downsampled to <= MAX_ROBOT_HZ."""
    if episode.tau_ext.stamps_ns:
        stride = _downsample_stride(episode.tau_ext.stamps_ns)
        stamps = episode.tau_ext.stamps_ns[::stride]
        tau = np.asarray(episode.tau_ext.values[::stride], dtype=np.float64)
        times = _time_column(stamps)
        for j in range(tau.shape[1]):
            rr.send_columns(
                f"plots/tau_ext/joint{j + 1}",
                indexes=[times],
                columns=rr.Scalars.columns(scalars=tau[:, j]),
                recording=rec,
            )

    if episode.ext_wrench.stamps_ns:
        stride = _downsample_stride(episode.ext_wrench.stamps_ns)
        stamps = episode.ext_wrench.stamps_ns[::stride]
        wrench = np.asarray(episode.ext_wrench.values[::stride], dtype=np.float64)
        times = _time_column(stamps)
        for j, component in enumerate(_EXT_WRENCH_COMPONENTS):
            rr.send_columns(
                f"plots/ext_wrench/{component}",
                indexes=[times],
                columns=rr.Scalars.columns(scalars=wrench[:, j]),
                recording=rec,
            )

    if episode.ext_wrench_base.stamps_ns:
        stride = _downsample_stride(episode.ext_wrench_base.stamps_ns)
        stamps = episode.ext_wrench_base.stamps_ns[::stride]
        wrench_base = np.asarray(episode.ext_wrench_base.values[::stride], dtype=np.float64)
        times = _time_column(stamps)
        for j, component in enumerate(_EXT_WRENCH_COMPONENTS):
            rr.send_columns(
                f"plots/ext_wrench_base/{component}",
                indexes=[times],
                columns=rr.Scalars.columns(scalars=wrench_base[:, j]),
                recording=rec,
            )

    if episode.gripper is not None and episode.gripper.stamps_ns:
        stride = _downsample_stride(episode.gripper.stamps_ns)
        stamps = episode.gripper.stamps_ns[::stride]
        # Raw Robotiq 2F-85 knuckle angle, ground truth, unconverted -- never the FK width
        # approximation. See the module docstring's "Gripper caveat".
        angles = np.asarray([_knuckle_angle(v) for v in episode.gripper.values[::stride]])
        rr.send_columns(
            "plots/gripper/knuckle_angle_rad",
            indexes=[_time_column(stamps)],
            columns=rr.Scalars.columns(scalars=angles),
            recording=rec,
        )


def convert_episode(mcap_path: Path, urdf_assets_dir: Path, out_rrd: Path) -> None:
    """Convert one episode MCAP into a complete .rrd (robot animation, video, plots, blueprint).

    Args:
        mcap_path: Raw or processed episode .mcap (see `mcap_episode_reader.read_episode`).
        urdf_assets_dir: Directory holding `fr3.urdf` + its visual meshes
            (`scripts/fetch_urdf_assets.sh` output; `$FR3_ASSETS_DIR` in docker).
        out_rrd: Output path; overwritten if present.
    """
    start = time.perf_counter()
    episode = read_episode(mcap_path)
    kin = Fr3Kinematics(Path(urdf_assets_dir) / "fr3.urdf")

    rec = rr.RecordingStream(application_id="episode-viz", recording_id=None)
    # Attach the file sink (and the blueprint) BEFORE logging so chunks stream straight to
    # disk instead of accumulating in the SDK's in-memory buffer.
    rr.save(out_rrd, default_blueprint=replay_blueprint(), recording=rec)

    rr.log("robot", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True, recording=rec)
    _log_static_meshes(rec, kin)
    _log_robot_transforms(rec, kin, episode)
    _log_contact_force_arrow(rec, kin, episode)
    _log_cameras(rec, episode)
    _log_scalars(rec, episode)

    rec.flush()
    rec.disconnect()  # close the file sink explicitly (footer) instead of relying on GC
    logger.info(
        "converted %s -> %s (%.1f MB) in %.2fs",
        mcap_path,
        out_rrd,
        out_rrd.stat().st_size / 1e6,
        time.perf_counter() - start,
    )
