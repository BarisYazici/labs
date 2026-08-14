import os
import time

import numpy as np
from oculus_reader.reader import OculusReader

from droid.misc.subprocess_utils import run_threaded_command
from droid.misc.transformations import add_angles, euler_to_quat, quat_diff, quat_to_euler, rmat_to_quat


def vec_to_reorder_mat(vec):
    X = np.zeros((len(vec), len(vec)))
    for i in range(X.shape[0]):
        ind = int(abs(vec[i])) - 1
        X[i, ind] = np.sign(vec[i])
    return X


class VRPolicy:
    def __init__(
        self,
        right_controller: bool = True,
        max_lin_vel: float = 1,
        max_rot_vel: float = 1,
        max_gripper_vel: float = 1,
        spatial_coeff: float = 1,
        pos_action_gain: float = 5,
        # DROID default. Tried 4 to fight the ~20% rotation under-tracking, but it
        # felt twitchy/over-fast on the real robot, so back to 2 (smoother). The
        # residual lag is the soft wrist (Kq[6]=10); stiffen that in
        # franka_hardware.yaml if more rotation authority is needed.
        rot_action_gain: float = 2,
        gripper_action_gain: float = 3,
        # stock_mapping selects the ORIGINAL DROID tracker->robot mapping (the one
        # the DROID dataset was recorded with) instead of our corrected mapping.
        # It changes two things together (see rmat_reorder + _process_reading):
        #   stock=False (default): axis remap [-3,-1,2,4] + spatial-frame
        #     translation (decoupled from controller tilt). Intuitive teleop.
        #   stock=True: axis remap [-2,-1,-3,4] + translation rotated by the
        #     controller orientation at engage. Matches DROID dataset distribution.
        # Used by 09_vr_teleop_stock.py for dataset-faithful collection.
        stock_mapping: bool = False,
        # Axis remap from the Oculus headset frame (head +x right, +y up,
        # -z forward) to the Franka base frame (+x forward, +y left, +z up),
        # for a headset placed UPRIGHT facing the workspace. Each entry i means
        # robot_axis[i] = sign * head_axis[abs-1]. Default None -> resolved from
        # stock_mapping below. Our corrected map [-3,-1,2,4] is:
        #   robot_x(fwd) = -head_z   (hand forward -> robot forward)
        #   robot_y(left)= -head_x   (hand right   -> robot right)
        #   robot_z(up)  = +head_y   (hand up      -> robot up)
        # Stock [-2,-1,-3,4] swapped up<->forward (measured from a teleop
        # recording: head_y drove robot_x, head_z drove robot_z). See
        # tools/polymetis_examples/plot_teleop_record.py.
        rmat_reorder: list = None,
        # Quest transport. Default (None) = adb over USB cable. Set oculus_ip (or
        # the OCULUS_READER_IP env var) to the headset's IP to read over Wi-Fi
        # adb instead (untethered) — requires a one-time `adb tcpip 5555` while
        # plugged in. Wi-Fi adds latency/jitter vs USB, so USB is preferred for
        # real-robot teleop.
        oculus_ip: str = None,
        # Share ONE OculusReader across policies. The Quest is read through a single
        # adb logcat stream, so a second reader would fight the first for the device.
        # The fr3_mobile_duo node builds one reader and injects it into both the
        # left-hand and right-hand policy. None (default) = construct our own, which
        # is what every single-arm caller does.
        oculus_reader=None,
        # Which frame the ORIENTATION delta is measured in (see _process_reading).
        #   False (default): stock DROID. The delta is taken in the frame the
        #     controller was held in at engage, so the commanded rotation is
        #     CONJUGATED by that hold -- the same hand rotation reaches the robot
        #     about a different axis depending on how you gripped.
        #   True: the delta is taken in the headset (spatial) frame, the same
        #     reference the translation channel already uses, so it is
        #     hold-independent. A mirrored dual-arm rig needs this: the operator's
        #     two hands are held mirrored, so the hold-relative mapping gives the
        #     two arms mirrored rotation errors.
        # In spatial mode vr_to_global_mat no longer feeds anything, so the
        # joystick-press "reset orientation / redefine forward" (RJ/LJ) is a
        # deliberate no-op -- forward is the headset's, not the controller's.
        spatial_rotation: bool = False,
    ):
        if rmat_reorder is None:
            rmat_reorder = [-2, -1, -3, 4] if stock_mapping else [-3, -1, 2, 4]
        self.stock_mapping = stock_mapping
        self.spatial_rotation = bool(spatial_rotation)
        if oculus_reader is not None:
            print(f"[VRPolicy] reusing an injected OculusReader (controller "
                  f"{'right' if right_controller else 'left'})")
            self.oculus_reader = oculus_reader
        else:
            oculus_ip = oculus_ip or os.environ.get("OCULUS_READER_IP") or None
            if oculus_ip:
                print(f"[VRPolicy] Quest transport: Wi-Fi adb @ {oculus_ip}:5555")
                self.oculus_reader = OculusReader(ip_address=oculus_ip)
            else:
                self.oculus_reader = OculusReader()
        self.vr_to_global_mat = np.eye(4)
        self.max_lin_vel = max_lin_vel
        self.max_rot_vel = max_rot_vel
        self.max_gripper_vel = max_gripper_vel
        self.spatial_coeff = spatial_coeff
        self.pos_action_gain = pos_action_gain
        self.rot_action_gain = rot_action_gain
        self.gripper_action_gain = gripper_action_gain
        self.global_to_env_mat = vec_to_reorder_mat(rmat_reorder)
        self.controller_id = "r" if right_controller else "l"
        self.reset_orientation = True
        self.reset_state()

        # Start State Listening Thread #
        run_threaded_command(self._update_internal_state)

    def reset_state(self):
        self._state = {
            "poses": {},
            "buttons": {"A": False, "B": False, "X": False, "Y": False},
            "movement_enabled": False,
            "controller_on": True,
        }
        self._last_read_monotonic = 0.0
        self.update_sensor = True
        self.reset_origin = True
        self.robot_origin = None
        self.vr_origin = None
        self.vr_state = None

    def _update_internal_state(self, num_wait_sec=5, hz=50):
        last_read_time = time.time()
        while True:
            # Regulate Read Frequency #
            time.sleep(1 / hz)

            # Read Controller
            time_since_read = time.time() - last_read_time
            poses, buttons = self.oculus_reader.get_transformations_and_buttons()
            self._state["controller_on"] = time_since_read < num_wait_sec
            if poses == {}:
                continue

            # Robustness: some frames omit the active hand (controller untracked that
            # frame), so `poses`/`buttons` lack this controller's pose or 'RG'/'RJ'
            # keys. Skip such incomplete readings instead of KeyError-crashing this
            # thread -- a crash here froze movement_enabled at False (no teleop).
            _g = self.controller_id.upper() + "G"
            _j = self.controller_id.upper() + "J"
            if self.controller_id not in poses or _g not in buttons or _j not in buttons:
                continue

            # Determine Control Pipeline #
            toggled = self._state["movement_enabled"] != buttons[self.controller_id.upper() + "G"]
            self.update_sensor = self.update_sensor or buttons[self.controller_id.upper() + "G"]
            self.reset_orientation = self.reset_orientation or buttons[self.controller_id.upper() + "J"]
            self.reset_origin = self.reset_origin or toggled

            # Save Info #
            self._state["poses"] = poses
            self._state["buttons"] = buttons
            self._state["movement_enabled"] = buttons[self.controller_id.upper() + "G"]
            self._state["controller_on"] = True
            self._last_read_monotonic = time.monotonic()
            last_read_time = time.time()

            # Update Definition Of "Forward" #
            stop_updating = self._state["buttons"][self.controller_id.upper() + "J"] or self._state["movement_enabled"]
            if self.reset_orientation:
                rot_mat = np.asarray(self._state["poses"][self.controller_id])
                if stop_updating:
                    self.reset_orientation = False
                # try to invert the rotation matrix, if not possible, then just use the identity matrix
                try:
                    rot_mat = np.linalg.inv(rot_mat)
                except:
                    print(f"exception for rot mat: {rot_mat}")
                    rot_mat = np.eye(4)
                    self.reset_orientation = True
                self.vr_to_global_mat = rot_mat

    def _process_reading(self):
        pose = np.asarray(self._state["poses"][self.controller_id])  # controller pose in the headset frame (4x4)

        # TRANSLATION: take the hand position in the HEADSET (spatial) frame with
        # only the fixed axis remap — do NOT rotate it by the controller's own
        # orientation (vr_to_global_mat). So a given hand motion in space always
        # maps to the same robot axis no matter how you tilt/hold the controller.
        # (The original code rotated position by vr_to_global_mat too, which tied
        # the translation directions to the controller's orientation at engage —
        # fine when worn and held level, but it rotates the mapping when you grip
        # at a different tilt.) Only the relative displacement is used: the origin
        # captured at engage is subtracted in _calculate_action. The headset is
        # now the spatial reference, so keep it facing the workspace.
        if self.stock_mapping:
            # STOCK DROID: rotate the controller position by its orientation at
            # engage (vr_to_global_mat) in addition to the fixed axis remap. This
            # ties translation directions to how the controller was held at engage
            # — the exact mapping the DROID dataset was recorded with.
            vr_pos = self.spatial_coeff * (self.global_to_env_mat @ self.vr_to_global_mat @ pose)[:3, 3]
        else:
            vr_pos = self.spatial_coeff * (self.global_to_env_mat @ pose)[:3, 3]

        # ORIENTATION: which frame the hand rotation is MEASURED in.
        # Left-multiplying by vr_to_global_mat (the inverse of the controller pose at
        # engage) makes the delta come out CONJUGATED by that hold: for a hand
        # rotation W in the room the command is inv(p) w p, with p the hold and w the
        # hand rotation, both in the nominal frame. So the same wrist motion drives a
        # different robot axis depending on how the controller was gripped -- and
        # because a two-handed operator holds the controllers mirrored, the two arms
        # of a duo get mirrored rotation errors.
        # Dropping it measures the rotation in the HEADSET frame instead, exactly as
        # the translation above does, leaving w on its own: the engage reference is
        # already supplied by vr_origin, which _calculate_action subtracts through
        # quat_diff. The cost is that "redefine forward" (RJ/LJ) no longer does
        # anything, since forward is then the headset's.
        if self.stock_mapping or not self.spatial_rotation:
            rot_mat = self.global_to_env_mat @ self.vr_to_global_mat @ pose
        else:
            rot_mat = self.global_to_env_mat @ pose
        vr_quat = rmat_to_quat(rot_mat[:3, :3])

        vr_gripper = self._state["buttons"]["rightTrig" if self.controller_id == "r" else "leftTrig"][0]

        self.vr_state = {"pos": vr_pos, "quat": vr_quat, "gripper": vr_gripper}

    def _limit_velocity(self, lin_vel, rot_vel, gripper_vel):
        """Scales down the linear and angular magnitudes of the action"""
        lin_vel_norm = np.linalg.norm(lin_vel)
        rot_vel_norm = np.linalg.norm(rot_vel)
        gripper_vel_norm = np.linalg.norm(gripper_vel)
        if lin_vel_norm > self.max_lin_vel:
            lin_vel = lin_vel * self.max_lin_vel / lin_vel_norm
        if rot_vel_norm > self.max_rot_vel:
            rot_vel = rot_vel * self.max_rot_vel / rot_vel_norm
        if gripper_vel_norm > self.max_gripper_vel:
            gripper_vel = gripper_vel * self.max_gripper_vel / gripper_vel_norm
        return lin_vel, rot_vel, gripper_vel

    def _calculate_action(self, state_dict, include_info=False):
        # Read Sensor #
        if self.update_sensor:
            self._process_reading()
            self.update_sensor = False

        # Read Observation
        robot_pos = np.array(state_dict["cartesian_position"][:3])
        robot_euler = state_dict["cartesian_position"][3:]
        robot_quat = euler_to_quat(robot_euler)
        robot_gripper = state_dict["gripper_position"]

        # Reset Origin On Release #
        if self.reset_origin:
            self.robot_origin = {"pos": robot_pos, "quat": robot_quat}
            self.vr_origin = {"pos": self.vr_state["pos"], "quat": self.vr_state["quat"]}
            self.reset_origin = False

        # Calculate Positional Action #
        robot_pos_offset = robot_pos - self.robot_origin["pos"]
        target_pos_offset = self.vr_state["pos"] - self.vr_origin["pos"]
        pos_action = target_pos_offset - robot_pos_offset

        # Calculate Euler Action #
        robot_quat_offset = quat_diff(robot_quat, self.robot_origin["quat"])
        target_quat_offset = quat_diff(self.vr_state["quat"], self.vr_origin["quat"])
        quat_action = quat_diff(target_quat_offset, robot_quat_offset)
        euler_action = quat_to_euler(quat_action)

        # Calculate Gripper Action #
        gripper_action = (self.vr_state["gripper"] * 1.5) - robot_gripper

        # Calculate Desired Pose #
        target_pos = pos_action + robot_pos
        target_euler = add_angles(euler_action, robot_euler)
        target_cartesian = np.concatenate([target_pos, target_euler])
        target_gripper = self.vr_state["gripper"]

        # Scale Appropriately #
        pos_action *= self.pos_action_gain
        euler_action *= self.rot_action_gain
        gripper_action *= self.gripper_action_gain
        lin_vel, rot_vel, gripper_vel = self._limit_velocity(pos_action, euler_action, gripper_action)

        # Prepare Return Values #
        info_dict = {"target_cartesian_position": target_cartesian, "target_gripper_position": target_gripper}
        action = np.concatenate([lin_vel, rot_vel, [gripper_vel]])
        action = action.clip(-1, 1)

        # Return #
        if include_info:
            return action, info_dict
        else:
            return action

    @staticmethod
    def _sanitized_stick(buttons, key):
        """A finite (x, y) thumbstick tuple; neutral (0.0, 0.0) on any bad frame.

        OculusReader can omit joystick data in individual frames (for example while
        a controller reacquires tracking). Keeping the neutral default here means a
        dropped frame always reads as "centred", never as motion.
        """
        js = buttons.get(key, (0.0, 0.0))
        try:
            js = (float(js[0]), float(js[1]))
        except (IndexError, TypeError, ValueError):
            return (0.0, 0.0)
        if not np.isfinite(js).all():
            return (0.0, 0.0)
        return js

    def get_info(self):
        buttons = self._state.get("buttons", {})
        return {
            "success": bool(buttons.get("A" if self.controller_id == 'r' else "X", False)),
            "failure": bool(buttons.get("B" if self.controller_id == 'r' else "Y", False)),
            # rightJS is hand-INDEPENDENT on purpose: the Quest reports both sticks
            # in one buttons dict, so a single VRPolicy instance can serve the UI
            # (right stick) and, on the mobile stack, the base (right stick) and the
            # spine lift (left stick).
            "rightJS": self._sanitized_stick(buttons, "rightJS"),
            "leftJS": self._sanitized_stick(buttons, "leftJS"),
            "movement_enabled": bool(self._state.get("movement_enabled", False)),
            "controller_on": bool(self._state.get("controller_on", False)),
            # time.monotonic() of this reader thread's last successful Quest read.
            # The base and lift modules watchdog on the AGE of this, not on the
            # controller_on boolean alone -- a reader that silently wedges keeps
            # controller_on True for num_wait_sec while publishing nothing new.
            "stamp": float(self._last_read_monotonic),
        }

    def forward(self, obs_dict, include_info=False):
        if self._state["poses"] == {}:
            action = np.zeros(7)
            if include_info:
                return action, {}
            else:
                return action
        return self._calculate_action(obs_dict["robot_state"], include_info=include_info)
