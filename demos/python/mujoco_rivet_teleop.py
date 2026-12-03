"""VR teleop of the Rivet in MuJoCo.

Grip (hold):   engage that arm, release to pause
Index trigger: that arm's gripper
Left stick:    drive (up/down -> forward/back, left/right -> strafe)
Right stick:   left/right -> turn, up/down -> lift
A: reset to home, B: exit
"""

import os
import time

import mujoco
import mujoco.viewer
import numpy as np
import trossen_vr as vr
from trossen_arm_mujoco import ASSETS_DIR
from trossen_arm_mujoco.base_controller import BaseController
from trossen_arm_mujoco.controller import Controller, RobotType

SCENE_XML = os.path.join(ASSETS_DIR, "rivet", "scene.xml")
VR_PORT = 9000

IK_SCALE = 1.0
IK_DAMPING = 0.03
GRIPPER_MAX_M = 0.044

BASE_MAX_LINEAR_VELOCITY = 0.8  # m/s
BASE_MAX_ANGULAR_VELOCITY = 1.0  # rad/s
BASE_LIFT_VELOCITY = 0.05  # m/s
BASE_LIFT_POSITION_MIN = 0.0  # m
BASE_LIFT_POSITION_MAX = 0.86  # m
BASE_DEADZONE = 0.05


def scale(value, max_out, deadzone=BASE_DEADZONE):
    """Stick value in [-1, 1] -> [-max_out, max_out], deadzone in output units."""
    out = value * max_out
    return 0.0 if abs(out) < deadzone else out


def to_pose6d(pos, quat):
    """MuJoCo (pos, wxyz quat) -> vr.Pose6D (pos, axis-angle)."""
    rotvec = np.zeros(3)
    mujoco.mju_quat2Vel(rotvec, quat, 1.0)
    p = vr.Pose6D()
    p.x, p.y, p.z = pos
    p.ax, p.ay, p.az = rotvec
    return p


def from_pose6d(p):
    """vr.Pose6D -> MuJoCo (pos, wxyz quat)."""
    rotvec = np.array([p.ax, p.ay, p.az])
    angle = np.linalg.norm(rotvec)
    quat = np.array([1.0, 0.0, 0.0, 0.0])
    if angle > 1e-9:
        mujoco.mju_axisAngle2Quat(quat, rotvec / angle, angle)
    return np.array([p.x, p.y, p.z]), quat


class ArmTeleop:
    """One arm. Targets live in the arm's base_link frame (like TrossenArmDriver's cartesian
    API), so the arm rides along when the base drives or the lift moves."""

    def __init__(self, model, data, side):
        self.data = data
        self.label = f"{side.capitalize()} arm"
        self.base_id = model.body(f"follower_{side}_base_link").id
        self.robot = Controller(
            model,
            data,
            robot_type=RobotType.RIVET,
            ee_site_name=f"follower_{side}_ee_site",
            arm_joint_names=[f"follower_{side}_joint_{i}" for i in range(6)],
            gripper_joint_names=[f"follower_{side}_left_carriage_joint"],
            ik_scale=IK_SCALE,
            ik_damping=IK_DAMPING,
        )
        self.reset()

    def _world_to_local(self, pos, quat):
        q_inv = np.zeros(4)
        mujoco.mju_negQuat(q_inv, self.data.xquat[self.base_id])
        p_l, q_l = np.zeros(3), np.zeros(4)
        mujoco.mju_rotVecQuat(p_l, pos - self.data.xpos[self.base_id], q_inv)
        mujoco.mju_mulQuat(q_l, q_inv, quat)
        return p_l, q_l

    def _local_to_world(self, pos, quat):
        q_wb = self.data.xquat[self.base_id]
        p_w, q_w = np.zeros(3), np.zeros(4)
        mujoco.mju_rotVecQuat(p_w, pos, q_wb)
        mujoco.mju_mulQuat(q_w, q_wb, quat)
        return p_w + self.data.xpos[self.base_id], q_w

    def ee_pose(self):
        return self._world_to_local(*self.robot.get_ee_pose())

    def reset(self):
        self.engaged = False
        self.T_offset = vr.Transform4D()
        self.p_target, self.quat_target = self.ee_pose()

    def on_pose(self, pose):
        T_vr = vr.pose6d_to_transform4d(pose)
        if not self.engaged:
            T_robot = vr.pose6d_to_transform4d(to_pose6d(*self.ee_pose()))
            self.T_offset = T_robot * T_vr.inverse()
            self.engaged = True
            print(f"{self.label} ENGAGED")
        T_cmd = self.T_offset * T_vr
        self.p_target, self.quat_target = from_pose6d(vr.transform4d_to_pose6d(T_cmd))

    def on_trigger(self, val):
        self.robot.set_gripper_position(val * GRIPPER_MAX_M)

    def check_released(self, controller_frame):
        if self.engaged and not controller_frame.is_tracked:
            self.engaged = False
            print(f"{self.label} PAUSED")

    def step(self):
        self.robot.set_ee_pose(*self._local_to_world(self.p_target, self.quat_target))


model = mujoco.MjModel.from_xml_path(SCENE_XML)
data = mujoco.MjData(model)
home_key = model.key("home").id
mujoco.mj_resetDataKeyframe(model, data, home_key)
mujoco.mj_forward(model, data)

base = BaseController(model, data)
right = ArmTeleop(model, data, "right")
left = ArmTeleop(model, data, "left")
lift_position = base.get_lift_position()

net_config = vr.ReceiverConfig()
net_config.port = VR_PORT
receiver = vr.NetworkManager(net_config)
receiver.start()

running = True


def handle_a():
    global lift_position
    mujoco.mj_resetDataKeyframe(model, data, home_key)
    mujoco.mj_forward(model, data)
    base.reset()
    right.reset()
    left.reset()
    lift_position = base.get_lift_position()
    print("Reset to home, re-grip to engage")


def handle_b():
    global running
    print("Exit requested via B button")
    running = False


teleop = vr.Teleop()
teleop.on_button_a(handle_a)
teleop.on_button_b(handle_b)
teleop.on_right_pose(right.on_pose)
teleop.on_left_pose(left.on_pose)
teleop.on_right_trigger(right.on_trigger)
teleop.on_left_trigger(left.on_trigger)

print(
    "Waiting for VR data... grip: engage arm, sticks: drive/turn/lift, A: reset, B: exit"
)
try:
    with mujoco.viewer.launch_passive(model, data) as viewer:
        viewer.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        viewer.cam.trackbodyid = base.base_body_id

        while running and viewer.is_running():
            step_start = time.monotonic()
            dt = model.opt.timestep

            frame = receiver.latest_frame()
            # latest_frame() keeps returning the last packet after a dropout, so a held
            # stick would keep driving: only trust it while the connection is live.
            if frame is not None and receiver.get_connection_status() in (
                vr.ConnectionStatus.Connected,
                vr.ConnectionStatus.Degraded,
            ):
                teleop.dispatch(frame)
                right.check_released(frame.right_controller)
                left.check_released(frame.left_controller)

                left_stick = frame.left_controller.thumbstick
                right_stick = frame.right_controller.thumbstick
                base.set_velocity(
                    scale(left_stick.y_axis, BASE_MAX_LINEAR_VELOCITY),
                    -scale(left_stick.x_axis, BASE_MAX_LINEAR_VELOCITY),
                    -scale(right_stick.x_axis, BASE_MAX_ANGULAR_VELOCITY),
                )
                lift_cmd = scale(right_stick.y_axis, 1.0, deadzone=0.5)
                lift_position = np.clip(
                    lift_position + np.sign(lift_cmd) * BASE_LIFT_VELOCITY * dt,
                    BASE_LIFT_POSITION_MIN,
                    BASE_LIFT_POSITION_MAX,
                )
                base.set_lift_position(lift_position, BASE_LIFT_VELOCITY)
            else:
                base.stop()
                right.engaged = left.engaged = False

            base.update(dt)
            right.step()
            left.step()
            mujoco.mj_step(model, data)
            viewer.sync()
            remaining = model.opt.timestep - (time.monotonic() - step_start)
            if remaining > 0:
                time.sleep(remaining)
finally:
    receiver.stop()
