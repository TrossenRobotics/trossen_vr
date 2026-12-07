# Purpose:
# This script teleoperates a Rivet (both Pro arms and the base) with a Meta Quest, solving the
# arm targets with the driver's cartesian position control.
#
# Hardware setup:
# 1. A Rivet Base
# 2. Pro arm on the left side of the Rivet with ip at 192.168.1.4
# 3. Pro arm on the right side of the Rivet with ip at 192.168.1.5
# 4. A Meta Quest running the VR Teleop app, sending to port 9000 of the Rivet
#
# Controls:
#   Grip (hold):   engage that arm, release to pause
#   Index trigger: that arm's gripper
#   Left stick:    drive (up/down -> forward/back, left/right -> strafe)
#   Right stick:   left/right -> turn, up/down -> lift
#   A: recover faulted arms, B: exit
#
# The script does the following:
# 1. Initializes and configures the arm drivers and the base
# 2. Moves the arms to the zero positions, then to the start positions
# 3. Until B or Ctrl+C, at SEND_RATE_HZ: drives the base and the lift from the thumbsticks and,
#    while a grip is held, sends that controller's pose as the cartesian target of that arm
# 4. Stops the base and moves the arms back to the zero positions, also on Ctrl+C or error
# NOTE: The base and lift only move while the VR connection is Connected or Degraded, since
# latest_frame() keeps returning the last frame after a dropout.

import time

import numpy as np
import trossen_arm
import trossen_base
import trossen_vr as vr

IP_LEFT = "192.168.1.4"
IP_RIGHT = "192.168.1.5"
VR_PORT = 9000

START_POSITIONS = [0, np.pi / 3, np.pi / 6, np.pi / 5, 0, 0]
SEND_RATE_HZ = 100.0
CMD_GOAL_TIME = 0.15

BASE_MAX_LINEAR_VELOCITY = 0.8  # m/s
BASE_MAX_ANGULAR_VELOCITY = 1.0  # rad/s
# Scale applied to the x, y and yaw base velocities
BASE_VELOCITY_SCALE = 0.5
BASE_LIFT_VELOCITY = 0.05  # m/s
BASE_LIFT_POSITION_MIN = 0.0  # m
BASE_LIFT_POSITION_MAX = 0.86  # m
BASE_DEADZONE = 0.05
LIFT_DEADZONE = 0.5


def scale(value: float, max_out: float, deadzone: float = BASE_DEADZONE) -> float:
    """Stick value in [-1, 1] to [-max_out, max_out], deadzone in output units."""
    out = value * max_out
    return 0.0 if abs(out) < deadzone else out


def move_to_zeros(driver: trossen_arm.TrossenArmDriver) -> None:
    driver.set_all_modes(trossen_arm.Mode.position)
    driver.set_all_positions(np.zeros(driver.get_num_joints()), 2.0, True)


def move_to_start(driver: trossen_arm.TrossenArmDriver) -> None:
    driver.set_all_modes(trossen_arm.Mode.position)
    driver.set_arm_positions(START_POSITIONS, 2.0, True)


def relax_velocity_effort_limits(driver: trossen_arm.TrossenArmDriver) -> None:
    limits = driver.get_joint_limits()
    for limit in limits:
        limit.velocity_tolerance = limit.velocity_max
        limit.effort_tolerance = limit.effort_max
    driver.set_joint_limits(limits)


def to_pose6d(cartesian_positions) -> vr.Pose6D:
    p = vr.Pose6D()
    p.x, p.y, p.z, p.ax, p.ay, p.az = cartesian_positions
    return p


class ArmTeleop:
    def __init__(self, side: str, ip: str):
        self.label = f"{side.capitalize()} arm"
        self.driver = trossen_arm.TrossenArmDriver()
        self.driver.configure(
            trossen_arm.Model.pro,
            trossen_arm.StandardEndEffector.pro_base,
            ip,
            True,
        )
        relax_velocity_effort_limits(self.driver)
        self.gripper_max = self.driver.get_joint_limits()[-1].position_max
        self.engaged = False
        self.faulted = False
        self.T_offset = vr.Transform4D()
        self.vr_pose = vr.Pose6D()
        self.num_cycles = 0

    def engage(self) -> None:
        T_robot = vr.pose6d_to_transform4d(
            to_pose6d(self.driver.get_cartesian_positions())
        )
        T_vr = vr.pose6d_to_transform4d(self.vr_pose)
        self.T_offset = T_robot * T_vr.inverse()
        self.engaged = True
        print(f"{self.label} ENGAGED")

    def send_command(self) -> None:
        self.num_cycles += 1
        T_cmd = self.T_offset * vr.pose6d_to_transform4d(self.vr_pose)
        c = vr.transform4d_to_pose6d(T_cmd)
        self.driver.set_cartesian_positions(
            [c.x, c.y, c.z, c.ax, c.ay, c.az],
            trossen_arm.InterpolationSpace.cartesian,
            CMD_GOAL_TIME,
            False,
        )

    def fault(self, e: Exception) -> None:
        print(f"{self.label}: FAULT, press A to recover: {e}")
        self.faulted = True
        self.engaged = False

    def on_pose(self, pose: vr.Pose6D) -> None:
        self.vr_pose = pose
        if not self.engaged and not self.faulted:
            try:
                self.engage()
            except Exception as e:
                self.fault(e)

    def on_trigger(self, value: float) -> None:
        if self.faulted:
            return
        try:
            self.driver.set_gripper_position(value * self.gripper_max, 0.0, False)
        except Exception as e:
            self.fault(e)

    def check_released(self, controller) -> None:
        if self.engaged and not controller.is_tracked:
            self.engaged = False
            print(f"{self.label} PAUSED")

    def step(self) -> None:
        if self.engaged and not self.faulted:
            try:
                self.send_command()
            except Exception as e:
                self.fault(e)

    def recover(self) -> None:
        if not self.faulted:
            return
        try:
            self.driver.clear_error()
            move_to_start(self.driver)
            self.faulted = False
            print(f"{self.label}: fault cleared, re-grip to engage")
        except Exception as e:
            print(f"{self.label}: clear_error failed, still faulted: {e}")

    def shutdown(self) -> None:
        try:
            move_to_zeros(self.driver)
        except Exception as e:
            print(f"{self.label}: could not move to zeros (still faulted?): {e}")


if __name__ == "__main__":
    print("Initializing the drivers...")
    left = ArmTeleop("left", IP_LEFT)
    right = ArmTeleop("right", IP_RIGHT)
    arms = (left, right)

    base = trossen_base.TrossenBase()
    base.configure(use_lidar=False, clear_faults=True)

    net_config = vr.ReceiverConfig()
    net_config.port = VR_PORT
    receiver = vr.NetworkManager(net_config)

    running = True

    def on_a() -> None:
        if not any(arm.faulted for arm in arms):
            print("A pressed, but no arm is faulted")
            return
        for arm in arms:
            arm.recover()

    def on_b() -> None:
        global running
        print("Exit requested via B button")
        running = False

    try:
        print("Moving to zero positions...")
        for arm in arms:
            move_to_zeros(arm.driver)
        print("Moving to start positions...")
        for arm in arms:
            move_to_start(arm.driver)

        dispatcher = vr.Teleop()
        dispatcher.on_left_pose(left.on_pose)
        dispatcher.on_right_pose(right.on_pose)
        dispatcher.on_left_trigger(left.on_trigger)
        dispatcher.on_right_trigger(right.on_trigger)
        dispatcher.on_button_a(on_a)
        dispatcher.on_button_b(on_b)
        receiver.start()

        print(
            "Starting to teleoperate, grip: engage arm, sticks: drive/turn/lift, A: recover, "
            "B or Ctrl+C: stop"
        )
        lift_position = base.get_lift_state().position
        period = 1.0 / SEND_RATE_HZ
        t = time.monotonic()
        while running:
            dt = time.monotonic() - t
            t = time.monotonic()

            velocities = [0.0, 0.0, 0.0]
            frame = receiver.latest_frame()
            if frame is not None and receiver.get_connection_status() in (
                vr.ConnectionStatus.Connected,
                vr.ConnectionStatus.Degraded,
            ):
                dispatcher.dispatch(frame)
                left.check_released(frame.left_controller)
                right.check_released(frame.right_controller)

                left_stick = frame.left_controller.thumbstick
                right_stick = frame.right_controller.thumbstick
                velocities = [
                    BASE_VELOCITY_SCALE
                    * scale(left_stick.y_axis, BASE_MAX_LINEAR_VELOCITY),
                    BASE_VELOCITY_SCALE
                    * -scale(left_stick.x_axis, BASE_MAX_LINEAR_VELOCITY),
                    BASE_VELOCITY_SCALE
                    * -scale(right_stick.x_axis, BASE_MAX_ANGULAR_VELOCITY),
                ]
                lift_cmd = scale(right_stick.y_axis, 1.0, deadzone=LIFT_DEADZONE)
                lift_position = np.clip(
                    lift_position + np.sign(lift_cmd) * BASE_LIFT_VELOCITY * dt,
                    BASE_LIFT_POSITION_MIN,
                    BASE_LIFT_POSITION_MAX,
                )
            else:
                for arm in arms:
                    arm.engaged = False

            if not base.is_e_stopped():
                base.set_velocities(velocities)
                base.set_lift_position(lift_position, BASE_LIFT_VELOCITY)

            for arm in arms:
                arm.step()

            remaining = period - (time.monotonic() - t)
            if remaining > 0:
                time.sleep(remaining)
    except KeyboardInterrupt:
        print("Interrupted by the user")
    finally:
        receiver.stop()
        base.cleanup()
        for arm in arms:
            print(f"{arm.label}: {arm.num_cycles} cycles")
        print("Moving to zero positions...")
        for arm in arms:
            arm.shutdown()
