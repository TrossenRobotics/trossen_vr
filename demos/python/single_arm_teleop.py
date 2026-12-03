# Purpose:
# This script teleoperates a single arm with the right VR controller using the numerical
# inverse kinematics.
#
# Hardware setup:
# 1. A WXAI V0 arm with follower end effector and ip at 192.168.1.4
# 2. A Meta Quest running the VR Teleop app, sending to port 9000
#
# The script does the following:
# 1. Initializes and configures the driver
# 2. Moves the robot to the zero positions, then to the start positions
# 3. Until B or Ctrl+C, while the right grip is held, solves the inverse kinematics of the
#    controller pose and sends the resulting joint positions to the robot
# 4. Moves the robot back to the zero positions, also on Ctrl+C or error
# NOTE: At the zero positions, joints 1 and 2 are at their lower limits, so with a fixed
# orientation only targets above the current position are reachable. Teleop therefore starts
# from START_POSITIONS.

import time

import numpy as np
import trossen_arm
import trossen_vr as vr

START_POSITIONS = [0, np.pi / 3, np.pi / 6, np.pi / 5, 0, 0]
SEND_RATE_HZ = 100.0
GRIPPER_MAX_M = 0.04
# Maximum joint jump in rad accepted between two consecutive commands
MAX_JOINT_JUMP = 0.2


def move_to_zeros(driver: trossen_arm.TrossenArmDriver) -> None:
    print("Moving to zero positions...")
    driver.set_all_modes(trossen_arm.Mode.position)
    driver.set_all_positions(np.zeros(driver.get_num_joints()), 2.0, True)


def move_to_start(driver: trossen_arm.TrossenArmDriver) -> None:
    print("Moving to start positions...")
    driver.set_all_modes(trossen_arm.Mode.position)
    driver.set_arm_positions(START_POSITIONS, 2.0, True)


def relax_velocity_effort_limits(driver: trossen_arm.TrossenArmDriver) -> None:
    """Widen every joint's (arm and gripper) velocity/effort fault tolerance to its max so
    teleop motion and gripping don't trip a fault. Position limits still apply."""
    limits = driver.get_joint_limits()
    for limit in limits:
        limit.velocity_tolerance = limit.velocity_max
        limit.effort_tolerance = limit.effort_max
    driver.set_joint_limits(limits)


def to_pose6d(cartesian_positions) -> vr.Pose6D:
    p = vr.Pose6D()
    p.x, p.y, p.z, p.ax, p.ay, p.az = cartesian_positions
    return p


class Teleop:
    def __init__(self, driver: trossen_arm.TrossenArmDriver):
        self.driver = driver
        self.running = True
        self.engaged = False
        self.faulted = False
        self.T_offset = vr.Transform4D()
        self.vr_pose = vr.Pose6D()
        self.joint_positions_command = None
        self.num_cycles = 0
        self.num_skipped = 0

    def engage(self) -> None:
        T_robot = vr.pose6d_to_transform4d(
            to_pose6d(self.driver.get_cartesian_positions())
        )
        T_vr = vr.pose6d_to_transform4d(self.vr_pose)
        self.T_offset = T_robot * T_vr.inverse()
        self.joint_positions_command = np.array(self.driver.get_arm_positions())
        self.engaged = True
        print("Arm ENGAGED")

    def send_command(self) -> None:
        self.num_cycles += 1
        T_cmd = self.T_offset * vr.pose6d_to_transform4d(self.vr_pose)
        c = vr.transform4d_to_pose6d(T_cmd)
        target = [c.x, c.y, c.z, c.ax, c.ay, c.az]

        # Solve the inverse kinematics of the controller's target pose
        result = self.driver.solve_inverse_kinematics_numerical(target)
        joint_positions = np.array(result.joint_positions)

        # # Skip the command if the solver did not converge or the solution jumps too far
        # if (
        #     not result.converged
        #     or np.max(np.abs(joint_positions - self.joint_positions_command)) > MAX_JOINT_JUMP
        # ):
        #     self.num_skipped += 1
        #     return

        self.joint_positions_command = joint_positions
        self.driver.set_arm_positions(self.joint_positions_command, 0.0, False)

    def fault(self, e: Exception) -> None:
        print(f"FAULT, press A to recover: {e}")
        self.faulted = True
        self.engaged = False

    # Right controller pose, only dispatched while tracked (grip held)
    def on_pose(self, pose: vr.Pose6D) -> None:
        self.vr_pose = pose
        if not self.engaged and not self.faulted:
            try:
                self.engage()
            except Exception as e:
                self.fault(e)

    # Right trigger: gripper
    def on_trigger(self, value: float) -> None:
        if self.faulted:
            return
        try:
            self.driver.set_gripper_position(value * GRIPPER_MAX_M, 0.0, False)
        except Exception as e:
            self.fault(e)

    # Button A: recover from a fault
    def on_a(self) -> None:
        if not self.faulted:
            print("A pressed, but the arm is not faulted")
            return
        try:
            self.driver.clear_error()
            move_to_start(self.driver)
            self.faulted = False
            print("Fault cleared, re-grip to engage")
        except Exception as e:
            print(f"clear_error failed, still faulted: {e}")

    # Button B: exit
    def on_b(self) -> None:
        print("Exit requested via B button")
        self.running = False


if __name__ == "__main__":
    server_ip = "192.168.1.4"

    print("Initializing the driver...")
    driver = trossen_arm.TrossenArmDriver()

    print("Configuring the driver...")
    driver.configure(
        trossen_arm.Model.wxai_v0,
        trossen_arm.StandardEndEffector.wxai_v0_follower,
        server_ip,
        False,
    )
    relax_velocity_effort_limits(driver)

    net_config = vr.ReceiverConfig()
    net_config.port = 9000
    receiver = vr.NetworkManager(net_config)

    teleop = Teleop(driver)
    try:
        move_to_zeros(driver)
        move_to_start(driver)

        dispatcher = vr.Teleop()
        dispatcher.on_right_pose(teleop.on_pose)
        dispatcher.on_right_trigger(teleop.on_trigger)
        dispatcher.on_button_a(teleop.on_a)
        dispatcher.on_button_b(teleop.on_b)
        receiver.start()

        print(
            "Starting to teleoperate, hold the right grip to engage, A: recover, B or Ctrl+C: stop"
        )
        send_period = 1.0 / SEND_RATE_HZ
        last_send = time.monotonic()
        while teleop.running:
            frame = receiver.latest_frame()
            if frame is None:
                time.sleep(0.001)
                continue

            dispatcher.dispatch(frame)
            if teleop.engaged and not frame.right_controller.is_tracked:
                teleop.engaged = False
                print("Arm PAUSED")

            now = time.monotonic()
            if now - last_send >= send_period:
                last_send = now
                if teleop.engaged and not teleop.faulted:
                    try:
                        teleop.send_command()
                    except Exception as e:
                        teleop.fault(e)
    except KeyboardInterrupt:
        print("Interrupted by the user")
    finally:
        receiver.stop()
        print(
            f"Teleoperation stopped: {teleop.num_cycles} cycles, {teleop.num_skipped} skipped"
        )
        move_to_zeros(driver)
