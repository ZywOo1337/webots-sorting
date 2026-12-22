from pathlib import Path
import csv
from datetime import datetime

from controller import Robot


TIME_STEP = 32
STATE_TIMEOUT = 8.0
GRASP_DISTANCE_THRESHOLD = 600.0

ARM_MOTOR_NAMES = [
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
]
GRIPPER_MOTOR_NAMES = [
    "finger_1_joint_1",
    "finger_2_joint_1",
    "finger_middle_joint_1",
]

PICK_POSE = (-1.88, -2.14, -2.38, -1.51)
LIFT_POSE = (-1.55, -1.75, -2.05, -1.25)
PLACE_POSES = {
    "red": (-1.45, -1.80, -2.10, -1.25),
    "green": (-1.25, -1.70, -1.95, -1.15),
    "blue": (-1.05, -1.60, -1.80, -1.05),
}
DEFAULT_PLACE_POSE = PLACE_POSES["red"]


def get_device(robot, name):
    try:
        device = robot.getDevice(name)
    except Exception as exc:
        print(f"DEVICE_ERROR name={name} error={exc}")
        return None
    if device is None:
        print(f"DEVICE_MISSING name={name}")
    else:
        print(f"DEVICE_OK name={name}")
    return device


class SortingController:
    def __init__(self):
        self.robot = Robot()
        self.timestep = int(self.robot.getBasicTimeStep()) or TIME_STEP
        self.arm = [get_device(self.robot, name) for name in ARM_MOTOR_NAMES]
        self.gripper = [get_device(self.robot, name) for name in GRIPPER_MOTOR_NAMES]
        self.wrist_sensor = get_device(self.robot, "wrist_1_joint_sensor")
        self.distance_sensor = get_device(self.robot, "distance sensor")

        if any(device is None for device in self.arm + self.gripper):
            raise RuntimeError("Required motor is missing; check the Robot device names")
        if self.wrist_sensor is not None:
            self.wrist_sensor.enable(self.timestep)
        if self.distance_sensor is not None:
            self.distance_sensor.enable(self.timestep)

        for motor in self.arm:
            motor.setVelocity(1.0)

        project_root = Path(__file__).resolve().parents[2]
        data_dir = project_root / "data"
        data_dir.mkdir(parents=True, exist_ok=True)
        self.log_path = data_dir / "sorting_log.csv"
        self.log_file = self.log_path.open("a", newline="", encoding="utf-8")
        self.log_writer = csv.DictWriter(
            self.log_file,
            fieldnames=[
                "run_id",
                "item_id",
                "true_class",
                "pred_class",
                "target_bin",
                "actual_bin",
                "success",
                "start_time",
                "end_time",
                "failure_reason",
            ],
        )
        if self.log_path.stat().st_size == 0:
            self.log_writer.writeheader()
            self.log_file.flush()

        self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.state = "WAIT"
        self.state_started = self.robot.getTime()
        self.action_sent = False
        self.item_id = 0
        self.item_start = None
        self.cooldown_until = 0.0
        self.failure_reason = ""

    def transition(self, new_state):
        self.state = new_state
        self.state_started = self.robot.getTime()
        self.action_sent = False
        print(f"STATE {new_state}")

    def command_pose(self, pose):
        for motor, position in zip(self.arm, pose):
            motor.setPosition(position)

    def set_gripper(self, closed):
        for motor in self.gripper:
            if closed:
                motor.setPosition(0.85)
            else:
                motor.setPosition(motor.getMinPosition())

    def pose_reached(self, pose):
        if self.wrist_sensor is None:
            return self.robot.getTime() - self.state_started > 2.0
        return abs(self.wrist_sensor.getValue() - pose[2]) < 0.08

    def timed_out(self):
        return self.robot.getTime() - self.state_started > STATE_TIMEOUT

    def write_log(self, success, reason=""):
        now = self.robot.getTime()
        self.log_writer.writerow(
            {
                "run_id": self.run_id,
                "item_id": self.item_id,
                "true_class": "",
                "pred_class": "unknown",
                "target_bin": "default",
                "actual_bin": "",
                "success": success,
                "start_time": self.item_start if self.item_start is not None else now,
                "end_time": now,
                "failure_reason": reason,
            }
        )
        self.log_file.flush()

    def run(self):
        while self.robot.step(self.timestep) != -1:
            now = self.robot.getTime()

            if self.state == "WAIT":
                if now < self.cooldown_until:
                    continue
                if self.distance_sensor is None:
                    continue
                if self.distance_sensor.getValue() < GRASP_DISTANCE_THRESHOLD:
                    self.item_id += 1
                    self.item_start = now
                    self.transition("GRASP_START")

            elif self.state == "GRASP_START":
                if not self.action_sent:
                    self.action_sent = True
                    print("GRASP_INIT")
                    self.command_pose(PICK_POSE)
                    self.transition("APPROACH")

            elif self.state == "APPROACH":
                if self.pose_reached(PICK_POSE):
                    self.set_gripper(True)
                    self.transition("PICK")
                elif self.timed_out():
                    self.failure_reason = "approach_timeout"
                    self.write_log(0, self.failure_reason)
                    self.transition("ERROR")

            elif self.state == "PICK":
                if self.robot.getTime() - self.state_started > 1.0:
                    self.command_pose(LIFT_POSE)
                    self.transition("LIFT")
                elif self.timed_out():
                    self.failure_reason = "grip_timeout"
                    self.write_log(0, self.failure_reason)
                    self.transition("ERROR")

            elif self.state == "LIFT":
                if self.pose_reached(LIFT_POSE):
                    self.command_pose(DEFAULT_PLACE_POSE)
                    self.transition("PLACE")
                elif self.timed_out():
                    self.failure_reason = "lift_timeout"
                    self.write_log(0, self.failure_reason)
                    self.transition("ERROR")

            elif self.state == "PLACE":
                if self.pose_reached(DEFAULT_PLACE_POSE):
                    self.set_gripper(False)
                    self.transition("RETURN")
                elif self.timed_out():
                    self.failure_reason = "place_timeout"
                    self.write_log(0, self.failure_reason)
                    self.transition("ERROR")

            elif self.state == "RETURN":
                if not self.action_sent:
                    self.action_sent = True
                    self.command_pose((0.0, 0.0, 0.0, 0.0))
                if self.pose_reached((0.0, 0.0, 0.0, 0.0)):
                    self.write_log(1)
                    self.cooldown_until = now + 1.0
                    self.transition("WAIT")
                elif self.timed_out():
                    self.failure_reason = "return_timeout"
                    self.write_log(0, self.failure_reason)
                    self.transition("ERROR")

            elif self.state == "ERROR":
                if not self.action_sent:
                    self.action_sent = True
                    for motor in self.arm:
                        motor.setVelocity(0.0)
                    print(f"ERROR reason={self.failure_reason}")
                if now - self.state_started > 2.0:
                    for motor in self.arm:
                        motor.setVelocity(1.0)
                    self.command_pose((0.0, 0.0, 0.0, 0.0))
                    self.cooldown_until = now + 1.0
                    self.transition("WAIT")

        self.log_file.close()


if __name__ == "__main__":
    SortingController().run()
