from controller import Robot

TIME_STEP_DEFAULT = 32
GRASP_GATE_TIME = 10.0
GRASP_DISTANCE_THRESHOLD = 600.0
GRIPPER_SETTLE_TIME = 0.12
ROTATION_TIMEOUT = 6.0
RETURN_TIMEOUT = 6.0

RELEASE_POSE = (-1.88, -2.14, -2.38, -1.51)
HOME_POSE = (0.0, 0.0, 0.0, 0.0)

robot = Robot()
timestep = int(robot.getBasicTimeStep()) or TIME_STEP_DEFAULT
arm_name = robot.getName()

arm_names = [
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
]

hand_names = [
    "finger_1_joint_1",
    "finger_2_joint_1",
    "finger_middle_joint_1",
]

arm = [robot.getDevice(name) for name in arm_names]
hand = [robot.getDevice(name) for name in hand_names]

distance_sensor = robot.getDevice("distance sensor")
wrist_sensor = robot.getDevice("wrist_1_joint_sensor")

distance_sensor.enable(timestep)
wrist_sensor.enable(timestep)

for motor in arm:
    motor.setVelocity(1.0)

def settle_steps():
    return max(1, int(round(GRIPPER_SETTLE_TIME * 1000.0 / timestep)))

state = "WAITING"
counter = 0
state_started = 0.0
gate_reported = False

print(
    f"TEACHER_BASE_OK arm={arm_name} "
    f"distance_sensor=1",
    flush=True,
)
print(
    f"TEACHER_GATE_WAIT arm={arm_name} "
    f"until={GRASP_GATE_TIME:.1f}s",
    flush=True,
)

while robot.step(timestep) != -1:
    now = robot.getTime()

    if now < GRASP_GATE_TIME:
        continue

    if not gate_reported:
        gate_reported = True
        print(
            f"TEACHER_GATE_OPEN arm={arm_name} time={now:.2f}",
            flush=True,
        )

    if counter > 0:
        counter -= 1
        continue

    if state == "WAITING":
        distance = distance_sensor.getValue()

        if distance < GRASP_DISTANCE_THRESHOLD:
            for motor in hand:
                motor.setPosition(0.85)

            print(
                f"TEACHER_GRASP arm={arm_name} "
                f"distance={distance:.1f}",
                flush=True,
            )

            counter = settle_steps()
            state = "GRASPING"
            state_started = now

    elif state == "GRASPING":
        for motor, position in zip(arm, RELEASE_POSE):
            motor.setPosition(position)

        print(
            f"TEACHER_ROTATE arm={arm_name}",
            flush=True,
        )

        state = "ROTATING"
        state_started = now

    elif state == "ROTATING":
        wrist = wrist_sensor.getValue()
        timed_out = now - state_started >= ROTATION_TIMEOUT

        if wrist < -2.3 or timed_out:
            if timed_out and wrist >= -2.3:
                print(
                    f"TEACHER_ROTATE_TIMEOUT arm={arm_name} "
                    f"wrist={wrist:.3f}",
                    flush=True,
                )

            for motor in hand:
                motor.setPosition(motor.getMinPosition())

            print(
                f"TEACHER_RELEASE arm={arm_name}",
                flush=True,
            )

            counter = settle_steps()
            state = "RELEASING"
            state_started = now

    elif state == "RELEASING":
        for motor, position in zip(arm, HOME_POSE):
            motor.setPosition(position)

        print(
            f"TEACHER_RETURN arm={arm_name}",
            flush=True,
        )

        state = "RETURNING"
        state_started = now

    elif state == "RETURNING":
        wrist = wrist_sensor.getValue()
        timed_out = now - state_started >= RETURN_TIMEOUT

        if wrist > -0.1 or timed_out:
            if timed_out and wrist <= -0.1:
                print(
                    f"TEACHER_RETURN_TIMEOUT arm={arm_name} "
                    f"wrist={wrist:.3f}",
                    flush=True,
                )

            print(
                f"TEACHER_WAITING arm={arm_name}",
                flush=True,
            )

            state = "WAITING"
            state_started = now
