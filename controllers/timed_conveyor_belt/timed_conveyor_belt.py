from controller import Robot
import sys


START_DELAY = 10.0
AUXILIARY_START_DELAY = 10.0


robot = Robot()
timestep = int(robot.getBasicTimeStep()) or 16
motor = robot.getDevice("belt_motor")
speed = float(sys.argv[1]) if len(sys.argv) > 1 else 0.0
name = robot.getName()
motor.setPosition(float("inf"))

if name == "probe belt":
    motor.setVelocity(speed)
    print(f"TIMING probe_belt=RUN speed={speed:.3f}", flush=True)
elif name == "conveyor belt(1)":
    # This belt carries the collection crates: position them first, then stop.
    motor.setVelocity(speed)
    print(f"TIMING storage_belt=RUN speed={speed:.3f}", flush=True)
    while robot.step(timestep) != -1:
        if robot.getTime() >= START_DELAY:
            motor.setVelocity(0.0)
            print(
                f"TIMING storage_belt=STOP time={robot.getTime():.2f}",
                flush=True,
            )
            break
elif name == "conveyor belt":
    # This is the foreground item belt. It cannot move before the crates settle.
    motor.setVelocity(0.0)
    print(f"TIMING item_belt=WAIT until={START_DELAY:.1f}s", flush=True)
    while robot.step(timestep) != -1:
        if robot.getTime() >= START_DELAY:
            motor.setVelocity(speed)
            print(
                f"TIMING item_belt=START time={robot.getTime():.2f} speed={speed:.3f}",
                flush=True,
            )
            break
else:
    # The auxiliary belt is also gated so only the crate belt moves first.
    delay = AUXILIARY_START_DELAY
    motor.setVelocity(0.0)
    print(
        f"TIMING auxiliary_belt=WAIT name={name} until={delay:.1f}s",
        flush=True,
    )
    while robot.step(timestep) != -1:
        if robot.getTime() >= delay:
            motor.setVelocity(speed)
            print(
                f"TIMING auxiliary_belt=START name={name} "
                f"time={robot.getTime():.2f} speed={speed:.3f}",
                flush=True,
            )
            break

while robot.step(timestep) != -1:
    pass
