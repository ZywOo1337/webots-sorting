# Webots three-color sorting baseline

## Environment

- Webots R2025a
- Python 3.10.x
- Controller: `controllers/teacher_grasper/teacher_grasper.py` (distance-sensor driven; no camera dependency)
- World: `worlds/sorting.wbt`

## Run

Open `worlds/sorting.wbt` in Webots. In `Tools -> Preferences -> Python command`, select the Python interpreter used by the controller (the project virtual environment is recommended). Press Reset, then Run.

The world keeps UR3e, UR5e, and UR10e arms with the official UR/Robotiq PROTO interfaces, but uses a lightweight custom floor, supply platform, three physical bin frames, and red, green, and blue test objects. Each arm uses its distance sensor to trigger the preserved grasp, rotate, release, and return sequence.

## Tune before experiments

Adjust `PICK_POSE`, `LIFT_POSE`, and `PLACE_POSES` in the controller after checking the real arm motion.

The teacher controller intentionally has no camera or color-recognition dependency; `color_randomizer` remains available as the supervisor controller for assigning the three block colors.

## Required extensions

Add enough objects for the required three test groups, preserve failed samples, and compare a baseline parameter set with an improved parameter set. Keep the teacher-provided and open-source portions separate from personal modifications in the report.
