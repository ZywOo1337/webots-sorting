from controller import Supervisor
import random


COLORS = {
    "RED": [0.90, 0.03, 0.03],
    "GREEN": [0.03, 0.80, 0.08],
    "BLUE": [0.03, 0.18, 0.90],
}


robot = Supervisor()
timestep = int(robot.getBasicTimeStep()) or 2
root_children = robot.getRoot().getField("children")
items = []

for index in range(root_children.getCount()):
    node = root_children.getMFNode(index)
    name_field = node.getField("name")
    if name_field is None:
        continue
    name = name_field.getSFString()
    if not (name.startswith("sorting_") and "_item" in name):
        continue

    children = node.getField("children")
    if children is None or children.getCount() == 0:
        continue
    shape = children.getMFNode(0)
    appearance_field = shape.getField("appearance")
    if appearance_field is None:
        continue
    appearance = appearance_field.getSFNode()
    if appearance is None:
        continue
    base_color = appearance.getField("baseColor")
    if base_color is not None:
        items.append((name, base_color))


if robot.step(timestep) != -1 and items:
    labels = list(COLORS) * (len(items) // len(COLORS))
    labels.extend(list(COLORS)[: len(items) % len(COLORS)])
    random.SystemRandom().shuffle(labels)

    counts = {label: 0 for label in COLORS}
    for (_, base_color), label in zip(items, labels):
        base_color.setSFVec3f(COLORS[label])
        counts[label] += 1

    print(
        f"COLOR_RANDOMIZED total={len(items)} "
        f"RED={counts['RED']} GREEN={counts['GREEN']} BLUE={counts['BLUE']}",
        flush=True,
    )


while robot.step(timestep) != -1:
    pass
