"""Generate collision-reference fixtures from the same helper used by the demo."""

from pathlib import Path
import sys
import yaml

sys.path.insert(0, sys.argv[3])
from dual_robot_model import ROBOTS, planning_snapshot, visual_model

xml = Path(sys.argv[1]).read_text()
out = Path(sys.argv[2])
out.mkdir(parents=True, exist_ok=True)
scene = dict(
    ignore_adjacent_links=True,
    disabled_self_collisions=[["link_2", "link_4"], ["link_4", "link_6"]],
    objects=[
        dict(
            name="reference_obstacle",
            type="box",
            size=[0.2, 0.2, 0.2],
            position=[0.0, -0.9, 0.15],
        )
    ],
)
(out / "world.urdf").write_text(visual_model(xml))
world_scene = dict(scene)
world_scene["disabled_self_collisions"] = [
    [robot + "_" + a, robot + "_" + b]
    for robot in ROBOTS
    for a, b in scene["disabled_self_collisions"]
]
(out / "world.yaml").write_text(yaml.safe_dump(world_scene))
(out / "arm.urdf").write_text(xml)
(out / "clear_world.yaml").write_text(yaml.safe_dump(dict(world_scene, objects=[])))
for state, q in enumerate(
    [
        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [0.7, -0.3, 0.5, -0.8, 0.6, 0.4],
        [1.5707963267948966, 0.0, 0.0, 0.0, 0.0, 0.0],
    ]
):
    positions = [q, [-q[0], *q[1:]]]
    for active in (0, 1):
        model, environment = planning_snapshot(xml, scene, active, positions)
        (out / f"arm{active}_{state}.urdf").write_text(model)
        (out / f"arm{active}_{state}.yaml").write_text(yaml.safe_dump(environment))
