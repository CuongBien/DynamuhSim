"""Deterministic RGB scene appearance applied to native render properties."""

from random import Random

import mujoco


def apply_appearance(model: mujoco.MjModel, seed: int) -> None:
    rng = Random(seed)
    styles = {
        "floor": ((0.42, 0.66), (0.42, 0.64), (0.41, 0.63)),
        "wall": ((0.49, 0.77), (0.52, 0.78), (0.53, 0.80)),
        "obstacle": ((0.39, 0.68), (0.41, 0.67), (0.38, 0.66)),
    }
    colors = {key: [rng.uniform(*bounds) for bounds in style] for key, style in styles.items()}
    materials = {}
    for index, body_id in enumerate(model.geom_bodyid):
        if body_id != 0 or model.geom_rgba[index, 3] <= 0.0:
            continue
        if model.geom_type[index] == mujoco.mjtGeom.mjGEOM_PLANE:
            key = "floor"
        elif model.geom_group[index] == 1:
            key = "wall"
        elif model.geom_group[index] == 3 or model.geom_contype[index]:
            key = "obstacle"
        else:
            continue
        model.geom_rgba[index, :3] = colors[key]
        material = model.geom_matid[index]
        if material >= 0:
            materials.setdefault(material, key)
    for material, key in materials.items():
        model.mat_rgba[material, :3] = colors[key]
        if any(texture >= 0 for texture in model.mat_texid[material]):
            model.mat_texrepeat[material] *= rng.uniform(0.8, 1.2)

    for index in range(model.nskin):
        model.skin_rgba[index, :3] = [rng.uniform(0.63, 1.0) for _ in range(3)]
        material = model.skin_matid[index]
        if material >= 0 and material not in materials:
            model.mat_rgba[material, :3] = model.skin_rgba[index, :3]
    for index in range(model.nlight):
        model.light_diffuse[index] *= rng.uniform(0.78, 1.18)
        model.light_ambient[index] *= rng.uniform(0.87, 1.12)
        model.light_dir[index, :2] += [rng.uniform(-0.18, 0.18) for _ in range(2)]
