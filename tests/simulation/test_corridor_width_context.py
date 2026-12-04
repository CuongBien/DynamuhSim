from pathlib import Path

import mujoco
import numpy as np
import pytest
from omegaconf import OmegaConf

from narrow_nav.core.errors import ConfigurationError
from narrow_nav.simulation.configuration import _world_spec, compose_config
from narrow_nav.simulation.geometry_inspector import inspect_world
from narrow_nav.simulation.world_builder import MJCF_ROOT, build_world

# Active minimum side-by-side passing width:
# mecanum_robot diameter (2 * 0.18 m) + human diameter (2 * 0.25 m) + 0.30 m margin = 1.16 m.
MIN_PASSING_CORRIDOR_WIDTH_M = 2 * 0.18 + 2 * 0.25 + 0.30

# Source-layout probes at solid wall faces, away from doors, bays and furniture.
# The fourth value is any widening beyond the nominal hallway width.
_PROBES = {
    "blind_corner": ((-1, 0, 1, 0), (4.2, 2.8, 0, 0), (1.2, 0, 1, 1.10)),
    "passing_bay": ((-2, 0, 1, 0), (0, 0, 1, 1.0)),
}


@pytest.mark.parametrize(
    ("world", "scenario"),
    [(world, world) for world in _PROBES],
)
@pytest.mark.parametrize(("preset", "width"), [("w120", 1.20)])
def test_width_context_compiles_and_matches_wall_faces(world, scenario, preset, width):
    overrides = [f"worlds={world}", f"scenarios={scenario}", f"corridor_width={preset}"]
    # Compose with both footprints. Compile once with the stock visual assets.
    compose_config(overrides=overrides)
    config = compose_config(overrides=[*overrides, "robots=mecanum_robot"])
    built = build_world(config)
    model = mujoco.MjModel.from_xml_string(built.mjcf, dict(built.visual_assets))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    _, resize = _world_spec(config.worlds, MJCF_ROOT, width)
    wall_group = np.array([0, 1, 0, 0, 0, 0], dtype=np.uint8)
    geom_id = np.empty(1, dtype=np.int32)
    for x, y, axis, widening in _PROBES[world]:
        origin = np.array([*resize.actor_point(x, y, 0), 0.2])
        direction = np.eye(3)[axis]
        hits = [
            mujoco.mj_ray(
                model, data, origin, sign * direction, wall_group, True, -1, geom_id
            )
            for sign in (-1, 1)
        ]
        assert min(hits) > 0, (origin, hits)
        assert sum(hits) == pytest.approx(width + widening, abs=1e-6), origin


@pytest.mark.parametrize(
    ("world", "scenario"),
    [
        ("arena_dataset", "arena_dataset"),
        ("corridor", "head_on"),
        ("corridor_i", "corridor_i"),
        ("corridor_l", "corridor_l"),
        ("intersection", "intersection"),
        *(
            (name, name)
            for name in (
                "corridor_120",
                "hospital_easy",
                "hospital_medium",
                "hospital_hard",
            )
        ),
    ],
)
def test_fixed_worlds_reject_corridor_width_context(world, scenario):
    with pytest.raises(ConfigurationError, match="no corridor-width context"):
        compose_config(
            overrides=[
                f"worlds={world}",
                f"scenarios={scenario}",
                "corridor_width=w120",
            ]
        )


def test_active_corridor_configs_satisfy_minimum_passing_width_and_restore_archive():
    repo = MJCF_ROOT.parents[1]
    configs_root = repo / "configs"
    mecanum_cfg = OmegaConf.load(configs_root / "robots" / "mecanum_robot.yaml")
    head_on_cfg = OmegaConf.load(configs_root / "scenarios" / "head_on.yaml")
    expected_min = (
        2 * float(mecanum_cfg.radius_m)
        + 2 * float(head_on_cfg.human_profile.radius_m)
        + 0.30
    )
    assert expected_min == pytest.approx(MIN_PASSING_CORRIDOR_WIDTH_M)

    for preset_path in sorted((configs_root / "corridor_width").glob("*.yaml")):
        preset_cfg = OmegaConf.load(preset_path)
        assert float(preset_cfg.width_m) >= expected_min - 1e-9, preset_path.name

    for world_path in sorted((configs_root / "worlds").glob("*.yaml")):
        world_cfg = OmegaConf.load(world_path)
        world_id = str(world_cfg.id)
        if world_id.startswith("arena_"):
            continue
        if "width_m" in world_cfg and world_cfg.width_m is not None:
            assert float(world_cfg.width_m) >= expected_min - 1e-9, world_id
        elif "width_bands" in world_cfg and world_cfg.width_bands is not None:
            for bands in world_cfg.width_bands.values():
                for low, high in bands:
                    assert float(high) - float(low) >= expected_min - 1e-9, world_id
        else:
            geometry_id = str(
                world_cfg.get("geometry_id")
                or ("hospital_medium" if world_id.startswith("hospital_") else world_id)
            )
            collision = inspect_world(MJCF_ROOT / "worlds" / geometry_id / "main.xml")
            assert collision.clear_width(0.0) >= expected_min - 1e-9, world_id

    archived_worlds = (
        "corridor_070",
        "corridor_090",
        "school_arena",
        "school_arena_1",
        "school_arena_hunav",
        "school_floor",
    )
    restore_root = Path(repo / "restore")
    for world_id in archived_worlds:
        assert not (configs_root / "worlds" / f"{world_id}.yaml").exists()
        assert not (configs_root / "scenarios" / f"{world_id}.yaml").exists()
        assert not (MJCF_ROOT / "worlds" / world_id).exists()
        assert (restore_root / "configs" / "worlds" / f"{world_id}.yaml").exists()
        assert (restore_root / "configs" / "scenarios" / f"{world_id}.yaml").exists()
        assert (
            restore_root / "sim" / "mujoco" / "worlds" / world_id / "main.xml"
        ).exists()
    assert not (configs_root / "scenarios" / "school_floor_baseline.yaml").exists()
    assert (
        restore_root / "configs" / "scenarios" / "school_floor_baseline.yaml"
    ).exists()
    for preset in ("w070", "w090"):
        assert not (configs_root / "corridor_width" / f"{preset}.yaml").exists()
        assert (
            restore_root / "configs" / "corridor_width" / f"{preset}.yaml"
        ).exists()
