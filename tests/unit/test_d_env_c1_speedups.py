"""D-ENV C1 speed-ups are bit-identical to the code they replace (researcher C0a, 2026-12-07)."""

from __future__ import annotations

import numpy as np
import pytest

from narrow_nav.visualization import human_animation as ha


@pytest.mark.parametrize("shapes", [((3,), (3,)), ((7, 3), (7, 3)), ((3,), (9, 3)), ((9, 3), (3,)), ((2, 5, 3), (2, 5, 3))])
def test_cross_matches_numpy_bit_for_bit(shapes):
    rng = np.random.default_rng(11)
    for _ in range(2000):
        a = rng.normal(size=shapes[0]) * 10 ** rng.uniform(-8, 3)
        b = rng.normal(size=shapes[1]) * 10 ** rng.uniform(-8, 3)
        ref, mine = np.cross(a, b), ha._cross(a, b)
        assert ref.shape == mine.shape and ref.dtype == mine.dtype
        assert ref.tobytes() == mine.tobytes()


def test_forward_kinematics_matches_the_np_cross_version(monkeypatch):
    rng = np.random.default_rng(5)
    n = 24
    parents = np.array([-1, *rng.integers(0, np.arange(1, n))])
    depth = np.zeros(n, dtype=int)
    for k in range(1, n):
        depth[k] = depth[parents[k]] + 1
    levels = [np.nonzero(depth == d)[0] for d in range(depth.max() + 1)]
    for _ in range(50):
        pos = rng.normal(size=(n, 3))
        quat = ha.normalize(rng.normal(size=(n, 4)))
        origin, heading = rng.normal(size=3), float(rng.uniform(-3.2, 3.2))
        fast = ha.forward_kinematics(pos, quat, parents, levels, origin, heading)
        with monkeypatch.context() as m:
            m.setattr(ha, "_cross", np.cross)
            ref = ha.forward_kinematics(pos, quat, parents, levels, origin, heading)
        assert all(x.tobytes() == y.tobytes() for x, y in zip(fast, ref, strict=True))


def test_vectorised_penetration_prefilter_matches_the_pair_loop():
    mujoco = pytest.importorskip("mujoco")
    from narrow_nav.simulation.mujoco.adapter import GEOMETRY_TOLERANCE_M, MuJoCoAdapter

    geoms = "".join(
        f'<body name="b{k}" pos="{k * 0.3} 0 0.5"><freejoint/><geom type="{t}" size="{s}"/></body>'
        for k, (t, s) in enumerate([("sphere", "0.2"), ("capsule", "0.1 0.3"), ("box", "0.2 0.1 0.3"),
                                    ("sphere", "0.15"), ("cylinder", "0.1 0.2"), ("box", "0.1 0.1 0.1")])
    )
    model = mujoco.MjModel.from_xml_string(f"<mujoco><worldbody>{geoms}</worldbody></mujoco>")
    data = mujoco.MjData(model)

    def loop(geoms_a, geoms_b, tol=GEOMETRY_TOLERANCE_M):
        for ga in geoms_a:
            pa, ra = data.geom_xpos[ga], float(model.geom_rbound[ga])
            for gb in geoms_b:
                pb = data.geom_xpos[gb]
                dx, dy, dz = (float(pa[i] - pb[i]) for i in range(3))
                limit = ra + float(model.geom_rbound[gb]) + 0.02
                if dx * dx + dy * dy + dz * dz > limit * limit:
                    continue
                if float(mujoco.mj_geomDistance(model, data, ga, gb, 0.05, None)) < -tol:
                    return True
        return False

    rng = np.random.default_rng(2)
    adapter = MuJoCoAdapter.__new__(MuJoCoAdapter)
    seen = set()
    for _ in range(300):
        data.qpos[:] = 0.0
        for k in range(6):
            data.qpos[7 * k: 7 * k + 3] = rng.uniform(-0.6, 0.6, 3)
            data.qpos[7 * k + 3: 7 * k + 7] = ha.normalize(rng.normal(size=4))
        mujoco.mj_forward(model, data)
        a, b = (0, 1, 2), (3, 4, 5)
        got = MuJoCoAdapter._geoms_penetrate_any(adapter, model, data, a, b)
        assert got == loop(a, b)
        seen.add(got)
    assert seen == {True, False}
