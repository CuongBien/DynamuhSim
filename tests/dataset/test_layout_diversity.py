"""D-LAYOUT keeps citable geometry, qualification and split membership immutable."""

import json
from collections import Counter, defaultdict
from hashlib import sha256
from pathlib import Path

import pytest
from shapely.geometry import box

from narrow_nav.dataset.catalog_release import release_blockers, verify_catalog_release
from narrow_nav.dataset.layout_diversity import (
    ND_COUNTEREXAMPLE,
    cell_key,
    corridor_variant,
    endpoints,
    near_duplicate,
    occupancy_cells,
)
from narrow_nav.dataset.master_plan import StratifiedMasterPlan, canonical_json
from narrow_nav.dataset.splits import (
    check_split_isolation,
    load_split_qa_config,
    nested_train_subsets,
)
from narrow_nav.simulation.world_geometry import WorldSpec

ROOT = Path(__file__).resolve().parents[2]
CATALOG_DIR = ROOT / "data/catalogs/p1"


@pytest.fixture(scope="module")
def base():
    return json.loads((CATALOG_DIR / "v1/catalog.json").read_text())


@pytest.fixture(scope="module")
def release():
    path = CATALOG_DIR / "v2/catalog.json"
    if not path.is_file():
        pytest.skip("p1/v2 release is not in this source checkout")
    return json.loads(path.read_text())


def test_hash_draw_and_nd_geometry(base):
    args = ("ND", 1.2, "doorway_wait", 7, base["profile"])
    first = corridor_variant(*args)
    assert canonical_json(first.parameters) == canonical_json(
        corridor_variant(*args).parameters
    )
    assert first.parameters != corridor_variant(*args[:3], 8, args[4]).parameters
    for thickness in (0.15, 0.25, 0.4):
        world = WorldSpec(
            "doorway",
            10.0,
            1.2,
            2.5,
            0.15,
            door_thickness_m=thickness,
            door_offset_y_m=0.4,
            door_rooms_m=((5.2, 4.6), (4.9, 4.9)),
        ).collision()
        aperture = world.floors[1]
        assert aperture.x_max - aperture.x_min == pytest.approx(thickness)
        assert aperture.y_max - aperture.y_min == pytest.approx(1.2)
        assert (aperture.y_min + aperture.y_max) / 2 == pytest.approx(0.4)


def test_occupancy_near_duplicate_needs_close_endpoints_and_high_iou():
    def raster(polygon):
        return occupancy_cells(
            {
                "free_space_polygon_world_m": {
                    "exterior": list(polygon.exterior.coords),
                    "holes": [],
                }
            },
            0.1,
        )

    reference = raster(box(-4, -1, 4, 1))
    ends = ([-2, 0], [2, 0])
    prior = [(reference, ends)]
    settings = {"iou": 0.95, "endpoint_distance": 0.3}
    assert near_duplicate(reference, ([-1.8, 0], [2.1, 0]), prior, **settings)
    assert not near_duplicate(reference, ([-1.6, 0], [2, 0]), prior, **settings)
    assert not near_duplicate(raster(box(-4, -1, 4.6, 1)), ends, prior, **settings)


def test_mg_coverage_swap_preserves_other_backend_slots():
    from scripts.dataset.layout_diversity import _mg_deficits, _mg_swap

    def case(name, excluded=()):
        return {
            "geometry_sha256": name,
            "backend_exclusions": dict.fromkeys(excluded, "guard"),
            "solvability": {"noncooperative_allowed": True},
        }

    backends = ("orca", "csm_jupedsim", "scripted_noncoop")
    legacy = [case("legacy")]
    selected = [
        case("full"),
        case("orca_only", ("csm_jupedsim",)),
        case("neither", backends[:2]),
    ]
    deficits = _mg_deficits([*legacy, *selected], backends, "scripted_noncoop")
    assert deficits == {"csm_jupedsim": 1}
    assert (
        _mg_swap(
            legacy,
            selected,
            case("extra", ("orca",)),
            backends,
            "scripted_noncoop",
            deficits,
        )
        == 2
    )
    assert (
        _mg_swap(
            legacy,
            selected,
            case("extra", ("csm_jupedsim",)),
            backends,
            "scripted_noncoop",
            deficits,
        )
        is None
    )


def test_released_case_payloads_and_gates(base, release):
    expected = {
        "MANIFEST.json": "b05d7b2c0ffd75c037748f0183bdd1ee2b938a9023b8ec90655214f6685793ca",
        "catalog.json": "92d024292aa80db530ca76510a7b69aa43e616df867187b525164e11102c05fc",
    }
    for file, digest in expected.items():
        assert sha256((CATALOG_DIR / "v1" / file).read_bytes()).hexdigest() == digest
    manifest = json.loads((CATALOG_DIR / "v2/MANIFEST.json").read_text())
    assert not manifest["git"]["dirty"]
    assert verify_catalog_release(CATALOG_DIR / "v2/catalog.json", repo=ROOT)
    assert not release_blockers(release)
    before = {c["case_id"]: canonical_json(c) for c in base["cases"]}
    after = {c["case_id"]: canonical_json(c) for c in release["cases"]}
    assert len(before) == 87
    assert len(after) == len(release["cases"]) > len(before)
    assert {cid: after[cid] for cid in before} == before
    assert (
        release["complexity"]["thresholds"]
        == manifest["complexity_thresholds"]["thresholds"]
    )
    assert set(release["complexity_by_case_id"]) == set(after)
    occupancy = defaultdict(list)
    layouts = release["geometry_by_layout_id"]
    new_nd = []
    rules = manifest["layout_diversity"]["rules"]
    replays = release["layout_diversity"]["witness_replays"]
    for case in release["cases"]:
        if case["case_id"] == ND_COUNTEREXAMPLE:
            continue
        raster = occupancy_cells(layouts[case["layout_id"]], rules["duplicate_grid_m"])
        prior = occupancy[cell_key(case)]
        if case["case_id"] not in before:
            assert not near_duplicate(
                raster,
                endpoints(case),
                prior,
                iou=rules["duplicate_iou"],
                endpoint_distance=rules["duplicate_endpoint_distance_m"],
            )
            assert case["solvability"]["status"] == "WITNESS"
            assert case["selection"]["mppi_screened"] is False
            runs = replays[case["case_id"]]
            assert set(release["profile"]["backends"]) <= set(runs)
            if case["solvability"]["noncooperative_allowed"]:
                assert runs["scripted_noncoop"]["ok"]
            for backend, run in runs.items():
                if (
                    run["guard_blocked_max"] >= 250
                    or run["end_reason"] == "simulation_error"
                ):
                    assert backend in case["backend_exclusions"]
            if case["scenario_card_id"] == "OS":
                width, length = case["os_parameters"]["room_nominal_m"]
                assert case["width_nominal_m"] == width
                assert abs(case["width_actual_m"] - width) <= 0.5
                assert abs(case["corridor_geometry"]["room_length_m"] - length) <= 0.5
            if case["scenario_card_id"] == "ND":
                new_nd.append(case)
                assert case["width_actual_m"] == case["width_nominal_m"]
                assert case["corridor_geometry"][
                    "min_effective_width_m"
                ] == pytest.approx(case["width_nominal_m"])
                assert case["solvability"]["nominal"]["witness"]["type"] == "temporal"
                assert 0.15 <= case["layout_parameters"]["door_thickness_m"] <= 0.40
                if case["people_count"] > 1:
                    assert (
                        case["width_nominal_m"]
                        == 2.1
                        >= case["env_rules"]["w_multi_min_m"]
                    )
        prior.append((raster, endpoints(case)))
    assert {c["width_nominal_m"] for c in new_nd} == set(base["profile"]["widths_m"])


def test_p1_v4_isolation_quotas_and_nested_train(release):
    config = load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v3.yaml")
    plan = StratifiedMasterPlan(release, config)
    assert plan.generator_version == "p1-v4"
    allocation = plan.allocation
    families = allocation.families
    assert len(families) == 12000 and plan.total_records == 24000
    assert Counter(f.part for f in families) == {
        "train": 10000,
        "val_id": 500,
        "test_id": 500,
        "test_ood_backend": 500,
        "test_ood_scenario_card": 500,
    }
    assert (
        abs(
            sum(f.stratum.cooperation_class == "NC" for f in families) / len(families)
            - 0.2
        )
        <= 0.01
    )
    assert ND_COUNTEREXAMPLE not in allocation.case_parts
    assert set(allocation.case_parts) == set(plan.cases_by_id) - {ND_COUNTEREXAMPLE}
    assert {f.case_id for f in families} == set(allocation.case_parts)
    if not release["layout_diversity"]["mg_id_backend_deficits"]:
        for part in ("train", "val_id", "test_id"):
            assert {
                f.stratum.backend
                for f in allocation.by_part[part]
                if f.stratum.scenario_card_id == "MG"
            } == {
                "orca",
                "avm_jupedsim",
                "csm_jupedsim",
                "scripted_noncoop",
            }
    records = [
        {
            "case_id": f.case_id,
            "geometry_sha256": plan.cases_by_id[f.case_id]["geometry_sha256"],
            "split": f.split,
            "branch_family_id": f.family_id,
            "split_group_id": f.family_id,
            "backend": f.stratum.backend,
            "scenario_card_id": f.stratum.scenario_card_id,
            "split_assignment": {"ood_axis": f.ood_axis},
        }
        for f in families
    ]
    assert check_split_isolation(records, config)["verified"]
    record = next(r for r in records if r["split"] == "train")
    with pytest.raises(ValueError, match="geometry .* appears in two splits"):
        check_split_isolation(
            [
                record,
                {
                    **record,
                    "case_id": "another_case",
                    "split": "val_id",
                    "branch_family_id": "other",
                    "split_group_id": "other",
                },
            ],
            config,
        )
    subsets = nested_train_subsets(allocation, set())
    assert subsets[2000] == subsets[5000][:2000] == subsets[10000][:2000]
    assert subsets[5000] == subsets[10000][:5000]
    for size, subset in subsets.items():
        cards = Counter(f.stratum.scenario_card_id for f in subset)
        assert set(cards) == {"FA", "ND", "BC", "OT", "MG", "OS"}
        assert max(cards.values()) - min(cards.values()) <= 0.01 * size + 12
