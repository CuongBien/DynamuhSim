"""Immutable logical plan records, independent of runtime, workers and batch size."""

import json
import os
from collections import Counter, defaultdict
from copy import deepcopy
from hashlib import sha256
from itertools import product
from pathlib import Path
from tempfile import NamedTemporaryFile

from narrow_nav.core.metadata import EpisodeMetadata
from narrow_nav.core.seed import derive_seed, make_rng
from narrow_nav.core.validation import integer, uint64
from narrow_nav.evaluation.scenario_cards import fingerprint

from .env_rules import nominal_width, validate_catalog_env_rules
from .human_lanes import validate_catalog_human_lanes

GENERATOR_VERSION = "p1-v1"
# INTEGRATE (2026-12-08): catalog block of the dataset v1 release and its plan generator.
DATASET_V1_RELEASE = "dataset_v1_release"
COLLECTION_GENERATOR_VERSION = "p1-v8"
# Researcher Q1 (2026-12-09): p1-v8 keeps the p1-v7 allocation (families, splits, seeds) and
# adds the P5 goal termination to every record runtime. p1-v7 stays buildable for audit.
COLLECTION_ALLOCATION_VERSION = "p1-v7"
COLLECTION_GENERATORS = ("p1-v7", "p1-v8")
REPO_ROOT = Path(__file__).resolve().parents[3]
STREAMS = ("spawn", "sensor", "robot_policy", "human_backend", "engine")


def canonical_json(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


class MasterEpisodePlan:
    def __init__(self, catalog):
        if (
            catalog.get("schema_version") != 1
            or catalog.get("generator_version") != GENERATOR_VERSION
            or catalog.get("catalog_sha256")
            != fingerprint(
                {
                    key: value
                    for key, value in catalog.items()
                    if key != "catalog_sha256"
                }
            )
        ):
            raise ValueError("catalog schema or fingerprint mismatch")
        if catalog.get("layout_diversity") and type(self) is MasterEpisodePlan:
            raise ValueError("this catalog requires a geometry-isolated stratified plan")
        # D13-PROD lane rule: no human endpoint inside the inflated walls.
        validate_catalog_human_lanes(catalog)
        validate_catalog_env_rules(catalog)
        self.catalog = deepcopy(catalog)
        profile = self.catalog["profile"]
        self.catalog_sha256 = self.catalog["catalog_sha256"]
        self.master_seed = uint64(profile["master_seed"])
        self.evaluation_families = {
            split: integer(profile["evaluation_families"][split], f"{split} families")
            for split in ("validation", "test")
        }
        self.anchor_ns = integer(
            profile["branch_anchor_candidate_ns"], "branch anchor ns", minimum=1
        )
        self.schedules = tuple(
            sorted(
                profile["branch_schedules"].items(),
                key=lambda item: (item[0] != "reference", item[0]),
            )
        )
        interventions = [fingerprint(schedule) for _, schedule in self.schedules]
        if not interventions or len(set(interventions)) != len(interventions):
            raise ValueError("branch schedules must be nonempty and distinct")
        self.cases = self.catalog["cases"]
        # Set by the CLI preflight when the catalog comes from a release directory
        # (data/catalogs/p1/v<N>); then every plan header records its path and file SHA-256.
        self.catalog_release = None
        profiles = profile["unqualified_cooperation_profiles"]
        backends = profile["backends"]
        native = tuple(
            (profiles[(backend_index + phase) % len(profiles)], backend)
            for phase in range(len(profiles))
            for backend_index, backend in enumerate(backends)
        )
        self.assignments = self._with_noncooperative(native, profile)
        if not self.cases or not self.assignments:
            raise ValueError("plan needs cases, backends and candidate profiles")
        self.plan_id = fingerprint(
            (GENERATOR_VERSION, self.catalog_sha256, self.master_seed)
        )

    @staticmethod
    def _with_noncooperative(native, profile):
        """Spread optional non-cooperative slots evenly among the native assignments.

        Even spacing keeps the class present in short prefixes, including the fixed
        validation and test families at the start of every snapshot.
        """
        extra = profile.get("noncooperative")
        if extra is None:
            return native
        slots = integer(extra["assignment_slots"], "noncooperative slots", minimum=1)
        total = len(native) + slots
        positions = {(slot + 1) * total // slots - 1 for slot in range(slots)}
        control = (extra["candidate_class"], extra["backend"])
        remaining = iter(native)
        return tuple(
            control if index in positions else next(remaining) for index in range(total)
        )

    def snapshot_size(self, requested_size):
        """Round a positive size up to the boundary of an entire paired family."""
        size = integer(requested_size, "requested size", minimum=1)
        family_size = len(self.schedules)
        return ((size + family_size - 1) // family_size) * family_size

    def record(self, logical_index):
        index = integer(logical_index, "logical index", minimum=1)
        family_index, member = divmod(index - 1, len(self.schedules))
        cycle, case_index = divmod(family_index, len(self.cases))
        case = self.cases[case_index]
        profile, backend = self.assignments[
            (cycle + case_index // 6 + case_index % 6) % len(self.assignments)
        ]
        split = (
            "validation"
            if family_index < self.evaluation_families["validation"]
            else (
                "test"
                if family_index < sum(self.evaluation_families.values())
                else "train"
            )
        )
        family_id = fingerprint((self.plan_id, "family", family_index + 1))
        seed = int.from_bytes(
            sha256(
                f"narrow_nav/{GENERATOR_VERSION}/{self.master_seed}/{family_index + 1}".encode()
            ).digest()[:8],
            "big",
        )
        return self._member_record(
            index=index,
            member=member,
            case=case,
            backend=backend,
            profile=profile,
            split=split,
            family_id=family_id,
            seed=seed,
        )

    def _member_record(
        self, *, index, member, case, backend, profile, split, family_id, seed
    ):
        """Resolve one family member from its locked case, assignment, split and seed."""
        name, intervention = self.schedules[member]
        scope_seeds = {
            stream: {"global": derive_seed(seed, stream)} for stream in STREAMS
        }
        runtime = deepcopy(case["base_runtime_config"])
        runtime["seed"] = seed
        runtime["humans"] = deepcopy(case["backend_configs"][backend])
        rng_provenance, people = {}, []
        for actor in runtime["scenarios"]["humans"]:
            entity_id = actor["id"]
            scope = f"entity.{entity_id}"
            rng = make_rng(seed, "spawn", scope)
            scope_seeds["spawn"][scope] = derive_seed(seed, "spawn", scope)
            offset = rng.random() * case["spawn_jitter_m"][entity_id]
            displacement = [
                component * offset
                for component in case["spawn_jitter_direction"][entity_id]
            ]
            for axis, value in enumerate(displacement):
                actor["initial_pose"][axis] += value
            pact = case["actors"][entity_id]
            pose = [*pact["pose_world_m_rad"]]
            for axis, value in enumerate(displacement):
                pose[axis] += value
            rng_provenance[entity_id] = {
                "scope": scope,
                "draw_count": 1,
                "offset_world_xy_m": displacement,
            }
            people.append(
                {
                    "entity_id": entity_id,
                    "group_id": pact["group_id"],
                    "pose_world_m_rad": pose,
                    "goal_world_m": pact["goal_world_m"],
                    "initial_velocity_world_mps_radps": pact[
                        "initial_velocity_world_mps_radps"
                    ],
                    "preferred_speed_mps": pact["preferred_speed_mps"],
                    "cooperation_profile_candidate": profile,
                }
            )
        branch = {
            "name": name,
            "anchor_candidate_ns": self.catalog["profile"][
                "branch_anchor_candidate_ns"
            ],
            "schedule": intervention,
            "qualification": "PLANNED_ONLY",
        }
        branch["schedule_id"] = fingerprint((self.anchor_ns, intervention))
        runtime = self._collection_runtime(runtime, case, backend=backend, profile=profile, seed=seed)
        config_hash = fingerprint(runtime)
        geom = self.catalog["geometry_by_layout_id"][case["layout_id"]]
        robot = case["actors"]["robot"]
        complexity = (
            self.catalog["complexity_by_case_id"][case["case_id"]]
            if "complexity_by_case_id" in self.catalog else case.get("complexity")
        )
        result = {
            "schema_version": 1,
            "generator_version": GENERATOR_VERSION,
            "logical_index": index,
            "planned_id": fingerprint((family_id, branch["schedule_id"])),
            "episode_seed": seed,
            "seed_streams": scope_seeds,
            "rng_provenance": {
                "spawn": {"generator": "random.Random", "actors": rng_provenance},
                "runtime_rng": "Reset with recorded stream seeds; in-episode state belongs to TASK 09.09.",
            },
            "branch_family_id": family_id,
            "split_group_id": family_id,
            "split": split,
            "branch": branch,
            "execution_key": fingerprint((config_hash, branch["schedule_id"])),
            "catalog_sha256": self.catalog_sha256,
            "provenance_ref": "catalog.provenance",
            "case_id": case["case_id"],
            "scenario_card_id": case["scenario_card_id"],
            "interaction": case["interaction"],
            "world_id": case["world_id"],
            "layout_id": case["layout_id"],
            "geometry_sha256": case["geometry_sha256"],
            "corridor_geometry": case["corridor_geometry"],
            # D-ENV E3: strata use the nominal width; the corridor may be widened.
            **(
                {"width_nominal_m": case["width_nominal_m"], "width_actual_m": case["width_actual_m"]}
                if "width_nominal_m" in case
                else {}
            ),
            # Pre-collection complexity tag (2026-12-07 PM), copied to the episode summary.
            **(
                {"complexity": {k: complexity[k] for k in ("version", "complexity_score", "complexity_tier", "factor_scores")}}
                if complexity is not None
                else {}
            ),
            "navigable_area_m2": geom["navigable_area_m2"],
            "shortest_feasible_path_m": case["shortest_feasible_path_m"],
            "timeout_s": case["timeout_s"],
            "robot_init_state": robot,
            "human_init_state": {
                "people_count": case["people_count"],
                "actors": people,
            },
            "feasibility_class": case["feasibility"]["classification"],
            "backend": backend,
            "cooperation_profile_candidate": profile,
            "release_eligibility": "REQUIRES_TASK_09_02",
            "resolved_runtime_config": runtime,
            "config_sha256": config_hash,
        }
        return deepcopy(result)

    def _collection_runtime(self, runtime, case, *, backend, profile, seed):
        """Runtime stored in a record; plans before p1-v7 keep the catalog base runtime."""
        return runtime

    def records(self, first, last):
        integer(first, "first logical index", minimum=1)
        integer(last, "last logical index", minimum=first)
        return (self.record(index) for index in range(first, last + 1))

    def header(self, requested_size):
        return {
            "schema_version": 1,
            "generator_version": GENERATOR_VERSION,
            "plan_id": self.plan_id,
            "catalog_sha256": self.catalog_sha256,
            "requested_size": requested_size,
            "record_count": self.snapshot_size(requested_size),
            "family_size": len(self.schedules),
            "evaluation_families": dict(self.evaluation_families),
            "qualification": "PROVISIONAL_LOCAL",
            **({"catalog_release": self.catalog_release} if self.catalog_release else {}),
        }

    def verify_snapshot(self, path, *, window=None):
        """Regenerate each record, check its identity/order and reject duplicates."""
        seen = set()
        with path.open(encoding="utf-8") as snapshot:
            header = json.loads(snapshot.readline())
            if header != self.header(header["requested_size"]):
                raise ValueError("snapshot header does not match the frozen plan")
            if window is not None and not 1 <= window <= header["record_count"]:
                raise ValueError("prefix is outside the snapshot")
            counts = self.new_coverage(window or header["record_count"])
            for index, line in enumerate(snapshot, 1):
                if index > header["record_count"]:
                    raise ValueError("snapshot contains extra records")
                actual = json.loads(line)
                key = actual["execution_key"]
                if key in seen:
                    raise ValueError(f"duplicate execution key at index {index}")
                seen.add(key)
                if canonical_json(actual) != canonical_json(self.record(index)):
                    raise ValueError(
                        f"snapshot record {index} differs from the frozen plan"
                    )
                if index <= counts.size:
                    counts.add(actual)
            if len(seen) != header["record_count"]:
                raise ValueError("snapshot ended before the declared count")
        return {
            "header": header,
            "coverage": counts.report(),
            "verified_records": len(seen),
        }

    def new_coverage(self, size):
        return Coverage(self, size)

    def write_snapshot(self, destination, requested_size, *, previous=None):
        header = self.header(requested_size)
        if previous is not None:
            old = self.verify_snapshot(previous)["header"]
            if header["record_count"] <= old["record_count"]:
                raise ValueError("extend requires a larger whole-family snapshot")
        write_new_jsonlines(
            destination, header, self.records(1, header["record_count"])
        )
        return header


class Coverage:
    """Account for present, eligible-but-missing, and out-of-catalog combinations."""

    def __init__(self, plan, size):
        self.size = size
        self.plan = plan
        self.marginals = defaultdict(Counter)
        self.present = set()

    def add(self, record):
        values = {
            "card": record["scenario_card_id"],
            "backend": record["backend"],
            "profile_candidate": record["cooperation_profile_candidate"],
            "split": record["split"],
            "width_m": str(nominal_width(record)),
            "interaction": record["interaction"],
            "feasibility": record["feasibility_class"],
            "people_count": str(record["human_init_state"]["people_count"]),
        }
        for name, value in values.items():
            self.marginals[name][value] += 1
        self.present.add(
            (
                record["case_id"],
                record["backend"],
                record["cooperation_profile_candidate"],
            )
        )

    def report(self):
        eligible = {
            (case["case_id"], backend, profile)
            for case in self.plan.cases
            for profile, backend in self.plan.assignments
        }
        widths = self.plan.catalog["profile"]["widths_m"]
        present_widths = {
            (case["interaction"], nominal_width(case))
            for case in self.plan.cases
        }
        outside = (
            set(product({interaction for interaction, _ in present_widths}, widths))
            - present_widths
        )
        return {
            "record_count": self.size,
            "marginals": dict(self.marginals),
            "eligible_combinations": len(eligible),
            "observed_combinations": len(self.present),
            "missing_catalog_combinations": sorted(eligible - self.present),
            "out_of_catalog_interaction_width_combinations": sorted(outside),
            "fixed_eval_included": self.size
            >= sum(self.plan.evaluation_families.values()) * len(self.plan.schedules),
            "cooperation_qualification": "All H1/H2/H3 allocations are candidates until TASK 09.02. NC allocations are the scripted_noncoop control.",
        }


SPLIT_GENERATOR_VERSION = "p1-v2"


class StratifiedMasterPlan(MasterEpisodePlan):
    """D18 plan: fixed stratified splits, held-out OOD axes and a nested training order.

    The catalog and per-family record content are those of ``p1-v1``; only the assignment of
    case, backend, cooperation class, split and seed to each family differs (see
    ``narrow_nav.dataset.splits``). Logical order: ``val_id``, ``test_id``, ``test_ood``
    (backend axis, then scenario-card axis), then ``train`` in its interleaved order. The
    members of a family stay contiguous, as in ``p1-v1``. The plan is finite.
    """

    def __init__(self, catalog, split_config, collection_generator=COLLECTION_GENERATOR_VERSION):
        from narrow_nav.dataset.splits import SplitAllocation, validate_split_config

        super().__init__(catalog)
        self.split_config = validate_split_config(deepcopy(split_config))
        self.split_config_sha256 = fingerprint(self.split_config)
        isolated = self.split_config["splits"].get("case_isolation") == "geometry_sha256"
        if bool(catalog.get("layout_diversity")) != isolated:
            raise ValueError("catalog and plan geometry-isolation requirements differ")
        # D-ENV E7: the card-balanced design (OS card, OS-pattern strata) is plan p1-v3.
        self.generator_version = SPLIT_GENERATOR_VERSION
        world_catalog = bool(catalog.get("world_diversity"))
        if world_catalog != bool(self.split_config["splits"].get("novelty")):
            raise ValueError("D-WORLD catalog and novelty allocation must be used together")
        world2_catalog = catalog.get("world_diversity_v2")
        if bool(world2_catalog) != bool(self.split_config["splits"].get("world2")):
            raise ValueError("p1/v4 catalog and p1-v6 split policy must be used together")
        # INTEGRATE (2026-12-08): catalog p1/v5 and plan p1-v7 (dataset v1 final).
        self.release_v1 = catalog.get(DATASET_V1_RELEASE)
        if self.release_v1:
            if collection_generator not in COLLECTION_GENERATORS:
                raise ValueError(f"dataset v1 plans are {COLLECTION_GENERATORS}, not {collection_generator!r}")
            self.generator_version = collection_generator
            if self.split_config != self.release_v1["split_config"]:
                raise ValueError("p1-v7 split policy differs from the catalog pin")
        elif world2_catalog:
            self.generator_version = "p1-v6"
            if self.split_config != world2_catalog["split_config"]:
                raise ValueError("p1-v6 split policy differs from the catalog pin")
        elif world_catalog:
            self.generator_version = "p1-v5"
        elif isolated:
            self.generator_version = "p1-v4"
        elif self.split_config["splits"].get("cell_weighting") == "equal_per_card":
            self.generator_version = "p1-v3"
        # Families, splits and seeds follow the allocation identity; p1-v8 reuses p1-v7's.
        self.allocation_version = COLLECTION_ALLOCATION_VERSION if self.release_v1 else self.generator_version
        self.allocation_id = fingerprint(
            (
                self.allocation_version,
                self.catalog_sha256,
                self.master_seed,
                self.split_config_sha256,
            )
        )
        self.goal_termination_pin = None
        if self.release_v1 and self.generator_version == "p1-v8":
            from .goal_termination import goal_termination_pin

            self.goal_termination_pin = goal_termination_pin(REPO_ROOT)
            self.plan_id = fingerprint((self.generator_version, self.allocation_id, self.goal_termination_pin))
        else:
            self.plan_id = self.allocation_id
        self.collection_runtime_pin = None
        if self.release_v1:
            from .collection_runtime import collection_runtime_pin

            pinned = self.release_v1["collection_runtime"]
            current = collection_runtime_pin(self.catalog)
            if {k: pinned[k] for k in current} != current:
                raise ValueError("p1-v7 collection runtime differs from the catalog pin")
            self.collection_runtime_pin = pinned
            excluded = set(self.release_v1["excluded_cases"])
            allocation_catalog = {
                **self.catalog, "cases": [c for c in self.catalog["cases"] if c["case_id"] not in excluded],
            }
            self.allocation = SplitAllocation(allocation_catalog, self.split_config, self.allocation_id)
            if self.allocation.eval_iou_by_geometry != self.release_v1["eval_iou_by_geometry"]:
                raise ValueError("p1-v7 allocation differs from the catalog eval geometry map")
        else:
            self.allocation = SplitAllocation(self.catalog, self.split_config, self.allocation_id)
        if (world2_catalog and not self.release_v1
                and self.allocation.eval_iou_by_geometry != world2_catalog["eval_iou_by_geometry"]):
            raise ValueError("p1-v6 allocation differs from the catalog eval geometry map")
        self.cases_by_id = {case["case_id"]: case for case in self.cases}
        self.total_records = len(self.allocation.families) * len(self.schedules)

    def snapshot_size(self, requested_size):
        size = super().snapshot_size(requested_size)
        if size > self.total_records:
            raise ValueError(f"the plan holds {self.total_records} records")
        return size

    def record(self, logical_index):
        index = integer(logical_index, "logical index", minimum=1)
        if index > self.total_records:
            raise ValueError("logical index is outside the plan")
        family_index, member = divmod(index - 1, len(self.schedules))
        family = self.allocation.families[family_index]
        seed = int.from_bytes(
            sha256(
                f"narrow_nav/{self.allocation_version}/{self.master_seed}/{family.family_id}".encode()
            ).digest()[:8],
            "big",
        )
        result = self._member_record(
            index=index,
            member=member,
            case=self.cases_by_id[family.case_id],
            backend=family.stratum.backend,
            profile=family.stratum.cooperation_class,
            split=family.split,
            family_id=family.family_id,
            seed=seed,
        )
        result["schema_version"] = 2
        result["generator_version"] = self.generator_version
        result["split_config_sha256"] = self.split_config_sha256
        if self.collection_runtime_pin is not None:
            result["collection_runtime_version"] = self.collection_runtime_pin["version"]
        result["split_assignment"] = {
            "part": family.part,
            "ood_axis": family.ood_axis,
            "stratum": family.stratum.as_dict(),
            "stratum_rank": family.stratum_rank,
            "part_rank": family.part_rank,
            "is_reserve": family.is_reserve,
        }
        return result

    def header(self, requested_size):
        return {
            "schema_version": 2,
            "generator_version": self.generator_version,
            "plan_id": self.plan_id,
            "catalog_sha256": self.catalog_sha256,
            "split_config_sha256": self.split_config_sha256,
            "requested_size": requested_size,
            "record_count": self.snapshot_size(requested_size),
            "family_size": len(self.schedules),
            "total_records": self.total_records,
            "split_parts": self.allocation.summary(),
            "train_nested_sizes": list(self.allocation.train_nested_sizes),
            "qualification": "PROVISIONAL_LOCAL",
            **({"catalog_release": self.catalog_release} if self.catalog_release else {}),
            **(
                {"collection_runtime": self.collection_runtime_pin,
                 "excluded_cases": sorted(self.release_v1["excluded_cases"])}
                if self.collection_runtime_pin is not None
                else {}
            ),
            **(
                {"allocation": {"generator_version": self.allocation_version, "allocation_id": self.allocation_id},
                 "goal_termination": self.goal_termination_pin}
                if self.goal_termination_pin is not None
                else {}
            ),
        }

    def _collection_runtime(self, runtime, case, *, backend, profile, seed):
        if self.collection_runtime_pin is None:
            return runtime
        from .collection_runtime import resolve_collection_runtime

        out = resolve_collection_runtime(
            runtime, case, backend=backend, cooperation_class=profile, episode_seed=seed,
            catalog=self.catalog,
        )
        if self.goal_termination_pin is not None:
            from .goal_termination import apply_goal_termination

            out = apply_goal_termination(out, self.goal_termination_pin)
        return out

    def new_coverage(self, size):
        return SplitCoverage(self, size)


class SplitCoverage:
    """Per-split marginals of a v2 snapshot prefix."""

    def __init__(self, plan, size):
        self.plan = plan
        self.size = size
        self.marginals = defaultdict(lambda: defaultdict(Counter))
        self.families = defaultdict(set)

    def add(self, record):
        split = record["split"]
        values = {
            "card": record["scenario_card_id"],
            "width_m": str(nominal_width(record)),
            "backend": record["backend"],
            "cooperation_class": record["cooperation_profile_candidate"],
            "ood_axis": str(record["split_assignment"]["ood_axis"]),
            "case": record["case_id"],
        }
        for name, value in values.items():
            self.marginals[split][name][value] += 1
        self.families[split].add(record["branch_family_id"])

    def report(self):
        evaluation = sum(
            len(self.plan.allocation.by_part[part])
            for part in ("val_id", "test_id", "test_ood_backend", "test_ood_scenario_card")
        ) * len(self.plan.schedules)
        return {
            "record_count": self.size,
            "families_by_split": {split: len(ids) for split, ids in self.families.items()},
            "marginals_by_split": {
                split: {name: dict(counter) for name, counter in names.items()}
                for split, names in self.marginals.items()
            },
            "fixed_eval_included": self.size >= evaluation,
            "cooperation_qualification": "All H1/H2/H3 allocations are candidates until TASK 09.02. NC allocations are the scripted_noncoop control.",
        }


def write_new_jsonlines(destination: Path, header, records=()):
    """Publish a complete scratch artifact atomically without replacing any file."""
    with NamedTemporaryFile(
        mode="w", dir=destination.parent, encoding="utf-8", newline="\n"
    ) as tmp:
        tmp.write(canonical_json(header) + "\n")
        for record in records:
            tmp.write(canonical_json(record) + "\n")
        tmp.flush()
        os.fsync(tmp.fileno())
        os.link(tmp.name, destination)


def attempt_key(record, metadata: EpisodeMetadata):
    """Bind a real reset ID to a plan member while enforcing its seed."""
    if metadata.config.episode_seed != record["episode_seed"]:
        raise ValueError("runtime attempt seed disagrees with the planned record")
    if metadata.config_sha256 != _runtime_config_hash(
        record["resolved_runtime_config"]
    ):
        raise ValueError("runtime attempt config disagrees with the planned record")
    return f"{record['planned_id']}/{metadata.episode_id}"


def _runtime_config_hash(resolved):
    # Runtime v1 fingerprints sorted YAML. The plan independently locks canonical
    # JSON to make the portable execution identity insensitive to YAML formatting.
    from omegaconf import OmegaConf

    yaml = OmegaConf.to_yaml(OmegaConf.create(resolved), resolve=True, sort_keys=True)
    return sha256(yaml.encode()).hexdigest()
