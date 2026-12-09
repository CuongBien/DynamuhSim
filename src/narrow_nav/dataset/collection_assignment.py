"""Machine assignment of a collection milestone (D19-PARITY revised by the researcher, 2026-12-09).

Train may be collected on several machines (laptops and Colab sessions). The only constraint is
a set of disjoint plan-index ranges per machine, written once in ``assigned.json``; every
episode names its machine; a store refuses a duplicate family. The evaluation splits
(``val_id``, ``test_id``, ``test_ood``) are collected on one machine.

The researcher configuration (``configs/dataset/collection_assignment_v1.yaml``) gives train
*positions* (1-based order of the ``train`` families in the plan) per machine; ``build`` maps
them to plan family indices, checks that the milestone is covered exactly once, cuts every
machine's indices into batches and seals the result with a fingerprint.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from narrow_nav.evaluation.scenario_cards import fingerprint

ASSIGNMENT_SCHEMA_VERSION = 2
PLATFORMS = ("local", "colab")
MACHINE_ID = re.compile(r"^[a-z][a-z0-9_]{1,40}$")
EVAL_SPLITS = ("val_id", "test_id", "test_ood")


def _ranges(indices: list[int]) -> list[list[int]]:
    out: list[list[int]] = []
    for index in sorted(indices):
        if out and index == out[-1][1] + 1:
            out[-1][1] = index
        else:
            out.append([index, index])
    return out


def _expand(ranges) -> list[int]:
    return [i for first, last in ranges for i in range(int(first), int(last) + 1)]


def load_assignment_config(path: Path) -> dict[str, Any]:
    from omegaconf import OmegaConf

    config = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if config.get("schema_version") != 1:
        raise ValueError("assignment config must have schema_version 1")
    return config


def build_assignment(plan, config: dict[str, Any]) -> dict[str, Any]:
    """Seal the machine assignment of ``config`` against ``plan`` (a ``CollectionPlan``)."""
    train = [f.index for f in plan.families if f.split == "train"]
    evals = [f.index for f in plan.families if f.split in EVAL_SPLITS]
    train_size = int(config["train_size"])
    if train_size not in plan.header.get("train_nested_sizes", []):
        raise ValueError(f"train size {train_size} is not a nested prefix of the plan")
    batch_size = int(config["batch_size"])
    if batch_size < 1:
        raise ValueError("batch size must be positive")
    eval_machine = config["eval_machine"]
    machines: dict[str, Any] = {}
    owner: dict[int, str] = {}
    for name, spec in config["machines"].items():
        if not MACHINE_ID.match(name):
            raise ValueError(f"invalid machine id {name!r}")
        if spec["platform"] not in PLATFORMS:
            raise ValueError(f"{name}: platform must be one of {PLATFORMS}")
        indices = []
        for first, last in spec.get("train_positions", []):
            if not 1 <= first <= last <= train_size:
                raise ValueError(f"{name}: train positions {first}-{last} outside 1-{train_size}")
            indices.extend(train[p - 1] for p in range(first, last + 1))
        if name == eval_machine:
            indices.extend(evals)
        for index in indices:
            if index in owner:
                raise ValueError(f"plan index {index} is assigned to both {owner[index]} and {name}")
            owner[index] = name
        indices.sort()
        families = [plan.families[i - 1].family_id for i in indices]
        machines[name] = {
            "platform": spec["platform"],
            "train_positions": [list(r) for r in spec.get("train_positions", [])],
            "evaluation": name == eval_machine,
            "ranges": _ranges(indices),
            "families": len(indices),
            "split_counts": {
                split: sum(plan.families[i - 1].split == split for i in indices)
                for split in ("train", *EVAL_SPLITS)
            },
            "family_ids_sha256": fingerprint(families),
            "batches": [
                {"batch": f"{name}_b{n + 1:03d}", "ranges": _ranges(indices[k:k + batch_size]),
                 "families": len(indices[k:k + batch_size])}
                for n, k in enumerate(range(0, len(indices), batch_size))
            ],
        }
    if eval_machine not in machines:
        raise ValueError("the evaluation machine is not in the assignment")
    expected = set(train[:train_size]) | set(evals)
    if set(owner) != expected:
        missing, extra = sorted(expected - set(owner)), sorted(set(owner) - expected)
        raise ValueError(f"assignment does not cover the milestone exactly: missing {missing[:5]}, extra {extra[:5]}")
    result = {
        "schema_version": ASSIGNMENT_SCHEMA_VERSION,
        "assignment_id": config["assignment_id"],
        "scope": plan.scope,
        "milestone": {"train_size": train_size, "evaluation_families": len(evals),
                      "families": len(owner)},
        "eval_machine": eval_machine,
        "batch_size": batch_size,
        "machines": machines,
    }
    result["assignment_sha256"] = fingerprint(result)
    return result


class Assignment:
    """A sealed ``assigned.json`` checked against the plan it was built from."""

    def __init__(self, data: dict[str, Any], plan) -> None:
        body = {k: v for k, v in data.items() if k != "assignment_sha256"}
        if data.get("schema_version") != ASSIGNMENT_SCHEMA_VERSION or fingerprint(body) != data.get("assignment_sha256"):
            raise ValueError("assignment is not a sealed schema 2 assignment")
        if data["scope"] != plan.scope:
            raise ValueError("assignment belongs to another plan")
        self.data = data
        self.sha256 = data["assignment_sha256"]
        self.plan = plan
        self.owner: dict[int, str] = {}
        for name, machine in data["machines"].items():
            indices = _expand(machine["ranges"])
            if fingerprint([plan.families[i - 1].family_id for i in indices]) != machine["family_ids_sha256"]:
                raise ValueError(f"{name}: assigned family IDs differ from the plan")
            for index in indices:
                if self.owner.setdefault(index, name) != name:
                    raise ValueError(f"plan index {index} is assigned twice")

    @classmethod
    def read(cls, path: Path, plan) -> Assignment:
        from .episode_archive import read_json

        return cls(read_json(path), plan)

    def machine(self, name: str) -> dict[str, Any]:
        if name not in self.data["machines"]:
            raise ValueError(f"machine {name!r} is not in the assignment")
        return self.data["machines"][name]

    def machine_of(self, index: int) -> str | None:
        return self.owner.get(index)

    def check(self, machine: str, platform: str, families) -> None:
        spec = self.machine(machine)
        if spec["platform"] != platform:
            raise ValueError(f"{machine} is a {spec['platform']} machine, not {platform}")
        foreign = [f.index for f in families if self.owner.get(f.index) != machine]
        if foreign:
            raise ValueError(f"plan indices {foreign[:5]} are not assigned to {machine}")

    def batch(self, name: str) -> dict[str, Any]:
        for machine in self.data["machines"].values():
            for batch in machine["batches"]:
                if batch["batch"] == name:
                    return batch
        raise ValueError(f"unknown batch {name!r}")

    def batch_indices(self, name: str) -> list[int]:
        return _expand(self.batch(name)["ranges"])
