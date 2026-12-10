"""Batches of a collection milestone (researcher, 2026-12-10).

Who collects what does not matter: any collector (laptop or Colab account) may collect any batch.
What matters is that episodes never overlap. ``assigned.json`` therefore lists the milestone's
families once, cut into batches of plan indices (evaluation batches ``eval_bNN``, train batches
``train_bNN`` in the plan's nested train order). A store refuses a second COMPLETED copy of a
family, and a time-limited claim per batch (``collection_batches.claim_batch``) keeps two
collectors off the same batch.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any

from narrow_nav.evaluation.scenario_cards import fingerprint

ASSIGNMENT_SCHEMA_VERSION = 3
COLLECTOR_ID = re.compile(r"^[a-z][a-z0-9_]{1,40}$")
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
    if config.get("schema_version") != 2:
        raise ValueError("assignment config must have schema_version 2")
    return config


def build_assignment(plan, config: dict[str, Any]) -> dict[str, Any]:
    """Cut the milestone of ``config`` (every evaluation family + the first ``train_size`` train
    families of ``plan``) into batches and seal the result with a fingerprint."""
    train = [f.index for f in plan.families if f.split == "train"]
    evals = [f.index for f in plan.families if f.split in EVAL_SPLITS]
    train_size = int(config["train_size"])
    if train_size not in plan.header.get("train_nested_sizes", []):
        raise ValueError(f"train size {train_size} is not a nested prefix of the plan")
    size = int(config["batch_size"])
    if size < 1:
        raise ValueError("batch size must be positive")
    batches = []
    for prefix, indices in (("eval", evals), ("train", train[:train_size])):
        for n, k in enumerate(range(0, len(indices), size)):
            chunk = indices[k:k + size]
            batches.append({
                "batch": f"{prefix}_b{n + 1:02d}", "kind": prefix, "ranges": _ranges(chunk),
                "families": len(chunk),
                "family_ids_sha256": fingerprint([plan.families[i - 1].family_id for i in chunk]),
            })
    result = {
        "schema_version": ASSIGNMENT_SCHEMA_VERSION,
        "assignment_id": config["assignment_id"],
        "scope": plan.scope,
        "milestone": {"train_size": train_size, "evaluation_families": len(evals),
                      "families": len(evals) + train_size},
        "batch_size": size,
        "batches": batches,
    }
    result["assignment_sha256"] = fingerprint(result)
    return result


class Assignment:
    """A sealed ``assigned.json`` checked against the plan it was built from."""

    def __init__(self, data: dict[str, Any], plan) -> None:
        body = {k: v for k, v in data.items() if k != "assignment_sha256"}
        if data.get("schema_version") != ASSIGNMENT_SCHEMA_VERSION or fingerprint(body) != data.get("assignment_sha256"):
            raise ValueError("assignment is not a sealed schema 3 assignment")
        if data["scope"] != plan.scope:
            raise ValueError("assignment belongs to another plan")
        self.data = data
        self.sha256 = data["assignment_sha256"]
        self.plan = plan
        self.owner: dict[int, str] = {}
        for batch in data["batches"]:
            indices = _expand(batch["ranges"])
            if fingerprint([plan.families[i - 1].family_id for i in indices]) != batch["family_ids_sha256"]:
                raise ValueError(f"{batch['batch']}: family IDs differ from the plan")
            for index in indices:
                if self.owner.setdefault(index, batch["batch"]) != batch["batch"]:
                    raise ValueError(f"plan index {index} is in two batches")

    @classmethod
    def read(cls, path: Path, plan) -> Assignment:
        from .episode_archive import read_json

        return cls(read_json(path), plan)

    @property
    def batches(self) -> list[dict[str, Any]]:
        return self.data["batches"]

    def batch_of(self, index: int) -> str | None:
        return self.owner.get(index)

    def check(self, families) -> None:
        """Every selected family must belong to the milestone (any batch, any collector)."""
        outside = [f.index for f in families if f.index not in self.owner]
        if outside:
            raise ValueError(f"plan indices {outside[:5]} are outside the milestone")

    def batch(self, name: str) -> dict[str, Any]:
        for batch in self.batches:
            if batch["batch"] == name:
                return batch
        raise ValueError(f"unknown batch {name!r}")

    def batch_indices(self, name: str) -> list[int]:
        return _expand(self.batch(name)["ranges"])


def check_collector(name: str) -> str:
    if not COLLECTOR_ID.match(name or ""):
        raise ValueError(f"collector name {name!r}: use lower-case letters, digits and _ (e.g. colab_an_1)")
    return name
