"""Read and index a frozen plan without regenerating its catalog or split assignments."""

import json
from collections import Counter
from dataclasses import dataclass
from hashlib import sha256
from pathlib import Path

from narrow_nav.evaluation.scenario_cards import fingerprint

from .catalog_release import MANIFEST_SCHEMA_VERSION, _inputs


def file_sha256(path: Path) -> str:
    with path.open("rb") as stream:
        digest = sha256()
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_catalog(path: Path, *, repo: Path) -> tuple[dict, dict | None]:
    catalog = json.loads(path.read_bytes())
    digest = catalog["catalog_sha256"]
    if fingerprint({k: v for k, v in catalog.items() if k != "catalog_sha256"}) != digest:
        raise ValueError("catalog content differs from its fingerprint")
    manifest_path = path.parent / "MANIFEST.json"
    if not manifest_path.is_file():
        return catalog, None
    manifest = json.loads(manifest_path.read_bytes())
    if (manifest["schema_version"] != MANIFEST_SCHEMA_VERSION or manifest["catalog_file"] != path.name
            or manifest["catalog_sha256"] != digest or manifest["catalog_file_sha256"] != file_sha256(path)):
        raise ValueError("catalog release manifest does not match the catalog")
    pinned = manifest["inputs"]
    current = _inputs(catalog, repo)
    for key, expected in current.items():
        if pinned.get(key) != expected:
            raise ValueError(f"catalog input drift: {key}")
    # Later releases can pin additional files and their embedded split configuration.
    for key in pinned.keys() - current.keys():
        entry = pinned[key]
        if "path" in entry:
            source = (repo / entry["path"]).resolve()
            if not source.is_relative_to(repo.resolve()) or file_sha256(source) != entry["sha256"]:
                raise ValueError(f"catalog input drift: {key}")
        elif (key != "world2_split" or
              fingerprint(catalog["world_diversity_v2"]["split_config"]) != entry["sha256"]):
            raise ValueError(f"unsupported or mismatched catalog input: {key}")
    release = {
        "path": f"{manifest['release']}/{path.name}", "catalog_file_sha256": manifest["catalog_file_sha256"],
        "catalog_sha256": digest,
    }
    return catalog, release


def appearance_seed(family_id: str) -> int:
    return int.from_bytes(sha256(family_id.encode("ascii")).digest()[:8], "big")


@dataclass(frozen=True, slots=True)
class PlanFamily:
    index: int                 # one-based order of natural episodes in the snapshot
    record_index: int          # one-based physical row in the original plan
    offset: int
    family_id: str
    split: str
    case_id: str
    config_sha256: str
    episode_seed: int


class CollectionPlan:
    """Index one natural episode per family; keep plan rows on disk."""

    def __init__(self, path: Path, catalog: dict, release: dict | None) -> None:
        self.path = path
        digest = sha256()
        self.families: list[PlanFamily] = []
        self.by_family: dict[str, PlanFamily] = {}
        cases = {c["case_id"]: c for c in catalog["cases"]}
        case_splits, geometry_splits = {}, {}
        groups = {}
        with path.open("rb") as stream:
            first = stream.readline()
            self.header = json.loads(first)
            digest.update(first)
            if self.header["catalog_sha256"] != catalog["catalog_sha256"]:
                raise ValueError("plan and catalog fingerprints differ")
            if self.header.get("catalog_release") != release:
                raise ValueError("plan and catalog release checksums differ")
            count = 0
            while line := stream.readline():
                count += 1
                digest.update(line)
                self._index_record(json.loads(line), stream.tell() - len(line), count,
                                   cases, groups, case_splits, geometry_splits)
        if count != self.header["record_count"] or groups.keys() != self.by_family.keys():
            raise ValueError("plan is truncated or lacks a natural record for a family")
        size = self.header["family_size"]
        if any(len(group[1]) != size for group in groups.values()):
            raise ValueError("plan has an incomplete family")
        self.sha256 = digest.hexdigest()
        self.scope = {"plan_id": self.header["plan_id"], "plan_sha256": self.sha256,
                      "catalog_sha256": self.header["catalog_sha256"]}

    def _index_record(self, row, offset, count, cases, groups, case_splits, geometry_splits):
        family_id = row["branch_family_id"]
        case = cases[row["case_id"]]
        split = row["split"]
        if (
            row["logical_index"] != count or row["split_group_id"] != family_id
            or row["catalog_sha256"] != self.header["catalog_sha256"]
            or row["scenario_card_id"] != case["scenario_card_id"]
            or row["geometry_sha256"] != case["geometry_sha256"]
            or not is_sha256(family_id)
        ):
            raise ValueError(f"plan row {count} disagrees with the catalog or its position")
        for index, key in ((case_splits, row["case_id"]), (geometry_splits, row["geometry_sha256"])):
            if index.setdefault(key, split) != split:
                raise ValueError(f"plan splits leak at row {count}")
        stable = (row["case_id"], split, row["episode_seed"], row["config_sha256"],
                  row["backend"], row["cooperation_profile_candidate"])
        signature, names = groups.setdefault(family_id, (stable, set()))
        name = row["branch"]["name"]
        if signature != stable or name in names:
            raise ValueError(f"inconsistent family at plan row {count}")
        names.add(name)
        if name == "reference":
            family = PlanFamily(len(self.families) + 1, count, offset, family_id, split,
                                row["case_id"], row["config_sha256"], row["episode_seed"])
            self.families.append(family)
            self.by_family[family_id] = family

    def read(self, family: PlanFamily) -> dict:
        with self.path.open("rb") as stream:
            stream.seek(family.offset)
            record = json.loads(stream.readline())
        if (
            record["branch_family_id"] != family.family_id
            or record["config_sha256"] != family.config_sha256
            or record["logical_index"] != family.record_index
            or record["case_id"] != family.case_id
            or record["split"] != family.split
            or record["episode_seed"] != family.episode_seed
            or record["branch"]["name"] != "reference"
        ):
            raise ValueError("plan changed after indexing")
        return record

    def counts(self) -> dict[str, int]:
        return dict(Counter(family.split for family in self.families))


def is_sha256(value: str) -> bool:
    return len(value) == 64 and all(character in "0123456789abcdef" for character in value)
