"""Immutable episode shards, completion markers and coordinator locks."""

import fcntl
import json
import os
import shutil
from contextlib import contextmanager
from pathlib import Path
from tempfile import mkstemp
from uuid import uuid4

from narrow_nav.evaluation.scenario_cards import fingerprint

from .collection_plan import file_sha256, is_sha256
from .episode_archive import read_json

STORE_VERSION = 1


@contextmanager
def lock(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("a") as handle:
        fcntl.flock(handle, fcntl.LOCK_EX)
        yield


def _sync_dir(path: Path) -> None:
    descriptor = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _durable_json(path, payload, *, exclusive=False):
    if exclusive:
        with path.open("x", encoding="utf-8") as stream:
            json.dump(payload, stream, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        _sync_dir(path.parent)
        return
    fd, name = mkstemp(prefix=f".{path.name}.", dir=path.parent)
    staging = Path(name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(payload, stream, sort_keys=True, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(staging, path)
        _sync_dir(path.parent)
    finally:
        staging.unlink(missing_ok=True)


def _checksums(archive: Path) -> dict:
    result = {}
    for item in sorted(archive.rglob("*")):
        if item.is_symlink() or not (item.is_dir() or item.is_file()):
            raise ValueError(f"invalid archive entry {item.relative_to(archive)}")
        if item.is_file():
            result[item.relative_to(archive).as_posix()] = file_sha256(item)
    return result


def _sync_archive(archive: Path):
    for root, _, files in os.walk(archive, topdown=False):
        for name in files:
            with (Path(root) / name).open("rb") as stream:
                os.fsync(stream.fileno())
        _sync_dir(Path(root))


class CollectionStore:
    """Use an immutable shard per natural episode, including its linked interventions."""

    def __init__(self, path: Path, plan) -> None:
        self.path = path
        self.plan = plan

    def init(self, profile: str):
        self.path.mkdir(parents=True, exist_ok=True)
        with lock(self.path / "locks/coordinator.lock"):
            scope_path = self.path / "collection.json"
            stable = {key: self.plan.scope[key] for key in ("plan_id", "catalog_sha256")}
            expected = {"schema_version": STORE_VERSION, **stable, "collection_profile_sha256": profile}
            if scope_path.is_file():
                if read_json(scope_path) != expected:
                    raise ValueError("collection plan, catalog or collection profile drift")
            else:
                _durable_json(scope_path, expected, exclusive=True)

    def lock_splits(self, splits, platform_id):
        with lock(self.path / "locks/coordinator.lock"):
            position = self.path / "platform_locks.json"
            current = read_json(position) if position.is_file() else {}
            for split in splits:
                if current.get(split, platform_id) != platform_id:
                    raise ValueError(f"{split} is locked to {current[split]}")
            _durable_json(position, {**current, **dict.fromkeys(splits, platform_id)})

    def lock_runtime(self, split, runtime_sha256):
        with lock(self.path / "locks/coordinator.lock"):
            position = self.path / "runtime_locks.json"
            current = read_json(position) if position.is_file() else {}
            if current.get(split, runtime_sha256) != runtime_sha256:
                raise ValueError(f"runtime fingerprint drift for split {split}")
            _durable_json(position, {**current, split: runtime_sha256})

    def pin_assignment(self, assignment) -> None:
        """A store accepts episodes of one sealed milestone (assigned.json, 2026-12-10)."""
        with lock(self.path / "locks/coordinator.lock"):
            position = self.path / "assignment.json"
            if position.is_file():
                if read_json(position)["assignment_sha256"] != assignment.sha256:
                    raise ValueError("the store is pinned to another assignment")
            else:
                self.path.mkdir(parents=True, exist_ok=True)
                _durable_json(position, assignment.data, exclusive=True)

    def _check_milestone(self, family_id):
        position = self.path / "assignment.json"
        if not position.is_file():
            return
        index = self.plan.by_family[family_id].index
        for batch in read_json(position)["batches"]:
            if any(first <= index <= last for first, last in batch["ranges"]):
                return
        raise ValueError(f"plan index {index} is outside the pinned milestone")

    def attempt_lock(self, family_id):
        return lock(self.path / "locks" / f"{family_id}.lock")

    def state(self, family_id, stage, **details):
        directory = self.path / "state"
        directory.mkdir(exist_ok=True)
        _durable_json(directory / f"{family_id}.json", {"state": stage, **details})

    def _shard(self, family_id, attempt_id):
        if not is_sha256(family_id) or not is_sha256(attempt_id):
            raise ValueError("invalid family or attempt digest")
        return self.path / "shards" / family_id / attempt_id

    def _validate_metadata(self, metadata, family_id):
        family = self.plan.by_family.get(family_id)
        if family is None or any(
            metadata.get(key) != value for key, value in {
                "branch_family_id": family_id, "split": family.split,
                "case_id": family.case_id, "episode_seed": family.episode_seed,
                "config_sha256_planned": family.config_sha256,
                "plan_id": self.plan.scope["plan_id"], "catalog_sha256": self.plan.scope["catalog_sha256"],
            }.items()
        ):
            raise ValueError("episode identity or fingerprint drifts from the plan")
        if metadata.get("platform") not in ("local", "colab") or (
            metadata.get("runtime_sha256") != fingerprint(metadata.get("runtime"))
        ):
            raise ValueError("invalid episode platform provenance")

    def publish(self, archive: Path, attempt_id: str, *, copy=False, expected_content=None) -> dict:
        metadata = read_json(archive / "manifest.json")
        family_id = metadata["branch_family_id"]
        self._validate_metadata(metadata, family_id)
        self.init(metadata["collection_profile_sha256"])
        machine = metadata.get("machine_id")
        if machine is None:
            # Episodes without a machine (pilot and earlier): one platform per split.
            self.lock_splits([metadata["split"]], metadata["platform"])
            self.lock_runtime(metadata["split"], metadata["runtime_sha256"])
        else:
            # Researcher 2026-12-10: any collector may collect any family of the milestone; each
            # episode records its collector and runtime. Overlap is refused below: one COMPLETED
            # copy per family, a second one with other content is a conflicting duplicate.
            self._check_milestone(family_id)
        checksums = _checksums(archive)
        content = fingerprint(checksums)
        if expected_content is not None and expected_content != content:
            raise ValueError("source payload differs from its sealed shard")
        current = self.completed(family_id, verify=True)
        if current is not None:
            if current["content_sha256"] != content:
                conflicts = self.path / "conflicts"
                conflicts.mkdir(exist_ok=True)
                _durable_json(conflicts / f"{attempt_id}.json", {
                    "family_id": family_id, "canonical": current["content_sha256"], "incoming": content,
                    "source_archive": str(archive),
                })
                raise ValueError(f"conflicting duplicate {family_id}")
            return current
        directory = self._shard(family_id, attempt_id)
        directory.mkdir(parents=True, exist_ok=False)
        target = directory / "archive"
        if copy or archive.stat().st_dev != directory.stat().st_dev:
            shutil.copytree(archive, target)
        else:
            archive.rename(target)
        _sync_archive(target)
        descriptor = {
            "schema_version": STORE_VERSION, "attempt_id": attempt_id,
            "family_id": family_id, "metadata": metadata, "files": checksums,
            "content_sha256": content,
        }
        _durable_json(directory / "shard.json", descriptor, exclusive=True)
        if _checksums(target) != checksums:
            raise ValueError("durable archive read-back failed")
        _durable_json(directory / "complete.json", {
            "schema_version": STORE_VERSION, "shard_sha256": file_sha256(directory / "shard.json"),
        }, exclusive=True)
        self.state(family_id, "COMPLETED", attempt_id=attempt_id, content_sha256=content)
        return descriptor

    def _read_shard(self, directory, *, verify):
        marker = read_json(directory / "complete.json")
        seal = directory / "shard.json"
        if marker != {"schema_version": STORE_VERSION, "shard_sha256": file_sha256(seal)}:
            raise ValueError("completion marker or shard metadata corrupted")
        descriptor = read_json(seal)
        if (descriptor["schema_version"] != STORE_VERSION or descriptor["attempt_id"] != directory.name
                or descriptor["family_id"] != directory.parent.name
                or descriptor["content_sha256"] != fingerprint(descriptor["files"])):
            raise ValueError("invalid shard identity")
        self._validate_metadata(descriptor["metadata"], descriptor["family_id"])
        if verify and (_checksums(directory / "archive") != descriptor["files"]
                       or descriptor["metadata"] != read_json(directory / "archive" / "manifest.json")):
            raise ValueError("shard payload checksum mismatch")
        return descriptor

    def completed(self, family_id, *, verify=False):
        result = None
        for marker in sorted((self.path / "shards" / family_id).glob("*/complete.json")):
            marker_sha = marker.parent / "shard.json"
            try:
                marker_data = read_json(marker)
            except (OSError, ValueError):
                continue
            if not isinstance(marker_data, dict) or "shard_sha256" not in marker_data or not marker_sha.is_file():
                continue
            try:
                candidate = self._read_shard(marker.parent, verify=verify)
            except (KeyError, OSError, ValueError):
                continue
            if result is not None and result["content_sha256"] != candidate["content_sha256"]:
                raise ValueError(f"multiple canonical payloads for {family_id}")
            result = candidate
        return result

    def offloaded(self, family_id):
        """Marker of a family whose shard left this store after a confirmed upload."""
        path = self.path / "offloaded" / f"{family_id}.json"
        return read_json(path) if path.is_file() else None

    def offload(self, family_id, record):
        """Remove a completed shard once its upload is confirmed; keep a durable marker."""
        descriptor = self.completed(family_id, verify=True)
        if descriptor is None or descriptor["content_sha256"] != record["content_sha256"]:
            raise ValueError(f"family {family_id} has no completed shard matching the packed batch")
        directory = self.path / "offloaded"
        directory.mkdir(exist_ok=True)
        _durable_json(directory / f"{family_id}.json", record)
        shutil.rmtree(self.path / "shards" / family_id)
        self.state(family_id, "OFFLOADED", **{k: record[k] for k in ("batch", "content_sha256", "attempt_id")})

    def status(self, family_id, *, verify=False):
        if marker := self.offloaded(family_id):
            return {"state": "OFFLOADED", "batch": marker["batch"], "content_sha256": marker["content_sha256"]}
        if complete := self.completed(family_id, verify=verify):
            return {"state": "COMPLETED", "attempt_id": complete["attempt_id"],
                    "content_sha256": complete["content_sha256"]}
        if list((self.path / "shards" / family_id).glob("*/complete.json")):
            return {"state": "CORRUPTED"}
        state = self.path / "state" / f"{family_id}.json"
        if state.is_file():
            result = read_json(state)
            if result["state"] in ("COMPLETED", "OFFLOADED"):
                return {**result, "state": "CORRUPTED"}
            return result
        return {"state": "PENDING"}

    def archive(self, descriptor):
        return self._shard(descriptor["family_id"], descriptor["attempt_id"]) / "archive"

    def merge(self, source, *, index_range=None, refused=None):
        """Publish every completed source shard here. A family already COMPLETED here with other
        content is a duplicate: it is refused (recorded under conflicts/) and, when ``refused`` is
        a list, appended to it and skipped instead of stopping the merge."""
        merged = []
        for path in sorted((source.path / "shards").glob("*")):
            family_id = path.name
            if not is_sha256(family_id):
                raise ValueError("invalid source family path")
            if index_range is not None:
                family = self.plan.by_family.get(family_id)
                if family is None or not index_range[0] <= family.index <= index_range[1]:
                    continue
            if not list(path.glob("*/complete.json")):
                continue
            descriptor = source.completed(family_id, verify=True)
            if descriptor is None:
                raise ValueError(f"corrupt source shard {family_id}")
            with self.attempt_lock(family_id):
                try:
                    sealed = self.publish(
                        source.archive(descriptor), fingerprint((descriptor["attempt_id"], uuid4().hex)),
                        copy=True, expected_content=descriptor["content_sha256"],
                    )
                except ValueError as exc:
                    if refused is None or "conflicting duplicate" not in str(exc):
                        raise
                    refused.append(family_id)
                    continue
                merged.append(sealed["family_id"])
        return merged

    def snapshot(self, destination: Path, *, previous: Path | None = None) -> dict:
        membership = []
        for family in self.plan.families:
            descriptor = self.completed(family.family_id, verify=True)
            if descriptor is not None:
                membership.append({
                    "family_id": family.family_id, "split": family.split, "index": family.index,
                    "content_sha256": descriptor["content_sha256"], "attempt_id": descriptor["attempt_id"],
                })
        if previous is not None:
            old = read_json(previous)
            if any(old["scope"][key] != self.plan.scope[key] for key in ("plan_id", "catalog_sha256")):
                raise ValueError("snapshot scope changed")
            pinned = {m["family_id"]: m for m in old["members"]}
            new = {m["family_id"]: m for m in membership}
            if any(new.get(key) != value for key, value in pinned.items()):
                raise ValueError("previous snapshot membership changed; use an explicit repair release")
            membership = [*old["members"], *(m for m in membership if m["family_id"] not in pinned)]
        snapshot = {"schema_version": STORE_VERSION, "scope": self.plan.scope, "members": membership}
        if previous is not None:
            snapshot["parent_sha256"] = file_sha256(previous)
        snapshot["snapshot_sha256"] = fingerprint(snapshot)
        destination.parent.mkdir(parents=True, exist_ok=True)
        _durable_json(destination, snapshot, exclusive=True)
        return snapshot
