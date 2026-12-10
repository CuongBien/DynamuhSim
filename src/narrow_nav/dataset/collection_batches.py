"""Batches: claims, laptop packs for manual upload, merge helpers (researcher 2026-12-09/10).

Any collector may take any batch of the milestone; ``claim_batch`` keeps two collectors off the
same batch with a time-limited claim file. A laptop collects its claimed batches one by one. ``pack_batch`` verifies every family of
a finished batch, writes ``<outbox>/<batch>.tar`` (the store layout of the batch's shards plus
``batch.json``) and ``<batch>.tar.sha256``, reads the tar back and records the batch as PACKED;
collection continues with the next batch at once. The researcher uploads the tar to Drive by
hand, then runs ``confirm_uploaded`` with the SHA-256 of the uploaded file: only then are the
batch's local shards and its tar removed (each family keeps an OFFLOADED marker, so it is never
collected again). ``import_batch`` merges an uploaded tar into the shared store through the
normal publish checks, which refuse a duplicate family and a family of another machine.
"""

from __future__ import annotations

import getpass
import io
import json
import os
import shutil
import tarfile
import time
from pathlib import Path
from tempfile import mkdtemp
from typing import Any

from narrow_nav.evaluation.scenario_cards import fingerprint

from .collection_plan import file_sha256
from .collection_store import CollectionStore, _durable_json, lock
from .episode_archive import read_json

BATCH_SCHEMA_VERSION = 1


def _ledger(store: CollectionStore, batch: str) -> Path:
    return store.path / "batches" / f"{batch}.json"


def batch_state(store: CollectionStore, batch: str) -> dict[str, Any] | None:
    path = _ledger(store, batch)
    return read_json(path) if path.is_file() else None


def _write_ledger(store: CollectionStore, batch: str, record: dict[str, Any]) -> None:
    path = _ledger(store, batch)
    path.parent.mkdir(parents=True, exist_ok=True)
    _durable_json(path, record)


def pack_batch(store: CollectionStore, assignment, batch: str, outbox: Path) -> dict[str, Any]:
    """Tar a finished batch (every family COMPLETED and verified) into ``outbox``."""
    with lock(store.path / "locks" / f"batch_{batch}.lock"):
        state = batch_state(store, batch)
        if state is not None:
            return state
        indices = assignment.batch_indices(batch)
        members = []
        for index in indices:
            family = store.plan.families[index - 1]
            descriptor = store.completed(family.family_id, verify=True)
            if descriptor is None:
                raise ValueError(f"batch {batch}: plan index {index} is {store.status(family.family_id)['state']}")
            members.append({"index": index, "family_id": family.family_id, "split": family.split,
                            "attempt_id": descriptor["attempt_id"],
                            "content_sha256": descriptor["content_sha256"],
                            "machine_id": descriptor["metadata"].get("machine_id")})
        machines = sorted({str(m["machine_id"]) for m in members})
        manifest = {"schema_version": BATCH_SCHEMA_VERSION, "batch": batch, "machines": machines,
                    "scope": store.plan.scope, "assignment_sha256": assignment.sha256,
                    "families": len(members), "members": members}
        manifest["batch_sha256"] = fingerprint(manifest)
        outbox.mkdir(parents=True, exist_ok=True)
        tar_path, partial = outbox / f"{batch}.tar", outbox / f"{batch}.tar.partial"
        if tar_path.exists():
            raise FileExistsError(f"{tar_path} exists without a PACKED ledger entry")
        with tarfile.open(partial, "w") as bundle:
            info = tarfile.TarInfo("batch.json")
            payload = (json.dumps(manifest, sort_keys=True, indent=1) + "\n").encode()
            info.size, info.mtime = len(payload), int(time.time())
            bundle.addfile(info, io.BytesIO(payload))
            for member in members:
                shard = f"shards/{member['family_id']}/{member['attempt_id']}"
                bundle.add(store.path / shard, arcname=shard)
        with partial.open("rb") as stream:
            os.fsync(stream.fileno())
        digest = file_sha256(partial)
        with tarfile.open(partial) as bundle:  # read-back: every member is listed and readable
            names = set(bundle.getnames())
        if any(f"shards/{m['family_id']}/{m['attempt_id']}/complete.json" not in names for m in members):
            raise ValueError(f"batch {batch}: tar read-back misses a completion marker")
        partial.rename(tar_path)
        (outbox / f"{batch}.tar.sha256").write_text(f"{digest}  {tar_path.name}\n")
        record = {**manifest, "state": "PACKED", "tar": tar_path.name, "tar_sha256": digest,
                  "tar_bytes": tar_path.stat().st_size, "packed_at": time.strftime("%Y-%m-%dT%H:%M:%S%z")}
        _write_ledger(store, batch, record)
        return record


def confirm_uploaded(store: CollectionStore, batch: str, outbox: Path, *, sha256: str,
                     drive_copy: Path | None = None) -> dict[str, Any]:
    """Remove a batch's local copies after the researcher confirms its upload."""
    with lock(store.path / "locks" / f"batch_{batch}.lock"):
        state = batch_state(store, batch)
        if state is None:
            raise ValueError(f"batch {batch} was never packed")
        if state["state"] == "CONFIRMED":
            return state
        if sha256.strip().lower() != state["tar_sha256"]:
            raise ValueError(f"batch {batch}: confirmed SHA-256 differs from the packed tar ({state['tar_sha256']})")
        tar_path = outbox / state["tar"]
        if drive_copy is not None and file_sha256(drive_copy) != state["tar_sha256"]:
            raise ValueError(f"batch {batch}: the Drive copy {drive_copy} differs from the packed tar")
        if tar_path.is_file() and file_sha256(tar_path) != state["tar_sha256"]:
            raise ValueError(f"batch {batch}: the local tar changed after packing; refuse to delete")
        for member in state["members"]:
            if store.offloaded(member["family_id"]) is None:
                store.offload(member["family_id"], {**member, "batch": batch, "tar_sha256": state["tar_sha256"]})
        tar_path.unlink(missing_ok=True)
        (outbox / f"{state['tar']}.sha256").unlink(missing_ok=True)
        record = {**state, "state": "CONFIRMED", "confirmed_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                  "confirmed_by": getpass.getuser(),
                  "drive_copy_verified": drive_copy is not None}
        _write_ledger(store, batch, record)
        return record


def import_batch(store: CollectionStore, tar_path: Path, *, assignment=None) -> dict[str, Any]:
    """Merge an uploaded batch tar into ``store`` (e.g. the shared Drive store)."""
    listed = (tar_path.parent / f"{tar_path.name}.sha256").read_text().split()[0]
    if file_sha256(tar_path) != listed:
        raise ValueError(f"{tar_path.name}: SHA-256 differs from its .sha256 file")
    if assignment is not None:
        store.pin_assignment(assignment)
    staging = Path(mkdtemp(prefix=f".import_{tar_path.stem}.", dir=store.path.parent))
    try:
        with tarfile.open(tar_path) as bundle:
            for member in bundle.getmembers():
                if not (member.isfile() or member.isdir()) or member.name.startswith(("/", "..")) or ".." in member.name:
                    raise ValueError(f"{tar_path.name}: unsafe member {member.name}")
            bundle.extractall(staging, filter="data")
        manifest = read_json(staging / "batch.json")
        body = {k: v for k, v in manifest.items() if k != "batch_sha256"}
        if fingerprint(body) != manifest["batch_sha256"] or manifest["scope"] != store.plan.scope:
            raise ValueError(f"{tar_path.name}: batch manifest is invalid or belongs to another plan")
        if assignment is not None and manifest["assignment_sha256"] != assignment.sha256:
            raise ValueError(f"{tar_path.name}: batch was packed under another assignment")
        source = CollectionStore(staging, store.plan)
        refused: list[str] = []
        merged = store.merge(source, refused=refused)
        expected = sorted(m["family_id"] for m in manifest["members"])
        if sorted(merged + refused) != expected:
            raise ValueError(f"{tar_path.name}: merged {len(merged)} + refused {len(refused)} of {len(expected)} families")
        return {"batch": manifest["batch"], "machines": manifest["machines"], "merged": len(merged),
                "refused_duplicates": len(refused)}
    finally:
        shutil.rmtree(staging, ignore_errors=True)


def drop_merged(durable: CollectionStore, local: CollectionStore, index_range: tuple[int, int]) -> dict[str, Any]:
    """Free a session's local disk (Colab): remove a local shard only once ``durable`` (the Drive
    store) holds the same family COMPLETED with the same content, re-hashed from its own copy.
    Each removed family keeps an OFFLOADED marker in the local store, so it is not collected
    again in this session; families not yet on ``durable`` are kept."""
    first, last = index_range
    dropped, kept = [], []
    for path in sorted((local.path / "shards").glob("*")):
        family = durable.plan.by_family.get(path.name)
        if family is None or not first <= family.index <= last:
            continue
        mine = local.completed(family.family_id)
        if mine is None:
            continue
        remote = durable.completed(family.family_id, verify=True)
        if remote is None or remote["content_sha256"] != mine["content_sha256"]:
            kept.append(family.index)
            continue
        local.offload(family.family_id, {
            "index": family.index, "family_id": family.family_id, "attempt_id": mine["attempt_id"],
            "content_sha256": mine["content_sha256"], "batch": f"merged_to:{durable.path}",
        })
        dropped.append(family.index)
    return {"dropped": dropped, "kept_not_on_durable": kept}


CLAIM_SCHEMA_VERSION = 1


def claim_batch(claims_dir: Path, batch: str, holder: str, *, lease_hours: float, done: bool = False,
                settle_s: float = 0.0) -> dict[str, Any]:
    """Take, renew or finish the claim of one batch (researcher 2026-12-10).

    A claim is ``<claims_dir>/<batch>.json`` with its holder and a lease. The holder renews it (a
    Colab session every checkpoint); another collector may take it over only after the lease
    expired without renewal; a DONE claim is never taken. ``settle_s`` re-reads the file after
    writing so that two collectors writing at the same moment on Drive see one winner. Claims
    only avoid duplicate work: a store keeps one COMPLETED copy of a family whatever happens."""
    claims_dir.mkdir(parents=True, exist_ok=True)
    path = claims_dir / f"{batch}.json"
    now = time.time()
    current = read_json(path) if path.is_file() else None
    if current is not None:
        if current["state"] == "DONE":
            return {"claimed": False, "reason": "done", **current}
        live = now < current["renewed_at"] + current["lease_hours"] * 3600
        if current["holder"] != holder and live:
            return {"claimed": False, "reason": "held", **current}
    mine = current is not None and current["holder"] == holder
    record = {
        "schema_version": CLAIM_SCHEMA_VERSION, "batch": batch, "holder": holder,
        "lease_hours": float(lease_hours), "state": "DONE" if done else "CLAIMED",
        "claimed_at": current["claimed_at"] if mine else now, "renewed_at": now,
        "claimed_at_text": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(current["claimed_at"] if mine else now)),
        "renewed_at_text": time.strftime("%Y-%m-%dT%H:%M:%S%z", time.localtime(now)),
    }
    if current is not None and not mine:
        record["taken_over_from"] = current["holder"]
    _durable_json(path, record)
    if settle_s:
        time.sleep(settle_s)
        record = read_json(path)
        if record["holder"] != holder:
            return {"claimed": False, "reason": "lost_race", **record}
    return {"claimed": True, **record}
