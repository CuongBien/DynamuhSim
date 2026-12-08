"""Append-only local index of windows pointing at exact verified shard revisions."""

import json
import sqlite3
from collections import Counter
from contextlib import closing
from dataclasses import asdict
from itertools import groupby
from pathlib import Path

from narrow_nav.evaluation.scenario_cards import fingerprint

from .collection_store import CollectionStore, _durable_json
from .windows import WindowSpec, intervention_records, load_window


class WindowIndex:
    def __init__(self, path: Path, store: CollectionStore, spec: WindowSpec):
        self.path = path
        self.store = store
        self.spec = spec
        self.spec_sha256 = spec.digest

    def _metadata(self):
        stable_scope = {key: self.store.plan.scope[key] for key in ("plan_id", "catalog_sha256")}
        return json.dumps({"schema_version": 1, "scope": stable_scope, "window_spec": asdict(self.spec), "window_spec_sha256": self.spec_sha256},
                          sort_keys=True)

    def _rows(self, family, descriptor):
        meta = descriptor["metadata"]
        run = self.store.archive(descriptor)
        dt = self.spec.grid_dt_ns
        common = {
            "schema_version": 1, "family_id": family.family_id, "family_index": family.index,
            "split": family.split, "content_sha256": descriptor["content_sha256"],
            "attempt_id": descriptor["attempt_id"], "window_spec_sha256": self.spec_sha256,
            **{key: meta.get(key) for key in (
                "case_id", "scenario_card_id", "width_nominal_m", "backend", "cooperation_class",
                "complexity_tier", "geometry_sha256", "iou_max_train", "appearance_seed",
                "platform", "runtime_sha256",
            )},
        }
        for anchor in range(self.spec.history_intervals * dt, meta["terminal_time_ns"], dt):
            yield {**common, "anchor_ns": anchor, "branch_file": None, "branch_ordinal": None}
        for name, ordinal, branch in intervention_records(run):
            yield {**common, "anchor_ns": branch["anchor_time_ns"], "branch_file": name, "branch_ordinal": ordinal}

    def append_completed(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        inserted = 0
        with closing(sqlite3.connect(self.path)) as db, db:
            db.execute("CREATE TABLE IF NOT EXISTS metadata (value TEXT NOT NULL UNIQUE)")
            db.execute("CREATE TABLE IF NOT EXISTS families (id TEXT PRIMARY KEY, revision TEXT NOT NULL)")
            db.execute("""CREATE TABLE IF NOT EXISTS windows
                          (id TEXT PRIMARY KEY, part TEXT NOT NULL, family_index INT NOT NULL,
                           anchor_ns INT NOT NULL, row TEXT NOT NULL)""")
            db.execute("CREATE INDEX IF NOT EXISTS window_order ON windows(part, family_index, anchor_ns, id)")
            db.execute("BEGIN IMMEDIATE")
            previous = db.execute("SELECT value FROM metadata").fetchone()
            if previous is None:
                db.execute("INSERT INTO metadata VALUES (?)", (self._metadata(),))
            elif previous[0] != self._metadata():
                raise ValueError("window spec or collection identity drift")
            for family in self.store.plan.families:
                descriptor = self.store.completed(family.family_id)
                if descriptor is None:
                    continue
                revision = descriptor["content_sha256"]
                existing = db.execute("SELECT revision FROM families WHERE id = ?", (family.family_id,)).fetchone()
                if existing is not None:
                    if existing[0] != revision:
                        raise ValueError("an indexed family changed; create a new index revision")
                    continue
                verified = self.store.completed(family.family_id, verify=True)
                if verified is None or verified["content_sha256"] != revision:
                    raise ValueError("source shard is corrupt")
                for row in self._rows(family, verified):
                    window_id = fingerprint((family.family_id, revision, row["anchor_ns"], row["branch_file"],
                                             row["branch_ordinal"], self.spec_sha256))
                    row["window_id"] = window_id
                    db.execute("INSERT INTO windows VALUES (?, ?, ?, ?, ?)", (
                        window_id, row["split"], family.index, row["anchor_ns"], json.dumps(row, sort_keys=True),
                    ))
                    inserted += 1
                db.execute("INSERT INTO families VALUES (?, ?)", (family.family_id, revision))
        return inserted

    def rows(self, *, split=None, train_size=None, interventional=None):
        if train_size is not None and train_size not in self.store.plan.header["train_nested_sizes"]:
            raise ValueError("unknown train prefix")
        train = [f.index for f in self.store.plan.families if f.split == "train"]
        limit = train[train_size - 1] if train_size else len(self.store.plan.families)
        uri = self.path.resolve().as_uri() + "?mode=ro"
        with closing(sqlite3.connect(uri, uri=True)) as db:
            if db.execute("SELECT value FROM metadata").fetchone() != (self._metadata(),):
                raise ValueError("window index metadata differ from the requested version")
            query = """SELECT row FROM windows WHERE (part != 'train' OR family_index <= ?)
                       AND (? IS NULL OR part = ?)
                       AND (? IS NULL OR (json_extract(row, '$.branch_file') IS NOT NULL) = ?)
                       ORDER BY family_index, anchor_ns, json_extract(row, '$.branch_file'), id"""
            for (encoded,) in db.execute(query, (limit, split, split, interventional, interventional)):
                yield json.loads(encoded)

    def sample(self, row):
        descriptor = self.store.completed(row["family_id"])
        if descriptor is None or (
            descriptor["content_sha256"] != row["content_sha256"] or descriptor["attempt_id"] != row["attempt_id"]
        ):
            raise ValueError("window points to a missing or changed source revision")
        return load_window(self.store.archive(descriptor), row, self.spec)

    def batches(self, *, batch_size, split=None, train_size=None):
        if batch_size < 1:
            raise ValueError("batch size must be positive")
        batch = []
        for row in self.rows(split=split, train_size=train_size):
            batch.append(self.sample(row))
            if len(batch) == batch_size:
                yield batch
                batch = []
        if batch:
            yield batch

    def training_pairs(self, *, train_size):
        """Yield one observational window per intervention bundle without loading the index."""
        natural = self.rows(split="train", train_size=train_size, interventional=False)
        branches = self.rows(split="train", train_size=train_size, interventional=True)
        groups = groupby(branches, key=lambda row: (row["family_id"], row["anchor_ns"], row["branch_file"]))
        for observation, (_, group) in zip(natural, groups, strict=False):
            yield self.sample(observation), tuple(self.sample(row) for row in group)

    def snapshot(self, path, *, train_size=None):
        rows = list(self.rows(train_size=train_size))
        revision = {
            "schema_version": 1, "scope": self.store.plan.scope,
            "window_spec": asdict(self.spec), "window_spec_sha256": self.spec_sha256, "train_size": train_size,
            "windows_by_split": dict(Counter(row["split"] for row in rows)),
            "members": [{k: row[k] for k in ("window_id", "split", "family_id", "content_sha256")} for row in rows],
        }
        revision["snapshot_sha256"] = fingerprint(revision)
        path.parent.mkdir(parents=True, exist_ok=True)
        _durable_json(path, revision, exclusive=True)
        return revision
