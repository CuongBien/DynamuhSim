"""D18 fixed splits: stratified family allocation, held-out OOD axes and nested training order.

The split unit is the family (one natural episode and its branches, ``split_group_id``).
Every split part is stratified by scenario card x corridor width x backend x cooperation class
(H1-H3 or NC), with the same class proportions as training:

* ``train``, ``val_id``, ``test_id``: in-distribution cards and backends, NC at its decided
  family fraction, the cooperative remainder shared equally by backend x H1-H3;
* ``test_ood`` axis ``backend``: the held-out backend (H1-H3) on the in-distribution cards;
* ``test_ood`` axis ``scenario_card``: the held-out card with the in-distribution classes.

Families of a part are interleaved in two levels, so that every prefix (in particular each
nested training milestone) is balanced:

1. the class (backend x H, or NC) follows a smooth weighted round-robin over the class
   weights, so each class count stays within one family of its target share;
2. each class walks the card x width cells round-robin, in a diagonal order where both the
   card and the width change at every step, starting at an offset spread over the classes.

Inside one stratum, families are ordered by their ``family_id`` hash; when a cell holds
several catalog cases (OT interactions, the ND counterexample), they rotate in that order.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from collections.abc import Iterator, Sequence
from dataclasses import dataclass, replace
from fractions import Fraction
from functools import reduce
from math import ceil, gcd
from pathlib import Path
from typing import Any

from narrow_nav.dataset.env_rules import nominal_width
from narrow_nav.evaluation.scenario_cards import fingerprint

PART_ORDER = ("val_id", "test_id", "test_ood_backend", "test_ood_scenario_card", "train")
PART_SPLIT = {
    "val_id": ("val_id", None),
    "test_id": ("test_id", None),
    "test_ood_backend": ("test_ood", "backend"),
    "test_ood_scenario_card": ("test_ood", "scenario_card"),
    "train": ("train", None),
}
SPLIT_NAMES = ("train", "val_id", "test_id", "test_ood")


@dataclass(frozen=True, slots=True, order=True)
class Stratum:
    """One cell of scenario card x corridor width x backend x cooperation class."""

    scenario_card_id: str
    corridor_width_m: float
    backend: str
    cooperation_class: str
    # D-ENV E7 (p1-v3): the OS pattern; empty for corridor cards and for p1-v2.
    subtype: str = ""

    def as_dict(self) -> dict[str, Any]:
        out = {
            "scenario_card_id": self.scenario_card_id,
            "corridor_width_m": self.corridor_width_m,
            "backend": self.backend,
            "cooperation_class": self.cooperation_class,
        }
        if self.subtype:
            out["subtype"] = self.subtype
        return out


@dataclass(frozen=True, slots=True)
class PlannedFamily:
    """A family slot of the split plan, before its records are resolved."""

    part: str
    split: str
    ood_axis: str | None
    stratum: Stratum
    stratum_rank: int  # 0-based position inside the stratum (family_id hash order)
    part_rank: int  # 1-based position in the part's interleaved order
    is_reserve: bool  # beyond the stratum quota: over-collection for rejected families
    family_id: str
    case_id: str


def load_split_qa_config(path: Path) -> dict[str, Any]:
    from omegaconf import OmegaConf

    raw = OmegaConf.to_container(OmegaConf.load(path), resolve=True)
    if not isinstance(raw, dict) or raw.get("schema_version") != 1:
        raise ValueError("D18 split/QA config must have schema_version 1")
    base = raw.pop("extends", None)
    if base is not None:
        if base not in ("d18_splits_qa_v2.yaml", "d18_splits_qa_v3.yaml") or base == path.name:
            raise ValueError("unsupported parent split configuration")
        raw = OmegaConf.to_container(OmegaConf.merge(load_split_qa_config(path.with_name(base)), raw))
    return validate_split_config(raw)


def world2_split_config(repo: Path, *, fp: bool, enforce_caps: bool = True) -> dict[str, Any]:
    """Versioned p1-v6 policy layered over the approved D18 split."""
    config = load_split_qa_config(repo / "configs/dataset/d18_splits_qa_v4.yaml")
    config["config_id"] = "d18_splits_qa_v5"
    splits = config["splits"]
    splits["catalog_release"] = "data/catalogs/p1/v4/catalog.json"
    if fp:
        splits["expected_id_cards"].append("FP")
    splits["world2"] = {
        "train_geometry_max": 40,
        "train_card_mean_max": 12,
        "target_families_per_geometry": 30,
        "enforce_caps": enforce_caps,
    }
    return config


def validate_split_config(config: dict[str, Any]) -> dict[str, Any]:
    splits = config["splits"]
    if splits.get("case_isolation") not in (None, "geometry_sha256"):
        raise ValueError("unsupported split isolation key")
    ind = splits["in_distribution"]
    held = splits["held_out"]
    quotas = splits["quotas"]
    if held["backend"]["backend"] in ind["backends"]:
        raise ValueError("the held-out backend must not be an in-distribution backend")
    fraction = Fraction(str(ind["noncooperative"]["family_fraction"]))
    if not 0 <= fraction < 1:
        raise ValueError("noncooperative family_fraction must be in [0, 1)")
    sizes = quotas["train_nested_sizes"]
    if not sizes or any(type(s) is not int or s < 1 for s in sizes) or sorted(set(sizes)) != sizes:
        raise ValueError("train_nested_sizes must be strictly increasing positive integers")
    for name in ("val_id", "test_id"):
        if type(quotas[name]) is not int or quotas[name] < 1:
            raise ValueError(f"{name} quota must be a positive integer")
    for axis in ("backend", "scenario_card"):
        if type(quotas["test_ood"][axis]) is not int or quotas["test_ood"][axis] < 1:
            raise ValueError(f"test_ood {axis} quota must be a positive integer")
    rate = splits["over_collection"]["pilot_infra_reject_rate"]
    if rate is not None and not 0 <= Fraction(str(rate)) < 1:
        raise ValueError("pilot_infra_reject_rate must be null or in [0, 1)")
    if splits.get("cell_weighting", "equal_per_cell") not in ("equal_per_cell", "equal_per_card"):
        raise ValueError("cell_weighting must be equal_per_cell or equal_per_card")
    if not isinstance(splits.get("os_pattern_strata", False), bool):
        raise TypeError("os_pattern_strata must be a boolean")
    if novelty := splits.get("novelty"):
        if splits.get("case_isolation") != "geometry_sha256":
            raise ValueError("novelty requires isolated geometry")
        if novelty["resolution_m"] != 0.1 or not 0 <= novelty["max_preferred_iou"] <= 1:
            raise ValueError("invalid occupancy novelty configuration")
    return config


def card_balanced_cells(
    card_cells: dict[str, Sequence[tuple[str, float, str]]],
) -> tuple[tuple[str, float, str], ...]:
    """D-ENV E7: every card gets the same share, split evenly over its cells.

    Round ``k`` visits every card once (cards in order) and takes the card's cell
    ``(k + j) mod n_card`` (``j`` = card position, so widths differ across cards in a round).
    ``lcm`` of the cell counts rounds make one period in which each cell of a card appears
    equally often. A cell excluded from the catalog is simply absent: its share falls to the
    card's other cells."""
    cards = sorted(card_cells)
    period = reduce(lambda a, b: a * b // gcd(a, b), (len(card_cells[c]) for c in cards), 1)
    return tuple(
        card_cells[card][(k + j) % len(card_cells[card])]
        for k in range(period)
        for j, card in enumerate(cards)
    )


def diagonal_order(rows: Sequence[Any], cols: Sequence[Any]) -> list[tuple[Any, Any]]:
    """All (row, col) pairs, ordered so that both coordinates change at every step.

    Step ``k`` takes row ``k mod R`` and column ``(k + k // lcm(R, C)) mod C``: a bijection on
    the R x C grid whose every window of R (resp. C) consecutive steps meets distinct rows
    (resp. columns).
    """
    n_rows, n_cols = len(rows), len(cols)
    period = n_rows * n_cols // gcd(n_rows, n_cols)
    out = [(rows[k % n_rows], cols[(k + k // period) % n_cols]) for k in range(n_rows * n_cols)]
    if len(set(out)) != len(out):
        raise AssertionError("diagonal order is not a bijection")
    return out


def _integer_weights(fractions: Sequence[Fraction]) -> tuple[int, ...]:
    common = reduce(lambda a, b: a * b // gcd(a, b), (f.denominator for f in fractions), 1)
    ints = [int(f * common) for f in fractions]
    divisor = reduce(gcd, ints)
    return tuple(v // divisor for v in ints)


def weighted_round_robin(weights: Sequence[int]) -> Iterator[int]:
    """Smooth weighted round-robin over indices; ties go to the lower index."""
    total = sum(weights)
    if total <= 0 or any(w < 0 for w in weights):
        raise ValueError("weighted round-robin needs non-negative weights with a positive sum")
    current = [0] * len(weights)
    indices = range(len(weights))
    while True:
        for i in indices:
            current[i] += weights[i]
        best = max(indices, key=lambda i: (current[i], -i))
        current[best] -= total
        yield best


@dataclass(frozen=True, slots=True)
class PartDesign:
    """Classes with integer weights x card-width cells in diagonal order."""

    classes: tuple[tuple[str, str], ...]  # (backend, cooperation class)
    class_weights: tuple[int, ...]
    # (card, width, subtype) in visiting order; a cell may repeat (card-balanced designs).
    cells: tuple[tuple[str, float, str], ...]
    # Per class, its own visiting order when it differs from ``cells`` (D-ENV E2.5: the NC
    # class only visits cells holding a case that admits scripted_noncoop); None = ``cells``.
    class_cells: tuple[tuple[tuple[str, float, str], ...] | None, ...] | None = None

    # p1-v6 locks the finite slot order after the card quotas and geometry transfers.
    release_order: tuple[Stratum, ...] | None = None

    def cells_for(self, index: int) -> tuple[tuple[str, float, str], ...]:
        own = None if self.class_cells is None else self.class_cells[index]
        return self.cells if own is None else own

    def strata(self) -> list[Stratum]:
        return [
            Stratum(c[0], c[1], b, h, c[2])
            for i, (b, h) in enumerate(self.classes)
            for c in dict.fromkeys(self.cells_for(i))
        ]

    def target_share(self, stratum: Stratum) -> Fraction:
        index = self.classes.index((stratum.backend, stratum.cooperation_class))
        cell = (stratum.scenario_card_id, stratum.corridor_width_m, stratum.subtype)
        cells = self.cells_for(index)
        return Fraction(
            self.class_weights[index] * cells.count(cell),
            sum(self.class_weights) * len(cells),
        )

    def sequence(self) -> Iterator[Stratum]:
        """Infinite interleaved stratum sequence (see the module docstring)."""
        n_classes = len(self.classes)
        lists = [self.cells_for(i) for i in range(n_classes)]
        offsets = [(i * len(lists[i])) // n_classes for i in range(n_classes)]
        walked = [0] * n_classes
        for i in weighted_round_robin(self.class_weights):
            n_cells = len(lists[i])
            cell = lists[i][(offsets[i] + walked[i]) % n_cells]
            walked[i] += 1
            backend, h_class = self.classes[i]
            yield Stratum(cell[0], cell[1], backend, h_class, cell[2])


def stratum_quotas(design: PartDesign, quota: int) -> dict[Stratum, int]:
    """Families per stratum for a part of ``quota`` families: its first ``quota`` picks."""
    counts = dict.fromkeys(design.strata(), 0)
    picks = design.sequence()
    for _ in range(quota):
        counts[next(picks)] += 1
    return counts


def _exact_card_quotas(design, quota):
    """Divide every part equally across cards, subject to its eligible strata."""
    cards = sorted({s.scenario_card_id for s in design.strata()})
    each, extra = divmod(quota, len(cards))
    counts = dict.fromkeys(design.strata(), 0)
    for rank, card in enumerate(cards):
        classes, weights, lists = [], [], []
        for i, key in enumerate(design.classes):
            cells = tuple(dict.fromkeys(c for c in design.cells_for(i) if c[0] == card))
            if cells:
                classes.append(key)
                weights.append(design.class_weights[i])
                lists.append(cells)
        part = PartDesign(tuple(classes), tuple(weights), lists[0], tuple(lists))
        counts.update(stratum_quotas(part, each + (rank < extra)))
    return counts


def interleave(design: PartDesign, available: dict[Stratum, int]) -> list[Stratum]:
    """Picks of the design sequence until every stratum has used its ``available`` families.

    Exhausted strata are skipped. When ``available`` holds the counts of the first ``quota``
    picks plus reserves, the first ``quota`` picks are those of the plain sequence.
    """
    remaining = {s: n for s, n in available.items() if n > 0}
    need = sum(remaining.values())
    out: list[Stratum] = []
    if need == 0:
        return out
    for s in design.sequence():
        if remaining.get(s, 0) > 0:
            remaining[s] -= 1
            out.append(s)
            if len(out) == need:
                break
    return out


def _capped_training(design, counts, buckets, geometries, cap):
    """Assign local capacity first and transfer only overflow to the nearest width."""
    uses = Counter()
    chosen = defaultdict(list)
    alternatives = defaultdict(list)
    eligibility = Counter(g for bucket in buckets.values() for g in {geometries[c] for c in bucket})
    for s, bucket in buckets.items():
        if bucket:
            alternatives[s.scenario_card_id, s.backend, s.cooperation_class].append(s)

    def pick(stratum):
        case_id = min(
            (c for c in buckets[stratum] if uses[geometries[c]] < cap),
            key=lambda c: (uses[geometries[c]], eligibility[geometries[c]], c),
            default=None,
        )
        if case_id is not None:
            uses[geometries[case_id]] += 1
            chosen[stratum].append(case_id)
        return case_id

    overflow = []
    for stratum in interleave(design, counts):
        if pick(stratum) is None:
            overflow.append(stratum)
    moves = Counter()
    for source in overflow:
        destinations = alternatives[source.scenario_card_id, source.backend, source.cooperation_class]
        ordered = sorted(destinations, key=lambda s: (
            abs(s.corridor_width_m - source.corridor_width_m),
            s.subtype != source.subtype,
            s,
        ))
        for dest in ordered:
            if pick(dest) is not None:
                moves[source, dest] += 1
                break
        else:
            raise ValueError(f"insufficient train geometry capacity for {source} at cap {cap}")
    transfers = [
        {"from": source.as_dict(), "to": dest.as_dict(), "families": count}
        for (source, dest), count in sorted(moves.items())
    ]
    return {s: len(chosen[s]) for s in counts}, chosen, transfers


def _assign_layout_parts(cases, *, plan_id, held_card, held_backend, id_backends, allowed, novelty=None, prefer_lowest_iou=False):
    """Reserve whole geometries for each evaluation part, with remaining layouts in train."""
    groups = {}
    for case in cases:
        groups.setdefault(case["geometry_sha256"], []).append(case)
    needs_by_part = {}
    for part in PART_ORDER:
        ood_card = part == "test_ood_scenario_card"
        backends = (held_backend,) if part == "test_ood_backend" else id_backends
        needs_by_part[part] = {
            geometry: {
                ((case["scenario_card_id"], nominal_width(case), case.get("os_pattern", "")), backend)
                for case in group for backend in backends if allowed(case["case_id"], backend)
            }
            for geometry, group in groups.items()
            if all((case["scenario_card_id"] == held_card) == ood_card for case in group)
        }
    assignment = {}
    # Protect training coverage first. A sparse cell in an evaluation part hands its
    # quota to available cells of the same card through the usual E7 allocator.
    for part in ("train", *PART_ORDER[:-1]):
        remaining = {g: pairs for g, pairs in needs_by_part[part].items() if pairs and g not in assignment}
        uncovered = set().union(*remaining.values())
        counts = {}
        for pairs in remaining.values():
            for pair in pairs:
                counts[pair] = counts.get(pair, 0) + 1
        prefer_novel = novelty is not None and part in ("val_id", "test_id")
        potential_training = {
            geometry for geometry, pairs in needs_by_part["train"].items()
            if pairs and assignment.get(geometry, "train") == "train"
        }
        novelty_scores, rankings = {}, {}
        if prefer_novel and not prefer_lowest_iou:
            # Compare to every layout still eligible for training. This upper bound can
            # only fall as other layouts are reserved for evaluation.
            for geometry in remaining:
                score = novelty.max_iou(
                    geometry, {case["scenario_card_id"] for case in groups[geometry]},
                    potential_training,
                )
                novelty_scores[geometry] = 0.0 if score is None else score

        def current_iou(geometry, rankings=rankings, potential_training=potential_training):
            if geometry not in rankings:
                cards = {case["scenario_card_id"] for case in groups[geometry]}
                rankings[geometry] = novelty.rank_same_card_iou(geometry, cards, potential_training)
            return next((score for score, other in rankings[geometry] if other in potential_training), 0.0)

        while uncovered:
            if prefer_novel and prefer_lowest_iou:
                scarcest = min(uncovered, key=lambda pair: (counts[pair], pair))
                geometry = min(
                    (g for g, cover in remaining.items() if scarcest in cover),
                    key=lambda g: (current_iou(g), -len(remaining[g] & uncovered), fingerprint((plan_id, part, g))),
                )
                potential_training.discard(geometry)
            else:
                geometry = min(remaining, key=lambda g: (
                    -sum(Fraction(1, counts[pair]) for pair in sorted(remaining[g] & uncovered)),
                    novelty_scores.get(g, 0.0) > novelty.threshold if prefer_novel else False,
                    novelty_scores.get(g, 0.0),
                    fingerprint((plan_id, part, g)),
                ))
            uncovered -= remaining.pop(geometry)
            assignment[geometry] = part
    for geometry in sorted(groups):
        if geometry not in assignment:
            assignment[geometry] = next(
                (part for part in ("train", "test_ood_scenario_card", "test_ood_backend")
                 if needs_by_part[part].get(geometry)), None,
            )
        if assignment[geometry] is None:
            raise ValueError(f"geometry {geometry} has no eligible split part")
    return {case["case_id"]: assignment[g] for g, group in groups.items() for case in group}


class SplitAllocation:
    """Deterministic family allocation of a catalog under the D18 split configuration."""

    def __init__(self, catalog: dict[str, Any], config: dict[str, Any], plan_id: str) -> None:
        validate_split_config(config)
        self.config = config
        self.plan_id = plan_id
        splits = config["splits"]
        world2 = splits.get("world2")
        ind, held, quotas = splits["in_distribution"], splits["held_out"], splits["quotas"]
        nc = ind["noncooperative"]
        held_card = held["scenario_card"]["scenario_card_id"]
        held_backend = held["backend"]["backend"]

        by_pattern = bool(splits.get("os_pattern_strata", False))
        card_balanced = splits.get("cell_weighting", "equal_per_cell") == "equal_per_card"
        isolated = splits.get("case_isolation") == "geometry_sha256"
        cases = catalog["cases"]
        if isolated:
            from .layout_diversity import ND_COUNTEREXAMPLE

            cases = [case for case in cases if case["case_id"] != ND_COUNTEREXAMPLE]
        cells: dict[tuple[str, float, str], list[str]] = {}
        for case in cases:
            sub = case.get("os_pattern", "") if by_pattern else ""
            cell = (case["scenario_card_id"], float(nominal_width(case)), sub)
            cells.setdefault(cell, []).append(case["case_id"])
        self.cell_cases = {cell: sorted(ids) for cell, ids in cells.items()}
        self.nc_allowed = {
            case["case_id"]: bool(case.get("solvability", {}).get("noncooperative_allowed", True))
            for case in catalog["cases"]
        }
        # B4 (2026-12-07): a (case, backend) pair can be excluded (e.g. OS_CONVERGE timing).
        self.backend_exclusions = {
            case["case_id"]: dict(case.get("backend_exclusions", {})) for case in catalog["cases"]
        }
        if held_card not in {card for card, _, _ in self.cell_cases}:
            raise ValueError(f"held-out scenario card {held_card!r} is not in the catalog")
        needed = {*ind["backends"], held_backend}
        nc_fraction = Fraction(str(nc["family_fraction"]))
        if nc_fraction:
            needed.add(nc["backend"])
        for case in catalog["cases"]:
            missing = needed - set(case["backend_configs"])
            if missing:
                raise ValueError(
                    f"case {case['case_id']} lacks backend configs {sorted(missing)}; "
                    "requalify the catalog"
                )

        coop = [(b, h) for b in ind["backends"] for h in ind["cooperation_classes"]]
        id_classes = list(coop)
        id_fracs = [(1 - nc_fraction) / len(coop)] * len(coop)
        if nc_fraction:
            id_classes.append((nc["backend"], nc["candidate_class"]))
            id_fracs.append(nc_fraction)
        id_weights = _integer_weights(id_fracs)

        def cells_of(cards: list[str]) -> tuple[tuple[str, float, str], ...]:
            if card_balanced:
                return card_balanced_cells(
                    {card: sorted(cell for cell in self.cell_cases if cell[0] == card) for card in cards}
                )
            widths = sorted({w for c, w, _ in self.cell_cases if c in cards})
            return tuple(
                (c, w, "") for c, w in diagonal_order(cards, widths) if (c, w, "") in self.cell_cases
            )

        id_cards = sorted({c for c, _, _ in self.cell_cases if c != held_card})
        self.cards_without_cells = sorted(set(splits.get("expected_id_cards", ())) - set(id_cards))
        self._nc_backend = nc["backend"]

        novelty = None
        if rules := splits.get("novelty"):
            from .world_novelty import WorldNovelty

            novelty = WorldNovelty(catalog, cases, rules)
        # The assignment seed depends on case eligibility rather than final catalog
        # metadata, since the catalog itself publishes the resulting eval IoU.
        assignment_seed = (
            fingerprint(("p1-v6", sorted((c["case_id"], c["geometry_sha256"],
                                          sorted(self.backend_exclusions[c["case_id"]]),
                                          self.nc_allowed[c["case_id"]]) for c in cases)))
            if world2 else plan_id
        )
        self.case_parts = (
            _assign_layout_parts(
                cases, plan_id=assignment_seed, held_card=held_card, held_backend=held_backend,
                id_backends=tuple(dict.fromkeys(b for b, _ in id_classes)), allowed=self.allowed,
                novelty=novelty, prefer_lowest_iou=bool(world2),
            ) if isolated else {}
        )

        self.novelty = novelty.scores(cases, self.case_parts) if novelty is not None else {}

        def case_pool(cell, backend, part):
            return [
                c for c in self.cell_cases[cell]
                if self.allowed(c, backend) and (not isolated or self.case_parts[c] == part)
            ]

        def own_cells_of(cards: list[str], backend: str, part: str) -> tuple[tuple[str, float, str], ...] | None:
            """E2.5 / B4: a class visits only cells holding a case its backend may run
            (None = all cells); a card keeps its equal share over its remaining cells."""
            ok = {cell for cell in self.cell_cases if case_pool(cell, backend, part)}
            full = cells_of(cards)
            if all(cell in ok for cell in full):
                return None
            if card_balanced:
                return card_balanced_cells(
                    {
                        card: sorted(cell for cell in self.cell_cases if cell[0] == card and cell in ok)
                        for card in cards
                        if any(cell[0] == card and cell in ok for cell in self.cell_cases)
                    }
                )
            return tuple(cell for cell in full if cell in ok)

        def class_cells(cards: list[str], part: str, classes=None):
            classes = id_classes if classes is None else classes
            own = [own_cells_of(cards, backend, part) for backend, _ in classes]
            for (backend, _), cells in zip(classes, own, strict=True):
                if cells is not None and not cells:
                    raise ValueError(f"no cell of {cards} admits {backend}")
            return None if all(c is None for c in own) else tuple(own)

        sfm_classes = tuple((held_backend, h) for h in held["backend"]["cooperation_classes"])
        train_design = PartDesign(
            tuple(id_classes), id_weights, cells_of(id_cards), class_cells(id_cards, "train")
        )
        self.designs = {"train": train_design}
        for part in ("val_id", "test_id"):
            self.designs[part] = (
                PartDesign(tuple(id_classes), id_weights, cells_of(id_cards), class_cells(id_cards, part))
                if isolated else train_design
            )
        self.designs.update({
            "test_ood_backend": PartDesign(
                sfm_classes, (1,) * len(sfm_classes), cells_of(id_cards),
                class_cells(id_cards, "test_ood_backend", sfm_classes)
            ),
            "test_ood_scenario_card": PartDesign(
                tuple(id_classes), id_weights, cells_of([held_card]), class_cells([held_card], "test_ood_scenario_card")
            ),
        })
        self.part_quota = {
            "val_id": quotas["val_id"],
            "test_id": quotas["test_id"],
            "test_ood_backend": quotas["test_ood"]["backend"],
            "test_ood_scenario_card": quotas["test_ood"]["scenario_card"],
            "train": max(quotas["train_nested_sizes"]),
        }
        self.train_nested_sizes = tuple(quotas["train_nested_sizes"])
        rate = splits["over_collection"]["pilot_infra_reject_rate"]
        self.reject_rate = None if rate is None else Fraction(str(rate))

        self.families: list[PlannedFamily] = []
        self.by_part: dict[str, list[PlannedFamily]] = {}
        self.stratum_quota: dict[str, dict[Stratum, int]] = {}
        self.geometry_quota_transfers = []
        geometries = {c["case_id"]: c["geometry_sha256"] for c in cases} if world2 else {}
        self.original_train_quota = {}
        for part in PART_ORDER:
            design = self.designs[part]
            quota = _exact_card_quotas if world2 else stratum_quotas
            counts = quota(design, self.part_quota[part])
            buckets = {
                s: case_pool((s.scenario_card_id, s.corridor_width_m, s.subtype), s.backend, part)
                for s in counts
            }
            chosen = {}
            if world2 and part == "train":
                self.original_train_quota = counts.copy()
                if world2["enforce_caps"]:
                    counts, chosen, self.geometry_quota_transfers = _capped_training(
                        design, counts, buckets, geometries, world2["train_geometry_max"],
                    )
            self.stratum_quota[part] = counts
            pools = {s: self._pool_size(n) for s, n in counts.items()}
            ordered = {s: self._stratum_order(part, s, pools[s]) for s in counts}
            cursor = dict.fromkeys(counts, 0)
            case_uses: Counter[str] = Counter()
            eligible_strata = Counter(
                case_id for s, bucket in buckets.items() if pools[s] for case_id in bucket
            ) if isolated else Counter()
            split, axis = PART_SPLIT[part]
            families: list[PlannedFamily] = []
            for rank, s in enumerate(interleave(design, pools), 1):
                position = cursor[s]
                cursor[s] += 1
                bucket = buckets[s]
                if not bucket:
                    raise ValueError(f"no case of cell {s} admits {s.backend}")
                # Share the rotation across backend and H/NC strata in p1-v4.
                # Give cases with fewer eligible strata an early slot when tied.
                if s in chosen and position < counts[s]:
                    case_id = chosen[s][position]
                elif isolated:
                    case_id = min(bucket, key=lambda c: (case_uses[geometries.get(c, c)], eligible_strata[c], c))
                    case_uses[geometries.get(case_id, case_id)] += 1
                else:
                    case_id = bucket[position % len(bucket)]
                families.append(
                    PlannedFamily(
                        part=part,
                        split=split,
                        ood_axis=axis,
                        stratum=s,
                        stratum_rank=position,
                        part_rank=rank,
                        is_reserve=position >= counts[s],
                        family_id=ordered[s][position],
                        case_id=case_id,
                    )
                )
            if world2:
                self.designs[part] = replace(
                    design, release_order=tuple(f.stratum for f in families if not f.is_reserve),
                )
            self.by_part[part] = families
            self.families.extend(families)
        self.eval_iou_by_geometry = {}
        if world2:
            self.eval_iou_by_geometry = novelty.evaluation_geometry(cases, self.families, self.case_parts)
        ids = [f.family_id for f in self.families]
        if len(set(ids)) != len(ids):
            raise ValueError("family_id collision in the split allocation")

    def allowed(self, case_id: str, backend: str) -> bool:
        if backend == self._nc_backend:
            return self.nc_allowed[case_id]
        return backend not in self.backend_exclusions[case_id]

    def _pool_size(self, quota: int) -> int:
        if self.reject_rate is None or quota == 0:
            return quota
        return ceil(Fraction(quota) / (1 - self.reject_rate))

    def _stratum_order(self, part: str, stratum: Stratum, pool: int) -> list[str]:
        return sorted(
            fingerprint((self.plan_id, "family", part, stratum.as_dict(), ordinal))
            for ordinal in range(pool)
        )

    def summary(self) -> dict[str, Any]:
        out: dict[str, Any] = {}
        if self.config["splits"].get("expected_id_cards") is not None:
            out["cards_without_cells"] = list(self.cards_without_cells)
        for part in PART_ORDER:
            families = self.by_part[part]
            out[part] = {
                "quota": self.part_quota[part],
                "families_including_reserve": len(families),
                "reserve_families": sum(f.is_reserve for f in families),
                "strata": len(self.designs[part].strata()),
            }
        out["over_collection"] = (
            "PENDING_PILOT_REJECT_RATE"
            if self.reject_rate is None
            else f"pool = ceil(quota / (1 - {self.reject_rate}))"
        )
        return out


def select_release(
    families: Sequence[PlannedFamily],
    design: PartDesign,
    quota: int,
    excluded: set[str],
) -> list[PlannedFamily]:
    """First ``quota`` QA-kept families of a part, in the design's interleaved order.

    p1-v6 uses the finite, locked order after quota transfers. Earlier plans use the
    design's unconstrained sequence. An infrastructure rejection takes the next kept
    family from the same stratum, with an error if that stratum is out of reserves.
    """
    kept: dict[Stratum, list[PlannedFamily]] = {}
    for family in sorted(families, key=lambda f: (f.stratum, f.stratum_rank)):
        if family.family_id not in excluded:
            kept.setdefault(family.stratum, []).append(family)
    cursor: dict[Stratum, int] = {}
    out: list[PlannedFamily] = []
    if design.release_order is not None and quota > len(design.release_order):
        raise ValueError(f"release quota {quota} exceeds {len(design.release_order)} planned slots")
    picks = design.sequence() if design.release_order is None else iter(design.release_order)
    while len(out) < quota:
        s = next(picks)
        bucket = kept.get(s, [])
        position = cursor.get(s, 0)
        if position >= len(bucket):
            raise ValueError(
                f"stratum {s.as_dict()} has no QA-kept family left for the quota; "
                "collect reserve families"
            )
        out.append(bucket[position])
        cursor[s] = position + 1
    return out


def nested_train_subsets(
    allocation: SplitAllocation, excluded: set[str]
) -> dict[int, list[PlannedFamily]]:
    """Train subsets for every milestone; each one is a prefix of the next (2k c 5k c 10k)."""
    largest = select_release(
        allocation.by_part["train"],
        allocation.designs["train"],
        max(allocation.train_nested_sizes),
        excluded,
    )
    return {size: largest[:size] for size in allocation.train_nested_sizes}


def check_split_isolation(records: Sequence[dict[str, Any]], config: dict[str, Any]) -> dict[str, Any]:
    """T09-style check on plan records: no family in two splits, held-out conditions only OOD."""
    splits = config["splits"]
    held_backend = splits["held_out"]["backend"]["backend"]
    held_card = splits["held_out"]["scenario_card"]["scenario_card_id"]
    family_split: dict[str, str] = {}
    case_split: dict[str, str] = {}
    geometry_split: dict[str, str] = {}
    for record in records:
        family, split = record["branch_family_id"], record["split"]
        if family_split.setdefault(family, split) != split:
            raise ValueError(f"family {family} appears in two splits")
        if record["split_group_id"] != family:
            raise ValueError("split_group_id must equal branch_family_id")
        if splits.get("case_isolation"):
            case, geometry = record["case_id"], record["geometry_sha256"]
            if case_split.setdefault(case, split) != split:
                raise ValueError(f"case {case} appears in two splits")
            if geometry_split.setdefault(geometry, split) != split:
                raise ValueError(f"geometry {geometry} appears in two splits")
        axis = record["split_assignment"]["ood_axis"]
        if split != "test_ood" and (
            record["backend"] == held_backend or record["scenario_card_id"] == held_card
        ):
            raise ValueError(f"held-out condition leaked into {split}: {record['case_id']}")
        if axis == "backend" and (
            record["backend"] != held_backend or record["scenario_card_id"] == held_card
        ):
            raise ValueError("OOD backend axis must use the held-out backend on ID cards only")
        if axis == "scenario_card" and (
            record["scenario_card_id"] != held_card or record["backend"] == held_backend
        ):
            raise ValueError("OOD card axis must use the held-out card with ID backends only")
    per_split: dict[str, int] = {}
    for split in family_split.values():
        per_split[split] = per_split.get(split, 0) + 1
    return {"verified": True, "families_per_split": per_split}
