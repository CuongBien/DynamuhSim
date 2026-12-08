"""Generate p1/v3 to p1/v4 plan and catalog tables for the research report."""

from __future__ import annotations

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from narrow_nav.dataset.layout_diversity import cell_key
from narrow_nav.dataset.master_plan import StratifiedMasterPlan
from narrow_nav.dataset.splits import load_split_qa_config
from scripts.dataset.world2_qualify import BASE, ROOT
from scripts.dataset.world_report import PARTS, _table, _transition, index


def reuse_rows(before, after):
    card = lambda c: c["scenario_card_id"]
    _, _, old, old_nc, old_tot = index(before, card)
    _, _, new, new_nc, new_tot = index(after, card)

    def reuse(counter):
        return f"{sum(counter.values()) / len(counter):.2f} / {max(counter.values())}" if counter else "—"

    def nc_rate(n, total):
        return f"{n}/{total} ({n / total:.2%})" if total else "—"

    for k in sorted(old_tot.keys() | new_tot.keys()):
        yield (*k, reuse(old[k]), reuse(new[k]), nc_rate(old_nc[k], old_tot[k]), nc_rate(new_nc[k], new_tot[k]))


def render(before, after):
    data = after.catalog["world_diversity_v2"]
    expected = {
        tuple(row["cell"]) for p in data["phases"] for row in p["cells"]
    } | {("FA", 0.9, ""), ("BC", 0.9, "")}
    yield from _transition(before, after, "Hình học theo card", ("Card",), lambda c: c["scenario_card_id"])
    yield from _transition(before, after, "Hình học theo ô", ("Card", "m", "Mẫu OS"), cell_key, expected)
    yield "## Lượt lặp, NC và chuyển quota"
    yield ""
    yield from _table(("Card", "Split", "TB / max v3", "TB / max v4", "NC v3", "NC v4"), reuse_rows(before, after))
    transfers = Counter()
    for move in data["geometry_quota_transfers"]:
        src, dst = move["from"], move["to"]
        transfers[(src["scenario_card_id"], src["corridor_width_m"], src.get("subtype", ""),
                   dst["corridor_width_m"], dst.get("subtype", ""), src["backend"], src["cooperation_class"])] += move["families"]
    yield from _table(("Card", "Bề rộng nguồn", "Mẫu nguồn", "Bề rộng đích", "Mẫu đích", "Backend", "H/NC", "Family"),
                      ((*k, v) for k, v in sorted(transfers.items())))
    if not transfers:
        yield "Không phát sinh chuyển quota do trần 40."
        yield ""
    fp = data["fp"]
    yield "## FP và qualification"
    yield ""
    yield from _table(
        ("Lượt thử FP", "Đạt native", "Hình học train", "Đưa vào dataset v1"),
        [(fp["attempted"], fp["qualified"], fp.get("train_geometries", 0), "Có" if fp["included"] else "Loại")],
    )
    recipes = Counter(c["floorplan"]["recipe"] for c in after.catalog["cases"] if c["scenario_card_id"] == "FP")
    yield from _table(("Cấu trúc FP", "Case"), sorted(recipes.items()))
    reasons, pairs = Counter(), Counter()
    rows = []
    for phase_number, phase in enumerate(data["phases"], 1):
        rejected = defaultdict(Counter)
        for row in phase["rejected_trials"]:
            reason = row["reason"]
            if reason.startswith("human_") and reason.endswith("breaks the lane distance"):
                reason = "human_endpoint_d13_lane"
            rejected[tuple(row["cell"])][reason] += 1
            reasons[reason] += 1
        pairs.update((r["backend"], r["reason"]) for r in phase["excluded_pairs"])
        for row in phase["cells"]:
            cell = tuple(row["cell"])
            rows.append((phase_number, *cell, row["attempted"], row["accepted"], row["target"],
                         ", ".join(f"{k} {v}" for k, v in sorted(rejected[cell].items()))))
    yield from _table(("Pha", "Card", "m", "Mẫu OS", "Thử", "Đạt", "Mục tiêu", "Lý do bị loại"), rows)
    yield from _table(("Lý do loại case", "Số lượt"), sorted(reasons.items()))
    yield from _table(("Backend", "Lý do loại cặp", "Số cặp"),
                      ((b, reason, n) for (b, reason), n in sorted(pairs.items())))
    yield "## Novelty và thẻ độ phức tạp"
    yield ""
    active = {
        (f.part, c["scenario_card_id"], c["geometry_sha256"])
        for f in after.allocation.families
        if f.split != "train" and not f.is_reserve
        for c in (after.cases_by_id[f.case_id],)
    }
    assigned = data["eval_iou_by_geometry"]
    unscheduled = sum(not row["used_in_plan"] for row in assigned.values())
    yield f"Catalog ghi IoU cho {len(assigned)} hình học được gán eval, gồm {unscheduled} hình học không có family trong plan."
    yield ""
    scores = defaultdict(list)
    for geometry, row in assigned.items():
        for card, value in row["by_card"].items():
            key = row["part"], card
            if (*key, geometry) in active:
                scores[key].append(value)
    rows = []
    for (part, card), ious in sorted(scores.items()):
        values = [v for v in ious if v is not None]
        cuts = np.quantile(values, [0, 0.25, 0.5, 0.75, 0.95, 1]) if values else ()
        low = sum(v <= 0.85 for v in values)
        rows.append((part, card, len(ious), len(ious) - len(values), low, len(values) - low,
                     f"{low / len(values):.1%}" if values else "—",
                     " / ".join(f"{v:.3f}" for v in cuts)))
    yield from _table(("Phần eval", "Card", "Hình học", "Thiếu train cùng card", "≤0,85", ">0,85", "% đạt",
                       "min / P25 / P50 / P75 / P95 / max"), rows)
    tags = after.catalog["complexity_by_case_id"]
    tiers = ("easy", "medium", "hard")
    all_tiers = Counter(t["complexity_tier"] for t in tags.values())
    rows = [("catalog (case)", *(all_tiers[t] for t in tiers))]
    for part in PARTS:
        counts = Counter(tags[f.case_id]["complexity_tier"] for f in after.allocation.families
                         if f.split == part and not f.is_reserve)
        rows.append((f"{part} (family)", *(counts[t] for t in tiers)))
    yield from _table(("Phạm vi", *tiers), rows)
    cuts = after.catalog["complexity"]["thresholds"]
    yield from _table(("Yếu tố", "Q1", "Q2"), ((k, *v) for k, v in (*cuts["factors"].items(), ("score", cuts["complexity_score"]))))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--catalog", type=Path, default=ROOT / "data/catalogs/p1/v4/catalog.json")
    p.add_argument("--out", type=Path, required=True)
    args = p.parse_args()
    before = StratifiedMasterPlan(json.loads(BASE.read_bytes()),
                                 load_split_qa_config(ROOT / "configs/dataset/d18_splits_qa_v4.yaml"))
    c = json.loads(args.catalog.read_bytes())
    after = StratifiedMasterPlan(c, c["world_diversity_v2"]["split_config"])
    args.out.write_text("\n".join(render(before, after)), encoding="utf-8")


if __name__ == "__main__":
    main()
