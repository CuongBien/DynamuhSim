"""Tabulate D-WORLD before/after coverage, quotas, novelty and qualification evidence."""

import argparse
import json
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

from narrow_nav.dataset.layout_diversity import cell_key
from narrow_nav.dataset.master_plan import StratifiedMasterPlan
from narrow_nav.dataset.splits import load_split_qa_config
from scripts.dataset.world_diversity import ROOT, SPLIT

PARTS = ("train", "val_id", "test_id", "test_ood")


def _table(headers, rows):
    yield "| " + " | ".join(headers) + " |"
    yield "| " + " | ".join("---" for _ in headers) + " |"
    for row in rows:
        yield "| " + " | ".join(map(str, row)) + " |"
    yield ""


def _family(case):
    return case.get("world_family", case.get("os_pattern", case["scenario_card_id"]))


def index(plan, key):
    catalog_counts, split_counts = defaultdict(set), defaultdict(set)
    reuses, nc, totals = defaultdict(Counter), Counter(), Counter()
    for case in plan.catalog["cases"]:
        catalog_counts[key(case)].add(case["geometry_sha256"])
    for f in plan.allocation.families:
        if f.is_reserve:
            continue
        case = plan.cases_by_id[f.case_id]
        value, geometry = key(case), case["geometry_sha256"]
        split_counts[value, f.split].add(geometry)
        reuses[value, f.split][geometry] += 1
        totals[value, f.split] += 1
        nc[value, f.split] += int(f.stratum.cooperation_class == "NC")
    return catalog_counts, split_counts, reuses, nc, totals


def _transition(before, after, title, columns, key, expected=()):
    yield "## " + title
    yield ""
    totals_a, splits_a, *_ = index(before, key)
    totals_b, splits_b, *_ = index(after, key)

    def arrow(a, b):
        return f"{len(a)} → {len(b)}"

    rows = []
    for cell in sorted(totals_a.keys() | totals_b.keys() | set(expected)):
        parts = cell if isinstance(cell, tuple) else (cell,)
        rows.append([
            *parts, arrow(totals_a[cell], totals_b[cell]),
            *(arrow(splits_a[cell, p], splits_b[cell, p]) for p in PARTS),
        ])
    yield from _table((*columns, "Catalog", *PARTS), rows)


def render(before, after):
    yield "## Số hình học trước và sau"
    yield ""
    yield "Các bảng đếm fingerprint hình học tĩnh. Tỷ lệ NC và lượt lặp dùng đơn vị family."
    yield ""
    yield from _transition(before, after, "Theo họ world", ("Họ",), _family)
    yield from _transition(before, after, "Theo card", ("Card",), lambda c: c["scenario_card_id"])
    phases = after.catalog["world_diversity"]["phases"]
    declared_cells = [
        tuple(row["cell"])
        for phase in (before.catalog["layout_diversity"], *phases)
        for row in phase["cells"]
    ]
    yield from _transition(
        before, after, "Theo ô danh định", ("Card", "m", "Mẫu OS"), cell_key, expected=declared_cells,
    )

    yield "## Thiếu hụt và lý do loại"
    yield ""
    reasons, pairs = Counter(), Counter()
    rows = []
    for phase in phases:
        by_cell = defaultdict(Counter)
        for row in phase["rejected_trials"]:
            by_cell[tuple(row["cell"])][row["reason"]] += 1
            reasons[row["reason"]] += 1
        pairs.update((r["backend"], r["reason"]) for r in phase["excluded_pairs"])
        for row in phase["cells"]:
            cell = tuple(row["cell"])
            missing = row["target_new"] - row["accepted"]
            rows.append([
                phase["phase"], *cell, row["attempted"], row["accepted"], row["target_new"], missing,
                row.get("unavailable_reason") or ", ".join(f"{k} {v}" for k, v in sorted(by_cell[cell].items())),
            ])
    yield from _table(("Pha", "Card", "m", "Mẫu", "Thử", "Đạt", "Mục tiêu", "Thiếu", "Lý do"), rows)
    yield from _table(("Lý do loại case", "Số lượt"), sorted(reasons.items()))
    yield from _table(("Backend", "Lý do loại cặp", "Số cặp"),
                      ((b, reason, n) for (b, reason), n in sorted(pairs.items())))

    yield "## Lượt lặp và tỷ lệ NC"
    yield ""
    key = lambda c: c["scenario_card_id"]
    _, _, before_uses, nc_a, total_a = index(before, key)
    _, _, after_uses, nc_b, total_b = index(after, key)

    def reuse(counter):
        return f"{sum(counter.values()) / len(counter):.2f} / {max(counter.values())}" if counter else "—"

    def rate(n, total):
        return f"{n}/{total} ({n / total:.2%})" if total else "—"

    yield from _table(
        ("Card", "Split", "TB / max v2", "TB / max v3", "NC v2", "NC v3"),
        ((card, split, reuse(before_uses[card, split]), reuse(after_uses[card, split]),
          rate(nc_a[card, split], total_a[card, split]), rate(nc_b[card, split], total_b[card, split]))
         for card, split in sorted(total_a.keys() | total_b.keys())),
    )
    yield from _table(
        ("Card", "NC v2 mọi split", "NC v3 mọi split"),
        (
            (
                card,
                rate(sum(nc_a[card, p] for p in PARTS), sum(total_a[card, p] for p in PARTS)),
                rate(sum(nc_b[card, p] for p in PARTS), sum(total_b[card, p] for p in PARTS)),
            )
            for card in sorted({c for c, _ in total_a.keys() | total_b.keys()})
        ),
    )
    for label, counts in (("v2", before_uses), ("v3", after_uses)):
        total = sum((counter for (card, split), counter in counts.items() if split == "train"), Counter())
        yield f"- {label} train có {len(total)} hình học, trung bình / tối đa {reuse(total)} family mỗi hình học."
    yield f"- NC toàn plan v3 {rate(sum(nc_b.values()), sum(total_b.values()))}."
    yield ""

    from omegaconf import OmegaConf

    goals = OmegaConf.load(ROOT / after.catalog["world_diversity"]["rules_path"]).goals
    if after.catalog["world_diversity"]["geometry_count"] < goals.geometries:
        yield f"Cảnh báo quy mô. Catalog có {after.catalog['world_diversity']['geometry_count']} hình học, mục tiêu {goals.geometries}."
        yield ""
    if sum(total.values()) / len(total) > goals.train_mean or max(total.values()) > goals.train_max:
        yield f"Cảnh báo lượt lặp train. Mốc trung bình {goals.train_mean} và tối đa {goals.train_max} family mỗi hình học."
        yield ""

    yield "## IoU novelty và tag độ phức tạp"
    yield ""
    rows = []
    for split, scores in after.allocation.novelty.items():
        values = [v for v in scores.values() if v is not None]
        quantiles = np.quantile(values, [0, 0.25, 0.5, 0.75, 0.95, 1]) if values else []
        rows.append((
            split, len(scores), len(scores) - len(values), sum(v <= 0.85 for v in values),
            sum(v > 0.85 for v in values), " / ".join(f"{v:.3f}" for v in quantiles),
        ))
    yield from _table(("Split", "Hình học", "Thiếu train cùng card", "≤0,85", ">0,85", "min / P25 / P50 / P75 / P95 / max"), rows)

    tiers = ("easy", "medium", "hard")
    tags = after.catalog["complexity_by_case_id"]
    distribution = Counter(tags[c["case_id"]]["complexity_tier"] for c in after.catalog["cases"])
    rows = [("catalog (case)", *(distribution[t] for t in tiers))]
    for split in PARTS:
        dist = Counter(tags[f.case_id]["complexity_tier"] for f in after.allocation.families
                       if f.split == split and not f.is_reserve)
        rows.append((f"{split} (family)", *(dist[t] for t in tiers)))
    yield from _table(("Phạm vi", *tiers), rows)
    cuts = after.catalog["complexity"]["thresholds"]
    yield from _table(("Yếu tố", "Q1", "Q2"), ((k, *v) for k, v in (*cuts["factors"].items(), ("complexity_score", cuts["complexity_score"]))))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--catalog", default=ROOT / "data/catalogs/p1/v3/catalog.json", type=Path)
    p.add_argument("--out", required=True, type=Path)
    args = p.parse_args()
    plans = []
    for catalog, config in ((ROOT / "data/catalogs/p1/v2/catalog.json", ROOT / "configs/dataset/d18_splits_qa_v3.yaml"),
                            (args.catalog, ROOT / SPLIT)):
        plans.append(StratifiedMasterPlan(json.loads(catalog.read_text()), load_split_qa_config(config)))
    args.out.write_text("\n".join(render(*plans)), encoding="utf-8")


if __name__ == "__main__":
    main()
