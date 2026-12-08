"""World-aligned occupied-cell IoU for D-WORLD plan allocation and reporting."""

from __future__ import annotations

from collections import defaultdict

from .layout_diversity import occupancy_cells


class WorldNovelty:
    def __init__(self, catalog, cases, rules):
        self.threshold = rules["max_preferred_iou"]
        self.cards = defaultdict(set)
        rasters = {}
        layouts = catalog["geometry_by_layout_id"]
        for case in cases:
            geometry = case["geometry_sha256"]
            self.cards[case["scenario_card_id"]].add(geometry)
            if geometry not in rasters:
                rasters[geometry] = occupancy_cells(layouts[case["layout_id"]], rules["resolution_m"])
        # A common world-aligned bit index accelerates intersection. Each pair's
        # occupied IoU still uses its own union bounding rectangle and one-cell border.
        x0 = min(bounds[0] for _, bounds in rasters.values())
        y0 = min(bounds[1] for _, bounds in rasters.values())
        width = max(bounds[2] for _, bounds in rasters.values()) - x0 + 1
        self.bits = {}
        self.counts = {}
        for geometry, (free, bounds) in rasters.items():
            bitmap = bytearray(((bounds[3] - y0 + 1) * width + 7) // 8)
            for x, y in free:
                offset = (y - y0) * width + x - x0
                bitmap[offset // 8] |= 1 << (offset % 8)
            self.bits[geometry] = int.from_bytes(bitmap, "little")
            self.counts[geometry] = len(free), bounds

    def iou(self, a, b):
        free_a, (ax0, ay0, ax1, ay1) = self.counts[a]
        free_b, (bx0, by0, bx1, by1) = self.counts[b]
        area = (max(ax1, bx1) - min(ax0, bx0) + 3) * (max(ay1, by1) - min(ay0, by0) + 3)
        common_free = (self.bits[a] & self.bits[b]).bit_count()
        return float((area - free_a - free_b + common_free) / (area - common_free))

    def max_iou(self, geometry, cards, training):
        same_card = set().union(*(self.cards[card] for card in cards))
        return max((self.iou(geometry, other) for other in (same_card & training) - {geometry}), default=None)

    def rank_same_card_iou(self, geometry, cards, training):
        same_card = set().union(*(self.cards[card] for card in cards))
        return sorted(
            ((self.iou(geometry, other), other) for other in (same_card & training) - {geometry}),
            reverse=True,
        )

    def scores(self, cases, assignment):
        training = {c["geometry_sha256"] for c in cases if assignment[c["case_id"]] == "train"}
        return {
            part: {
                geometry: self.max_iou(geometry, [card], training)
                for (card, geometry) in sorted({(c["scenario_card_id"], c["geometry_sha256"]) for c in cases
                                               if assignment[c["case_id"]] == part})
            } for part in ("val_id", "test_id")
        }

    def evaluation_geometry(self, cases, families, assignment):
        """Score every eval-assigned geometry against actual same-card train usage."""
        by_id = {c["case_id"]: (c["scenario_card_id"], c["geometry_sha256"]) for c in cases}
        training, scheduled = defaultdict(set), set()
        for family in families:
            if family.is_reserve:
                continue
            card, geometry = by_id[family.case_id]
            if family.part == "train":
                training[card].add(geometry)
            else:
                scheduled.add(geometry)
        evaluation = defaultdict(set)
        for case_id, (card, geometry) in by_id.items():
            part = assignment[case_id]
            if part != "train":
                evaluation[part, geometry].add(card)
        rows = {}
        for (part, geometry), cards in sorted(evaluation.items()):
            by_card = {card: self.max_iou(geometry, [card], training[card]) for card in sorted(cards)}
            rows[geometry] = {
                "split": "test_ood" if part.startswith("test_ood_") else part,
                "part": part,
                "by_card": by_card,
                "used_in_plan": geometry in scheduled,
                "iou_max_train": max((v for v in by_card.values() if v is not None), default=None),
            }
        return rows
