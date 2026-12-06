# Dataset card template: NarrowNav World Model dataset

Copy this file for each release and fill the `<…>` fields from the frozen release manifest. Keep the **Known limitations** section word for word: it quotes [release_scope_v1.yaml](../../configs/dataset/release_scope_v1.yaml), and the release manifest carries the same block (`release_scope`, with its SHA-256). Change a statement only through a new `release_scope_vN.yaml` and a researcher decision.

## Identity

| Field | Value |
| --- | --- |
| Release ID | `<release_id>` |
| Plan | `<plan_id>` (split config `<split_config_sha256>`) |
| Code | commit `<sha>`, dirty `<true/false>` |
| Release scope | `release_scope_v1`, SHA-256 `<sha256 of the file>` |
| Human collider mode | `<fixed_cylinder / articulated>` (articulated profile `<id, version, SHA-256>` or none) |

## Composition

| Split | Families | Backends | Notes |
| --- | --- | --- | --- |
| `train` (nested `2k ⊂ 5k ⊂ 10k`) | `<n>` | ORCA, AVM, CSM + `scripted_noncoop` (20 %) | |
| `val_id` | `<n>` | same as train | |
| `test_id` | `<n>` | same as train | |
| `test_ood` backend | `<n>` | SFM only | held-out backend |
| `test_ood` card | `<n>` | ID backends + NC | held-out card `IN_Crossing_Paths` |

## Actor dimensions

Record both columns. The simulation column is what every result uses.

| Actor | PBL6 DOCX (nominal) | Simulation (verified) |
| --- | --- | --- |
| Robot | `b_r = 0.35 m` | collider `0.240 × 0.227 m` at reset; physical polygon `0.24164 × 0.22700 m`; guard disc `r = 0.18 m` |
| Human | `b_h = 0.60 m`, `r_h = 0.30 m` | cylinder `r = 0.25 m` (`0.50 m` diameter)<br>articulated: `<profile>` or not used |
| Planning margin | `d_safe` | `0.05 m` per actor (provisional, not personal space) |

## Known limitations

- **Actor dimensions (D01).** All geometry, clearance, collision and feasibility results use the colliders verified in MuJoCo, not the nominal sizes of the PBL6 specification. The robot collider projects to 0.240 x 0.227 m at reset (physical footprint polygon 0.24164 x 0.22700 m; runtime guard disc r = 0.18 m) against the nominal b_r = 0.35 m. Humans are cylinders of radius 0.25 m (diameter 0.50 m) against the nominal b_h = 0.60 m and r_h = 0.30 m. The planning margin of 0.05 m per actor is provisional and is not a personal-space model. The width screen w < b_r + b_h + 2 d_safe is reported for both the nominal and the simulated sizes.
- **Hesitation realism (P4.11).** The late_hesitant variant (500 ms delayed onset and 1000 ms hesitation, H1/H2, four human backends) is verified only inside the simulator. It has not been compared with real human data, so the release makes no claim that it reproduces real human hesitation.
- **Path irregularity and comfort (P4.12).** Path Irregularity (PI) and surveyed human comfort ratings are not part of release v1: PI has no approved definition or independent evidence in the benchmark, and no human survey was run. Social and comfort claims of release v1 rest only on the P5 metrics it reports.
- **Evaluation model vs deployed model (D18-DEPLOY).** All reported metrics, the 2k/5k/10k data-scaling study included, come from evaluation models trained on the train split only; test_ood (SFM backend, IN_Crossing_Paths card) and the fixed evaluation splits were never used to train them. The model deployed on the real robot (TASK 09.15) is trained once more after the reported metrics are frozen, on train + test_ood (and val/test once they no longer select models); its performance is not part of the reported metrics.
- `<other limitations from the 09.13 pilot report>`

## Quality assurance

Classes follow [DATA_QA_PROTOCOL](DATA_QA_PROTOCOL.md#dataset-release-classes-d18-qa-2026-12-06): excluded `<n>` (by reason), kept `<n>` (by mission outcome), flagged `<n>` (human response), NC `noncooperative_by_design` `<n>`.
