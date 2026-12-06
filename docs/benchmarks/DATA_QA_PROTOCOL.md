# Benchmark data QA

One human backend is injected at composition for each episode. Robot command schedules operate in `robot_base` at 50 ms. They are frozen inputs and receive no ground truth. MuJoCo supplies robot dynamics and authoritative pose and velocity. Human commands retain the requested, limited and executed stages. The committed trace uses the robot tick, the GT export uses exactly 100 ms, and the solver event channel preserves physics substep timestamps at 2 ms. Requested unavailable sensors carry a status. The current benchmark disables sensor requests and records no observation frames. [Runtime contract](../protocols/HUMAN_MODELS_RUNTIME_CONTRACT.md)

Every attempt has an intent, resolved config, trace, GT export, contact and three action channels, runtime manifest and final validity file. A missing manifest or validity file makes the attempt interrupted. The manifest records runtime failure and last valid tick where the engine supplies them. Configuration, compiled MJCF, source asset and backend fingerprints must agree with the preflight. Disagreement is `INVALID_INFRA`.

| Axis | Evidence |
| --- | --- |
| Infrastructure | Engine failure, exception or provenance disagreement, interruption, or valid termination. A failed prefix is retained with a prefix-only quality scope. |
| Human behavior | Geometric safety, motion guard count, progress and per-person goal times. Guard activations remain visible as interventions. A human goal can remain incomplete at robot termination. |
| Robot task | Observed goal, solver collision, timeout and progress. An episode may satisfy the engine goal condition and still fail benchmark safety. |
| Continuous quality | Timestamped clearance, TTC, PSC, speed, acceleration, jerk, path, SPL and available encounter statistics. Missing evidence remains null. |

Geometry overlap and solver contact have separate channels. Human–wall and human–human contacts marked unobservable by MuJoCo remain null even if geometric clearance is present. Unknown solver contact categories are retained and prevent the safety pass. Card labels are evaluated from committed GT and surveyed input metadata. An unobservable or ambiguous label remains null. Infrastructure-valid failures contribute to raw rates where the underlying measure exists. Label-conditioned and paired reports use separately identified denominators.

Retries append attempts. Only infrastructure-invalid or interrupted histories can receive a retry. A timeout or valid behavioral failure is final for reuse. Aggregation preserves every attempt and counts each slot once. Never ingest the diagnostic smoke into research comparisons. [Metrics](METRICS_AND_THRESHOLDS.md)

## Dataset release classes (D18-QA, 2026-12-06)

The World Model dataset applies three classes per family. [Rules](../../src/narrow_nav/dataset/release_qa.py) · [Config](../../configs/dataset/d18_splits_qa_v1.yaml)

| Class | Members | Effect |
| --- | --- | --- |
| Exclude | `INVALID_INFRA` or interruption, schema/provenance mismatch, human penetration, unclassified solver contact, non-finite state, teleport, invalid onboard sensor, a human held back by the motion guard for 250 or more substeps (D13-PROD) | The family leaves the release. It may be retried; a deterministic simulator defect repeats from the same seed, so the slot is filled from the over-collected reserve of the same stratum. |
| Keep | Every valid mission outcome: success, delayed success, collision, timeout, incomplete | Never filtered. The model must see failures. |
| Keep and flag | A human held back by the motion guard for 25–249 substeps (`guard_blocked_minor`); no per-human guard evidence (`guard_not_evaluated`) | Kept; the flag is a label, never a filter. |
| Flag only | Human final displacement between the advance and stop branches `> 0.25 m` | A label, never a filter. NC families carry `noncooperative_by_design` instead of a "no interaction" value. |

Each stratum is over-collected to `⌈quota / (1 − r)⌉` families, with `r` the infrastructure rejection rate measured at the pilot. The teleport threshold is not decided yet, so that check reports `not_evaluated_threshold_pending`. The motion-guard rule (D13-PROD, decided 2026-12-06) counts, per human and per episode, the 2 ms substeps in which `PoseDependentMotionGuard` held that human back (`SimulationStepResult.human_motion_blocked_substeps_by_actor` summed per human) and takes the maximum over humans, never a group total: below 25 normal, 25–249 kept with `guard_blocked_minor`, 250 or more excluded and refilled from the reserve. The thresholds are never raised. At the pilot, a stratum with more than 20 % of its families excluded by the guard gets a root-cause task (`guard_root_cause_strata`); if it cannot be fixed, the cell is excluded by version with a stated limitation ([D13 report](../reports/dataset/D13_ARTICULATED_READINESS_REPORT.md)).
