# Stopping Stack Documentation

Documentation home for the longitudinal stopping stack on the 2022 Hyundai Santa Fe HEV
(classic CAN, MANDO_RADAR, openpilot-long, stock SCC ECU disabled).

## Current Runtime State
- `SERVICE_MODE = "LIVE"` and `SERVICE_APPROACH_LAW = "governor"` in `selfdrive/controls/lib/stopping_flags.py` (`StopContext` + `StoppingService` own the stop-intent wire).
- Parameter source of truth: `selfdrive/controls/lib/stopping_params.py` (`docs/stopping/parameters.md` is generated from it and pinned by `test_stopping_params.py`).
- Operational tooling commands live in `tools/stopping/README.md`.

## Key Documents

| Document | Contents |
|---|---|
| [rollout_plan.md](rollout_plan.md) | Living rollout plan, status table, per-drive report procedure, decision log |
| [architecture.md](architecture.md) | Signal flow, arbiter/trajectory/tracker design, longcontrol integration, kill switches |
| [parameters.md](parameters.md) | Generated parameter reference (verified by `test_stopping_params.py`) |
| [eval.md](eval.md) | Event store schema, frozen scoring config, statistics/power rules, similarity gate |
| [on_vehicle_protocols.md](on_vehicle_protocols.md) | Staged StopReq / SCC14 jerk protocols, first-drive checklist, revert discipline |
| [redesign_rationale.md](redesign_rationale.md) | June 2026 review verdict, redesign decisions, scheduled deletions |
| [stopping_service_v3_plan.md](stopping_service_v3_plan.md) | Authoritative StoppingService V3 design and migration deletion path |
| [universal_stop_program.md](universal_stop_program.md) | Universal stop governor program record |
| [worklog.md](worklog.md) | Live dated evidence log (default append target) |
| [archive/](archive/) | Append-only archived H1 worklog and plant-model fits |
