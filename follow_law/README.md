# Follow law

An own lead-following law for StarPilot (base `4a553da9`, openpilot 0.11.2), tuned on a
Toyota Sienna 2021+ hybrid. Goal: natural stop-and-go following that rolls with traffic,
keeps about one car length in slow traffic, brakes linearly toward a stopped queue without
brake checks, and accelerates with the flow.

## Files

| File | What it does |
|---|---|
| `selfdrive/controls/lib/follow_law.py` | The law: Enhanced IDM with constant-acceleration heuristic, a safety bound that assumes the lead keeps braking, stop guidance, own lead-acceleration estimate, per-mode parameter sets. No openpilot imports. |
| `selfdrive/controls/lib/longitudinal_planner.py` | Hook `_follow_law_step` / `_follow_law_early`: feeds the law radar and camera leads and blends its target into the plan. |
| `selfdrive/controls/lib/longcontrol_vehicle_tunes.py` | Sienna output shaping: lets the law's target through and adds an opt-in light standstill hold. |
| `follow_law/follow_law.json` | The parameter set the car uses (copy to `/data/follow_law.json`). |

## Switches on the device

| Path | Effect |
|---|---|
| `/data/follow_law_on` | The law runs only while this file exists. |
| `/data/follow_law.json` | Overrides `DEFAULTS` in `follow_law.py`; re-read within 1 s, unknown keys ignored. |
| `/data/follow_law_hold` | Light standstill hold behind a lead, e.g. `-0.8`. |

Personalities: 0 aggressive uses the base set, 1 standard applies `mode_std`, 2 relaxed applies `mode_rel`.

## History

Each commit on this branch is a version that was installed on the car, dated at install time.
Every version passed a replay gate on recorded drives before install (minimum gap and TTC
in a 241-episode library, a hard-brake table, and a stop-and-go wave test).
