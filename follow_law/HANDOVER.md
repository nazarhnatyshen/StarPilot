# Handover: follow law on StarPilot (paused 2026-12-30)

The car went back to stock StarPilot (`StarPilotHQ/StarPilot`, branch `stable`) on 2026-12-30. Nothing here is on the car any more.
This branch, `follow-law-7x`, is the last version that ran on it: StarPilot 7.1.2 (base `017a80f14`, 2026-12-15) plus our changes, code at `ff4439f`.
Car: Toyota Sienna 4th gen hybrid (SecOC), comma four, openpilot longitudinal.

## Why it was paused
- Upstream commit `1ffdbc22e` (2026-12-16) removed Chill and Conditional Experimental. Experimental (end-to-end) is always on; only Safe Mode turns it off.
- The law only works when Experimental is off, so each update needs a port.
- "System Lagging": on some boots every process is about 35% slower and `card` fills a core (normally 71-74%). Seen in 4 of the last 19 drives.
  Root cause unknown. Upstream merged many `card`/FLM load reductions between 12-16 and 12-21; the two we backported gave no visible gain.

## What we built
| Part | Where |
|---|---|
| Follow law: replaces the stock reaction to a lead (gap, launch, soft stop) | `openpilot/selfdrive/controls/lib/follow_law.py` |
| Planner hook `_follow_law_step`, its gates and the hand-back to the stock plan | `openpilot/selfdrive/controls/lib/longitudinal_planner.py` |
| Add-on B `_nolead_stop`: braking and standing hold for a light or sign with no usable lead | same file, `_nl_*` |
| Settings as last used | `follow_law/follow_law.json` (on the device: `/data/follow_law.json`, re-read within 1 s) |
| Switch | file `/data/follow_law_on` exists = on |

Enhanced Stop (`ForceStops`) alone lets an unclassified stop go after 2 s or when radar sees cross traffic. B holds until the model's go.
Main keys of B: `nl_stop 4, nl_on 0.3, nl_k 1.3, nl_stand 1, nl_hold_lead 2, nl_sign_t 8, nl_rel_m 10, nl_forced 1, nl_go_px 40, nl_go_a 0.15, nl_go_t 0.1`.

## State of the last version
- Offline: 241 closed-loop hard-brake episodes in 3 modes, 70 recorded stops, 435 min of recorded drives: no regression found.
- Road (2026-12-29, two evening drives, 21 min of comma driving): all 10 stops held; both first-in-line reds stopped and released on green by itself.

## Known faults, not fixed
1. Behind a lead, the law can still accelerate while the model already brakes for a light (68 km/h, lead at 20 m, the driver had to brake).
   Idea: no positive command while the model action is below -0.3 and its plan ends in a stop.
2. B drops its braking when the tail of a queue first appears on radar: command -1.4, then +0.2, then -3.0.
   Idea: keep B on as a minimum while the model still brakes.
3. After green the model's go can come up to 2 s late.

## How to continue
1. Branch from this one and merge current upstream `stable`. A trial merge on 2026-12-30 (upstream `60106ec62`) had 3 conflicts:
   `longitudinal_planner.py`, `opendbc_repo/opendbc/can/parser.py` (take upstream's) and `prebuilt.json` (regenerate).
2. Keep Experimental off while the law is on: in `selfdrived.py`, `refresh_saved_driving_mode` sets `requested_experimental_mode`.
   The planner still had the non-Experimental path (`mode='acc'`) at that commit.
3. Fix faults 1 and 2, then run the same offline checks.
4. After any change: `python openpilot/common/prebuilt_manifest.py .` and commit `prebuilt.json`, or the device rejects the update.
5. To put it back on a car: point `origin` on the device to this fork, target branch `follow-law-7x`, automatic downloads off
   (otherwise an upstream-style update could replace it), copy the JSON, create `/data/follow_law_on`.

## Offline tools (not in this repo, on the owner's laptop)
`~/Projects/frogpilot/dash/sp71`: `estop/` (stop replays, gate and library checks, tests), `ana/` (drive analysis), `fork_deploy.sh`.
Full history: `~/Projects/frogpilot/dash/analysis/sim-2026-11-08/follow-law-2026-11-14/RESULTS.txt`, addenda 1-50.
Drive logs and video are private and must not be committed.
