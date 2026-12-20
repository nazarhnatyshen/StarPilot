# Follow law on StarPilot 7.1

Port of the own lead-following law (final17m, road-tested on StarPilot `4a553da9`) to StarPilot 7.1 `stable`
(base `017a80f`). The law file itself is unchanged except for one new parameter, `track_t`.

## Files

| File | What it does |
|---|---|
| `openpilot/selfdrive/controls/lib/follow_law.py` | The law (Enhanced IDM, safety bound, stop guidance, per-mode sets). No openpilot imports. |
| `openpilot/selfdrive/controls/lib/longitudinal_planner.py` | Hook `_follow_law_step`: feeds the law the radar/camera leads and replaces the stock lead reaction. Early light braking, camera speed-collapse rule and cruise slack as on 4a553da9. |
| `openpilot/starpilot/longitudinal/toyota_output_policy.py` | Sienna output shaping: a positive target from the law is not low-passed or capped. |
| `openpilot/starpilot/longitudinal/follow_law_output.py` | Flag check and the opt-in light standstill hold. |
| `openpilot/selfdrive/controls/lib/longcontrol.py` | Applies the light hold while stopping. |
| `follow_law/follow_law.json` | Parameters to copy to `/data/follow_law.json`. |

## Switches on the device

| Path | Effect |
|---|---|
| `/data/follow_law_on` | The law runs only while this file exists. |
| `/data/follow_law.json` | Overrides `DEFAULTS`; re-read within 1 s, unknown keys ignored. `gap_offset` (m) is read by the hook. |
| `/data/follow_law_hold` | Light standstill hold behind a lead, e.g. `-0.8`. |

## Differences to 4a553da9 that the port handles

- 7.x has no lead confirmation flag (4a553da9's `trackingLead`). `track_t 0.5` emulates it: a lead seen for less than
  0.5 s gets only the early light braking.
- 7.x does not carry over the 0.2 m "increased stopped distance" the law was calibrated with: `gap_offset 0.2`.
- The turn acceleration table of 4a553da9 is kept for the law (7.x allows only 1.7 m/s2 below 20 m/s).
- Settings: 7.x rejects the whole personality profile when `AggressiveJerkDanger` / `StandardJerkDanger` exceed 200
  (4a553da9 stored 250 but clamped it to 200), so set them to 200.

## Verification (laptop replay, real logged messages)

- 42 windows of 11 Dec 2026 drives, against final17m on 4a553da9: command difference median 0.000, p90 0.035, p99 0.28 m/s2;
  minimum gap unchanged (median 0.00 m).
- 241-episode library, gate min gap / worst TTC (bars 2.84 m / 1.91 s): aggressive 2.91 / 2.04, standard 2.96 / 2.06,
  relaxed 2.98 / 2.07 (final17m on 4a553da9: 2.92 / 2.07, 2.95 / 2.09, 2.99 / 2.08; stock 7.1 with the same settings: 2.34 / 1.86).

## No-lead stops (add-on B, on the car since 2026-12-20)

With `nl_stop 4` in the JSON the planner hook also stops for a red light or stop sign when there is no lead: while the
model's plan is short (end of plan < v x 7.7 s) and its action brakes, the command is 1.3 x the model action (floor -3.0,
below 25 m/s); standing, it holds until the model says go. A radar lead ends it at once and the law takes over. It is
skipped in Experimental mode. Without `nl_stop` the code is identical to the plain port. Lead following is unchanged
(241-episode gate identical in all three modes). Offline figures on 19 real stops: half of the speed drop 0.4 s later
than the driver, 8 of 19 more than 1 s late, peak -1.7 m/s2. The driver must stay ready to brake at every light.

`follow_law/follow_law.json` is what the car runs (`/data/follow_law.json`). `follow_law_h10.json` and `follow_law_gs4.json`
are the Experimental launch-assist settings driven on 2026-12-18; that planner variant is in the history (commit before this one).

## Workflow

The car tracks this branch. Every change is committed here first and the device pulls it (Software > check for update,
or git over ssh). After editing files run `python3 openpilot/common/prebuilt_manifest.py .` and commit `prebuilt.json`
with the change, otherwise the device's updater refuses the revision. New StarPilot releases are merged into this branch,
re-gated in replay, then pulled by the device.

