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

### Standing hold (branch `stand-hold`, 2026-12-20, not on the car until merged)

First drive with B (routes c0-c5): StarPilot's Enhanced Stop (`ForceStops`) took the no-lead stops, held 2 s (its limit for a
stop it did not classify as a sign), let go, and the Chill cruise plan pulled away on red. B could not catch it: it only started
while moving, and a radar "lead" (cross traffic reads as a standing car 10-25 m ahead) ended it. Three JSON keys fix that:
- `nl_stand 1`: B may begin at standstill (no lead, model not saying go), so it takes over when Enhanced Stop lets go;
  only when no lead was present for `nl_stand_free` (2 s) before the car came to rest (first in line, not a queue);
- `nl_hold_lead 2`: standing for a light, a lead that appears ends the hold only if it is nearer than `nl_hold_d` (10 m) and
  faster than `nl_hold_v` (1 m/s), i.e. a queue lead pulling away; cross traffic does not;
- `nl_sign_t 8`: a camera STOP sign (confidence >= `nl_sign_conf` 0.8) seen in the last 8 s makes the hold wait for the gas
  pedal, because at a sign the model says go while cross traffic is still passing.
Defaults are off (0), so the code is identical to the installed one without these keys. Tested on 37 real no-lead standstills
of the 7.1 drives, labelled from video (28 lights, 3 signs, 6 other), with the real planner code on the logged model, radar
and sign-reader messages: 27 of 28 lights held until the model's go (12 of 13 releases checked green on video, 0-1.4 s before
the driver moved) or until the driver went; today's code holds none of them once Enhanced Stop lets go. 241-episode gate:
commands identical in all three modes; 166 real queue launches: 2 changed (+0.2 s, +0.45 s). See `dash/sp71/estop` on the
laptop and RESULTS Addendum 47.

`follow_law/follow_law.json` is what the car runs (`/data/follow_law.json`). `follow_law_h10.json` and `follow_law_gs4.json`
are the Experimental launch-assist settings driven on 2026-12-18; that planner variant is in the history (commit before this one).

## Workflow

The car tracks this branch. Every change is committed here first and the device pulls it (Software > check for update,
or git over ssh). After editing files run `python3 openpilot/common/prebuilt_manifest.py .` and commit `prebuilt.json`
with the change, otherwise the device's updater refuses the revision. New StarPilot releases are merged into this branch,
re-gated in replay, then pulled by the device.

