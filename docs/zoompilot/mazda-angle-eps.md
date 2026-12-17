# Mazda angle EPS: the openpilot side

## V6 simulation

**V6.4 is for an isolated simulator only. Never connect this build to a vehicle.** The normal
Panda/CAN harness gives the device no way to tell them apart. V6.4 has no release approval
or measured vehicle delay. The controller retains the existing delay settings.

Use the `develop` branch of [yummydirtx/zoompilot](https://github.com/yummydirtx/zoompilot/tree/develop)
with its pinned `opendbc_repo` submodule. The normal device build compiles Panda with V6.4 support.
No `SIMULATION` setting is needed. On the mici UI, **Developer → EPS firmware** shows
**V6.4 simulator only**. Installing this branch does not write the EPS automatically.

The bundled test patch was generated from `eps-cfw` commit
`0f9b8e380c6d000646cf94525f16ab2d15cbf23d` using calibration format 13 and `cal_target_r9b`.
It contains changed bytes, metadata and hashes. The stock backup and complete firmware stay local.

| Target | Build | CAL_ID | Telemetry layout |
| --- | --- | --- | --- |
| V6.4 device and host | `0x19` | `0x0DB3` | 5 |
| V6.2 update source | `0x17` | `0xA730` | 5 |
| V6.1 fix update source | `0x16` | `0xAB6A` | 5 |
| Original V6.1 update source | `0x15` | `0xAB6A` | 5 |
| V6 update source | `0x14` | `0x205E` | 5 |
| V5.1 update source | `0x13` | `0xFA90` | 5 |
| Existing V4 compatibility | `0x11` | `0x13B7` | 4 |

The receiver and Panda accept build `0x19` on layout 5 and retain the V4 bridge on layout 4.
V5, V5.1, V6, both V6.1 builds and V6.2 cannot enter angle control. **Steer by angle** defaults to on and preserves any saved setting.

### V6.4 limits

| Speed in km/h | ≤10 | 20 | 30 | 40 | 50 | 60 | 80 | 100 | ≥120 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Angle ceiling in EPS output units | 2832 | 2832 | 2654 | 1517 | 948 | 948 | 948 | 948 | 948 |

Build `0x15` could trigger an LKAS fault when valid low-speed output exceeded the monitor’s
stock speed limit. Builds `0x16`, `0x17` and `0x19` use the same speed selector for active angle output and
the monitor. The monitor still checks excess output, but cannot independently detect an
incorrect ceiling from that selector. Torque mode and standby keep the stock limit.

The EPS interpolates in half-km/h increments and rounds down. The 10-bit LKAS_EFFECTIVE signal
runs from −2048 to +2044 counts in steps of four. Dividing the smaller magnitude by the
scale and rounding down gives 2832 internal units. At this ceiling the stock encoder
reports ±2040 counts. Slew remains 6620 Q10 output units per 4 ms tick.
The stock torque request map and Panda steering-angle limits are unchanged.

With fresh V6.4 feedback in active angle steering, ZoomPilot uses the reported EPS speed
to estimate the table ceiling for the torque bar. The log fields
`carStateSP.zoompilot.angleEps.torqueLimit` (carOutput scale) and `torqueSlewQ10`
are zero outside that state. The bar then uses its existing speed schedule.

### Angle planning under sustained saturation

On the simulator with build `0x19`, controlsd uses the speed-dependent ceiling to
limit further increases in the model's requested steering angle. This acts on lateral
requests even with longitudinal control off. The model path, cruise targets, hardware
limits and scripted test maneuvers are unchanged.

The extra angle lead applies through 20 km/h and tapers to the V6.2 allowance at 28 km/h.
For a stationary wheel under sustained saturation the estimate is 41.3° at 10 km/h and
40.5° at 20 km/h. These are limits on further lead over the measured angle. The sender
still enforces the speed-dependent limits, 470° absolute cap and 250°/s rate cap.

In 288 fixed-speed reference maneuvers on three column models, the high-gain model exceeded
the study's 3 m/s² benchmark from 30 through 35 km/h and at 60 km/h. It peaked at 3.082 m/s²
at 32 km/h in the low-speed sweep. It also showed tracking faults at 5 and 10 km/h and
exceeded the 5 m/s³ half-second jerk benchmark at 55 and 60 km/h. Neither nominal model
crossed either benchmark. These tests use scripted steering inputs and do not evaluate
closed-loop path tracking by ZoomPilot.

The planner requires sustained AT_LIMIT, valid matching feedback, and LKAS effective
output within one telemetry interval of the speed-dependent ceiling. It checks the
direction of the wheel, requested angle and delivered effort. A driver press,
handover, stale feedback or steering fault clears the adjustment. Requests to unwind
or reverse direction pass through. Normal lane-change smoothing, jerk, acceleration
and angle limits still run downstream.

The [planner](../../openpilot/sunnypilot/selfdrive/controls/lib/angle_plan.py) uses the
build `0x19` proportional gains and integral limit from `cal_target_r9b`
and the ceiling from opendbc. It estimates the angle error that would use up the
proportional part of the EPS loop at rest, with a reserve for an opposing integrator.
Feed-forward, reference shaping, stall compensation and rack load can all change the
response. This estimate bounds additional lead over the measured wheel. It cannot
predict the angle the simulator will reach. If the target already exceeds the estimate,
the planner can hold it while the model requests more steering. When saturation eases,
the target can grow again by up to the sender's rate limit per frame.

For validation, log `carStateSP.zoompilot.angleEps.speedRaw` (half km/h, 65535 when
unavailable) and `carControlSP.zoompilot.anglePlanLimited` alongside the model path,
measured angle, EPS reference and actual lateral error. A smaller request-to-wheel
gap on a fixed replay alone cannot demonstrate improved path tracking.

### On the simulator

Keep the simulator's original verified KSD5 stock backup and journal under the same VIN.
Restart the comma after updating ZoomPilot so that all processes load the matching receiver.
Open **Developer → EPS firmware**. From a completed V6.2 install, the preview should read
**V6.2 to V6.4 (test)**. There is no V6.3 patch or intermediate step.
Choose **update to V6.4** on the isolated simulator. The page recognizes
the installed build from its IDENT frame or the completed journal when the EPS is silent.
The flasher verifies all nine CRCs before erasing. The calibration ID alone cannot identify the build.

Install and update require the pinned build `0x19` patch.
A missing or altered patch blocks those actions. The confirmation slider reads **V6.4 bench only**.
The voltage, identity, rest, erase and readback checks still apply. The firmware page shows
**V6.4 (test only)** after recognition. All test versions stay out of `releases.json`.

A stock install or restore changes four blocks, including the monitor block. An update from
V6.2, either V6.1 build, V6 or V5.1 changes three. Finish only resumes an install or update that already targeted this
build `0x19` image. An interrupted older install cannot switch targets.

### Verify from the ZoomPilot root

Use the pinned opendbc checkout and the project's Python test environment.

```sh
git submodule update --init opendbc_repo
export PYTHONPATH="$PWD/opendbc_repo:$PWD"
python -m pytest -q openpilot/sunnypilot/system/eps_flash/tests/test_eps_v6.py
SIMULATION=1 python -m pytest -q openpilot/sunnypilot/system/eps_flash/tests/test_eps_v6.py
python -m pytest -q opendbc_repo/opendbc/car/mazda/tests/test_mazda_angle*.py \
  opendbc_repo/opendbc/safety/tests/test_mazda_angle.py
```

The first two commands that run pytest use a captured IDENT frame. Set `EPS_STOCK_IMAGE` to
your KSD5 stock backup to exercise install, updates from V5.1, V6, both V6.1 builds and V6.2, and restore in memory. The expected
build `0x19` SHA-256 is `788e731dc56a1b59122d8b88b6a55da27113c662f63e7a8b8d7910e3d19965e3`.

To check live output from the compiled code, also set `EPS_SPEC_DIR` to the V6.4 checkout's
`spec30` directory and `SH2A_EMU` to the `sh2a_emu` directory from
[sh2a-eps-emu at ead92b4](https://github.com/zoompilot/sh2a-eps-emu/tree/ead92b40f6608632ed494ff21fa73af6e35a50b0).
Rerun the first two pytest commands. The test feeds the emulated hook's telemetry into
the Mazda receiver and checks that both configurations recognize V6.4 and agree with the compiled limits.
It needs no vehicle or CAN adapter.

## Upstream angle controller

The car side (detection, the 0x243 angle frame, the telemetry interlock, the reference check, the
panda rules) lives in opendbc: `opendbc/car/mazda/angle.py` and `docs/mazda-eps-angle-m1.md` there.
This page covers what openpilot itself does for a Mazda whose CarParams say
`steerControlType = angle` (flag `MazdaFlags.ANGLE_EPS`).

## Lateral controller

controlsd picks `LatControlAngle` from `steerControlType`, as for every angle car. The Mazda
interface still fills a torque `lateralTuning` for this car, and the fork's tune resolver
(`ControlsLateralZP.initialize_lateral_control`) used to key on that union: it built a torque
controller (v0 with Enforce Torque Control off, which `_cleanup_unsupported_params` forces on a
non-torque car) and handed it back in place of `LatControlAngle`. controlsd's publish then raised
on the first frame (a `LateralTorqueState` written into `angleState`), so controlsd crashed on the
car. The resolver and the speed-bin dispatch now key on `steerControlType`; an angle or curvature
car keeps the controller controlsd chose. `test_angle_lateral_selection.py`.

Untouched, and why:

- `torqued` / `torqued_ext`: Mazda is not in upstream's `ALLOWED_CARS`, and the cleanup removes
  Enforce Torque Control on a non-torque car, so `useParams` stays off and nothing reads the
  learner's output. From opendbc spec 2.4 the angle EPS has no torque `lateralTuning` either.
- `lagd`: brand-agnostic. It correlates desired lateral accel (desiredCurvature v^2) with the
  yaw rate's (yaw rate v) above 50 mph, skips latActive off, steeringPressed and
  `lateralControlState.<which>.saturated` (angleState here), and starts from
  `steerActuatorDelay + 0.2` (0.35 s with opendbc's 0.15). Nothing in it assumes torque. One
  carry-over: `retrieve_initial_lag` keys the stored estimate on `carFingerprint` only, so a car
  that drove on the torque EPS starts from that estimate after the flash (the owner's torque
  median, 0.355 s, is close to the angle prior).
- NNLC, torque tune v0/v1/v2, the steer-limit classifier, the settings UI: already gated on
  `steerControlType == torque`.
- The steer-to-zero torque seed (`mazda_torque_seed.py`) now skips the angle EPS, so the same car
  back on a stock EPS is still seeded on its first drive.

## Saturation

The Mazda angle path compares the plan with the measured steering angle. A gap over
2.5 degrees or a restricted curvature request counts toward the saturation timer
while speed exceeds 5 m/s and the driver is not steering. The V6.4 planner passes
its own limiting flag into this check. The existing stand-by reset still applies.

The turn warning also requires an active controller, an undershooting turn, and no
recent steering press. Its comparison still uses the original model curvature.
See `test_angle_saturation.py`, `test_angle_standby_saturation.py` and `test_angle_plan.py`.

## Events

The fork's swap of `steerTempUnavailable` for `steerTempUnavailableSilent` (`car_specific.py`,
`steer_fault_silent`) is keyed on the steering type, not on `STEER_TO_ZERO_EPS` (which the angle
EPS also carries):

- torque EPS: as before, silent on `STEER_TO_ZERO_EPS`, upstream's alert otherwise;
- angle EPS: silent only while `angleEps.faultSelfClearing` is true, that is while the car side's
  `CarState.angle_fault_self_clearing` says the fault rests on a call gap or a state fault alone,
  for under 5 s of not-ready. Every other angle fault can last indefinitely and gets upstream's
  `steerTempUnavailable` (soft disable, no entry), also where upstream itself would have gone
  silent (a fault that rose at a standstill or within 1.5 s of a press, which upstream then keeps
  silent for as long as it lasts: the reference check from a stop).

The silent banner is a small "Steering Assist Temporarily Unavailable" with one chime, a WARNING
(shown only while engaged), no soft disable and no no-entry. controlsd drops latActive on either.

| cause (`angle.Cause`) | car side | what the driver sees |
|---|---|---|
| noTelemetry, epsFault, angleInvalid, speedInvalid, speedUnknown, speedMismatch, build (no IDENT yet) | steerFaultTemporary after 1 s at 12 mph or more, outside the stock gate | `steerTempUnavailable` |
| refPending | the same after 5 s | `steerTempUnavailable` |
| refCheck | steerFaultTemporary at once, any speed | `steerTempUnavailable`; after 5 s `angleEpsRestartRequired` "Steering Unavailable / Restart the car to steer again" |
| buildOld | steerFaultPermanent | `steerUnavailable` (disable, no entry) with `angleEpsBuildOld` over its text: "EPS Firmware Older Than openpilot / Flash the matching EPS build" |
| buildNew | steerFaultPermanent | the same, `angleEpsBuildNew`: "openpilot Older Than EPS Firmware / Update openpilot" |
| calUnknown | steerFaultPermanent | the same, `angleEpsCalUnknown`: "Unknown EPS Calibration / Flash a supported EPS calibration" |
| calInvalid | steerFaultPermanent (the EPS refuses its own calibration block, never clears) | the same, `angleEpsCalInvalid`: "EPS Rejected Its Calibration / Reflash the EPS calibration" |
| protocol | steerFaultPermanent (a call-gap frame with a counter or ARMED set) | the same, `angleEpsProtocol`: "EPS Firmware Not Recognized / Flash the matching EPS build" |
| tracking | none (STANDBY, 1 s block, retries about every 3.5 s) | `angleEpsTracking` "Take Control / Steering Is Not Following", held 5 s from each trip, so a stuck output is one alert and one chime |
| pandaRefused, notRunning, targetClamp | none (retries) | three within 10 s: `angleEpsNotSteering` "Take Control / EPS Is Not Accepting Steering", held until 10 s pass without one |
| stateFault | steerFaultTemporary only if it outlasts 1 s | `angleEpsStateFault` "EPS Reset Its Steering / Steering resumes on its own", once per occurrence; a fault from it is the silent banner for its first 5 s, then `steerTempUnavailable` |
| callGap | as stateFault | logged only; a fault from a storm of them is the silent banner for its first 5 s, then `steerTempUnavailable` |
| any, below 12 mph or in the stock gate (a stop, the engage wait after it: 3 s stock, shorter with the angle calibration's seed; a driver override) | no fault | nothing |

The fork's events key on the sender's or the feedback's causes, none of which the stock gate
produces: `TestStopAndGo` runs opendbc's stop-and-go (the real interface, the stand-in EPS with
the stock gate, controlsd's latActive gating) through card's fill, CarEvents and
CarSpecificEventsSP, and checks that no event of any kind is raised from the first DRIVE on, with
the stock 3 s wait and with the seeded 125- and 25-tick waits. `TestSilentBanner` runs the same
harness with a silent EPS, a latched reference offset and a call-gap storm.

## Logging

`carStateSP.zoompilot.angleEps`, written by card (`card_ext.fill_angle_eps`) from the Mazda
carstate's and carcontroller's attributes, as `lkasArming` is:

| field | meaning |
|---|---|
| `cause` | why the controller is not sending DRIVE while lateral is active (`CI.CC.angle_sender.cause`); none while steering or inactive, otherwise the reason the last DRIVE ended until DRIVE resumes |
| `feedbackCause` | why DRIVE would not be available on the feedback's side alone, whatever latActive is |
| `epsReason` | the EPS's raw REASON from its latest 0x6B2 |
| `authorityLimited` | AUTH_CLIP held for about 0.5 s |
| `faultSelfClearing` | the angle path's steerFaultTemporary rests on a self-clearing cause alone (`CarState.angle_fault_self_clearing`) |
| `seeds` | the EPS's engage-seed count, page TBAR's SEEDS low byte (`AngleFeedback.seeds`); 0 until the first TBAR page. Each change is also a `mazdaAngleEpsSeed` carlog line, forwarded to cloudlog by card |

Causes map by name, so a cause opendbc adds before the schema names it is logged as `other`, and
the raw `epsReason` carries any new EPS reason code from spec 2.4 on as it is.

## To do

- The opendbc pin points at the angle branch's commit, which is not on zoompilot/opendbc yet: push
  opendbc first.
- No process replay route and no car-model test route exists with the angle EPS.
