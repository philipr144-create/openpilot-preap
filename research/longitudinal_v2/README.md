# NAP Longitudinal V2 — research plan, not a deployable controller

## Provenance and scope
Remote backup branch `backup/pre-longitudinal-v2-remote-20261212` was created in both repositories.
OpenPilot main: `9f4a8c206bee3cfe94b6f4accb788b7add0b0f8e`.
OpenDBC main: `063d01e8bc5005f9898632435f332c6b71fcf8f7`.
Both are November 7 checkpoints. The installed December working tree and pinned submodule were not accessible over SSH, so the backup is remote-only. Do not merge or deploy this research branch.

## Audit findings
- `selfdrive/controls/lib/longitudinal_planner.py`: near-target ordinary negative MPC requests can acquire SPEED_CEILING priority, even without a separate binding curve or lead constraint.
- `selfdrive/controls/lib/acceleration_handoff.py`: non-ORDINARY negative requests bypass the ordinary comfort deceleration slew; mandatory braking priority must remain intact. The isolated classification issue is a hypothesis for the reported surging, not proof of the installed regression.
- `selfdrive/controls/lib/longcontrol.py`: filtered acceleration, overshoot damping, integral capture/unwind and feedback-trim rise limits are downstream of the planner.
- `selfdrive/controls/controlsd.py`: capture uses CarState cruise speed; effective planner target and validity of the capture gate require verification.
- `opendbc/car/tesla/preap/carcontroller.py`: routes acceleration to VirtualDAS, with periodic NAP actuator diagnostics.
- `opendbc/car/tesla/preap/virtual_das.py`: acceleration slew, motor-domain grade compensation, motor slew, feedforward conversion, pedal bounds and pedal slew are distinct from the planner. Their delays and saturation must be observed, not removed.
- The last-drive historical evidence showed no-lead cruise hunting and downstream requests larger than the planner target; the actual physical pedal trajectory was not available in the inspected samples.

## Design and acceptance gates
One persistent reference acceleration trajectory across ordinary source changes; distinguish comfort capture from independently validated mandatory constraints. Keep net acceleration and motor-load compensation in separate domains; a zero net acceleration reference is not necessarily zero motor torque. No reduction of braking priority, driver override, Panda checks, actuator limits or fault handling. Do not retain acceleration authority after disengagement or invalid inputs.

Before changing production code:
1. Capture and verify installed HEAD, dirty tracked and reviewed untracked source, and exact OpenDBC submodule SHA. Preserve code only; exclude secrets, telemetry, runtime configuration and generated artifacts.
2. Locate the last known good version and compare changes in the planner, handoff, feedback, grade, lead tracking, pedal translation and calibration.
3. Collect time-aligned existing rlog/qlog signals and NAP long/actuator diagnostic records. Track driver and effective speed target, planner aTarget, MPC and selected source, handoff reason, P/I/feedforward, acceleration request, limited acceleration, grade term, motor acceleration, pedal DI, slew flags, measured acceleration/speed, and input freshness. Measure lag and saturation from this chain before tuning.
4. Replay cruise capture, grade crest, lead acquisition/loss, map/curve transitions, stops, override/re-engagement, invalid inputs and communication faults. Compare jerk percentiles, speed error, tracking delay, gap error and safety invariants against the actual known-good and current builds.
5. Require full existing regression suite, independent review and controlled validation before any production integration. Public-road use is not part of this experiment.

## Synthetic comparison
Run `node research/longitudinal_v2/offline_comparison.js`.
24 artificial cruise scenarios: four plant lags, three disturbance levels, two noise levels. Both variants receive the same imperfect grade estimate. Baseline is a proportional cruise approximation with the relevant priority condition, not the actual MPC or full vehicle stack. V2 adds a delay-aware capture approximation and continuous comfort handoff. No CAN, motor, pedal or vehicle interface.

| Metric | Baseline | Candidate |
|---|---:|---:|
| Worst peak command jerk (m/s^3) | 12.240 | 1.000 |
| Mean absolute speed error (mph) | 0.445 | 0.429 |
| Mean absolute command jerk (m/s^3) | 0.0923 | 0.1616 |

Tracking worsened in six of 24 scenarios. Artificial mandatory braking and binding-limit assertions passed for both variants, but these are not safety validation. Do not treat peak jerk reduction alone as success.
