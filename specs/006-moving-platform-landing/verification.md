# Verification

All results are PX4/Gazebo SITL on the development machine, 2026-12-17. They
are not hardware or flight evidence.

## Automated checks

| Check | Result |
|---|---|
| `pytest src/px4_uavcup_control/test` | 99 passed |
| `pytest src/px4_uavcup_simulation/test` | 19 passed |
| `pytest src/px4_uavcup_px4_bridge/test` | 32 passed |
| `pytest src/px4_uavcup_perception/test` | 45 passed |
| `gz sdf -k` on the UGV model and moving world | Valid |
| `bash -n uavcup` | pass |
| `./uavcup unit-test`, `./uavcup doctor` | NOT RUN: need Docker, not installed |

## SITL batch

`./uavcup sim-moving-experiments --sim-auto-arm`: 7 scenarios x 3 filters x 5
trials = 105 trials, 0 script tracebacks. Success = the drone rests on the deck
and is disarmed. Report: [summary](../../docs/results/006_moving_platform/summary.md).

| Scenario | none | CV KF | CTRV EKF |
|---|---|---|---|
| static | 5/5 | 5/5 | 5/5 |
| straight 0.5 / 1.0 / 1.5 m/s | 0/5, 0/5, 0/5 | 5/5, 5/5, 5/5 | 5/5, 5/5, 5/5 |
| turning 0.5 / 1.0 / 1.5 m/s | 0/5, 0/5, 0/5 | 5/5, 2/5, 0/5 | 5/5, 5/5, 5/5 |
| total | 5/35 | 27/35 | 35/35 |

## Limits of this evidence

- Parameters were tuned on the same scenarios used for scoring, mostly with the
  CV and CTRV filters. Expect less outside them.
- Five trials per cell is a preliminary comparison, not a statistical result.
- "On the deck" is not "centred": one successful CTRV trial
  (`turn10_ctrv_03`) touched down 29.6 cm from the landing point.
- CV matches or beats CTRV on straight paths (touchdown offset and offline
  dropout prediction). CTRV is better only when the UGV turns.
- The dropout table is an offline replay of measurements from CTRV runs.
- The simulated camera has no blur, noise or lighting change, and the deck is
  flat with no vibration or ground effect from a moving vehicle.
- The SITL-only deviations in [spec.md](spec.md) apply (automatic operator,
  force disarm, `MPC_XY_VEL_P_ACC=3.0`).
- The manual QGroundControl flow in the run guide: NOT RUN.
