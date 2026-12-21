# Tasks

Evidence for every checked item is in [verification.md](verification.md).

## Phase 0
- [x] Return ID 0 to 250 mm (revert of `1ee47a04`); asset and config tests.
- [x] Spec directory and branch `feature/moving-platform-landing`.

## Phase 1
- [x] Deck model and world with straight, corner and loop paths.
- [x] Manual-start platform driver and ground-truth topics.

## Phase 2
- [x] CV KF, CTRV EKF, `none` baseline, gating and bounded coasting; unit tests.

## Phase 3
- [x] Follower node, disabled by default; command law and state tests.
- [x] Moving SITL launch and `uavcup` commands.
- [x] SITL following at 0.5, 1.0, 1.5 m/s, scored against ground truth.

## Phase 4 and 5
- [x] Descend and touch down on the moving deck.
- [x] Experiment matrix (105 trials) and report figures.

## Open
- [ ] Manual QGroundControl walk-through of the run guide: NOT RUN.
- [ ] Raspberry Pi sync and any hardware use: NOT RUN (not in scope).
