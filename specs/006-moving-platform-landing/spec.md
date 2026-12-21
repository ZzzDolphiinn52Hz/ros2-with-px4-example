# Feature: Land on a moving UGV in SITL

## Why

The airframe was destroyed before the remaining flight experiments could be
run. The experimental work is extended in simulation: the landing target is a
UGV moving at 0.5-1.5 m/s (straight or cornering) and a Kalman filter estimates
its velocity and predicts its position while the camera loses the marker.

## Scope

- ID 0 returns to 250 mm, the size used by the 5/5 static SITL landings.
- A UGV model with a 1.2 x 1.0 m deck carrying the two-marker target.
- A target estimator: constant-velocity (CV) KF, coordinated-turn (CTRV) EKF,
  and a `none` baseline.
- A follower and a descend-commit-touchdown sequence for a moving deck.
- A SITL experiment batch over speed, path and filter, with report outputs.

**Not in scope:** the Raspberry Pi, real flight, and any hardware profile. The
static landing state machine of feature 005 is unchanged.

## Behaviour

1. The follower starts disabled. `~/enable`, `~/start_following` and
   `~/start_landing` are separate calls. The follower never arms and never
   requests a PX4 mode.
2. It publishes body-FLU `cmd_vel` only; the existing adapter stays the single
   PX4 command path and also starts disabled.
3. Markers ID 0 and ID 1 are both converted to one landing point (ID 1 centre)
   in PX4 local NED, using vehicle position and attitude at capture time.
4. Horizontal command = predicted target velocity + PID on relative position.
5. Without a new detection it follows the prediction for a bounded time, then
   climbs and keeps following the prediction for 3 s before giving up.
6. Landing descends only while aligned, commits from 0.6 m with a small error
   and relative speed, keeps the target velocity on contact and then disarms.
   It does not use the XY latch or PX4 Land, which hold a fixed position.
7. The UGV moves only after `/platform_driver/start`.
8. Gazebo ground truth is published for scoring only. The follower does not
   subscribe to it.

## SITL-only deviations (deliberate, not for hardware)

- **Force disarm.** On a moving deck PX4 may not report `landed`. The adapter
  gained `allow_force_disarm` (default `False`, absent from static config),
  set `True` only by `sim_aruco_moving.launch.py`.
- **Automatic operator.** `tools/sitl_experiments/run_moving.py` arms, takes
  off and requests Offboard for the *simulated* vehicle so the batch can run
  unattended. This departs from the repository rule against automatic
  arm/Offboard. It was requested by the owner for this experiment, lives
  outside every ROS package, and refuses to run without `--sim-auto-arm`.
- **Tuning.** The batch sets `MPC_XY_VEL_P_ACC=3.0`; the launch raises the
  adapter speed, acceleration and yaw limits.

## Acceptance

- Unit tests cover estimator, frame conversion, command law, state changes and
  the landing sequence, including a kinematic closed loop.
- SITL trials at 0.5, 1.0 and 1.5 m/s, straight and cornering, with each of the
  three filters, scored against ground truth. Failures are reported, not
  discarded.
