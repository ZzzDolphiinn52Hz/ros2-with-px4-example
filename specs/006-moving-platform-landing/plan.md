# Plan

| Part | Path |
|---|---|
| Estimator (pure Python) | `src/px4_uavcup_control/px4_uavcup_control/landing/target_estimator.py` |
| Frames, command law, state machines | `.../landing/follow.py` |
| ROS node | `.../landing/aruco_follow_node.py`, `config/follow.yaml` |
| Force disarm gate | `src/px4_uavcup_px4_bridge/.../cmd_vel_to_px4.py` |
| UGV, world, driver, launch | `src/px4_uavcup_simulation/` (`aruco_moving_platform`, `aruco_moving_landing.sdf`, `platform_driver.py`, `sim_aruco_moving.launch.py`) |
| Operator commands | `uavcup` (`sim-moving-*`, `sim-follow-*`, `sim-ugv-*`) |
| Experiments and report | `tools/sitl_experiments/` |
| Run guide | `docs/GAZEBO_MOVING_UGV_LANDING.md` |

Decisions:

- A separate follower node keeps the tested static landing machine untouched.
- Vehicle history is keyed on the simulation clock at message arrival, so it is
  comparable with camera capture stamps. A hardware profile would need a proper
  timestamp synchronisation and is not part of this feature.
- The turn model runs beside the CV filter and is used only while the target
  moves, because a stationary target has no course.
- The dropout comparison replays the same recorded detections through all three
  filters, so the models are compared on identical input.

Verification: package pytest, kinematic closed-loop test, headless Gazebo
checks, then the SITL batch.
