# SITL experiment scripts

SIMULATION ONLY. `run_moving.py` arms the *simulated* vehicle and therefore
refuses to run without `--sim-auto-arm`. It is an operator-side script and is
not part of any ROS package or launch file.

| Script | Run through | Purpose |
|---|---|---|
| `run_moving.py` | `./uavcup sim-moving-experiments --sim-auto-arm` | headless moving-UGV landing trials |
| `report_moving.py` | `./uavcup sim-moving-report [--clips]` | tables, figures, offline dropout replay |

Full guide (Vietnamese): `docs/GAZEBO_MOVING_UGV_LANDING.md`.
