# Archive

Earlier stages of the simulation and experiments that were tried and not adopted, kept for
reference and comparison. Nothing here is maintained or used by the current code. Paths
inside these files refer to their original locations, so most of the code here no longer
runs as it is (its imports point at the old places).

What the current pipeline is, and why each of these was replaced: [docs/3_localization_and_slam.md](../docs/3_localization_and_slam.md).

## Localization and SLAM (archived December 2026)

| Folder | What it was | Why it was retired |
|---|---|---|
| `python_slam_ports/` | Our own Python ports of two published SLAM methods, and how they were flown: `msqto_sim/nanoslam/` (NanoSLAM, Niculescu et al. 2023: ICP + pose graph), `msqto_sim/sparse_gslam/` (sparse-gslam, Zhou et al. 2022: line landmarks + submaps, plus our right-angle prior), `msqto_sim/slam_estimate.py` (`fly.py --estimator graphslam`), `tools/slam_sim.py`, `tools/slam_truth_odom.py`, `tools/plot_slam.py`, and their tests. | The professor asked for ready-made packages instead of our own re-implementations. The **original** sparse-gslam (C++, unchanged, in Docker: `sparse_gslam_ros/`) replaced the port. The two small pieces still in use moved to `msqto_sim/frames.py` (ToF zones → points) and `msqto_sim/se2.py` (2-D pose maths). |
| `mola/` | MOLA LiDAR odometry (mp2p_icp, ROS 2 Jazzy, from apt) run offline on our recorded ToF frames: `frames_to_bag.py`, `run_offline.sh`, `mola_offline.py`. | Our scans are too sparse for generic ICP (~66 points within 1.5 m, often a single wall): 405 cm RMSE, jumps of up to 3 m, then a crash (`inverse_LLt`: matrix not positive-definite). |
| `somaslam/` | SoMaSLAM (Han et al., RA-L 2025, [ugrm/somaslam](https://github.com/ugrm/somaslam) at `0d609e7`): the sparse-gslam code base plus soft parallel / perpendicular constraints between line landmarks. Built as a second image with the same Dockerfile; `somaslam.yaml` was its config. | Not better than the original on our flights: 33.4 vs 30.8 cm on flight `20261204_230023`; in a 10-variant sweep of its Manhattan parameters on three flights, 50.1–52.2 cm mean against the original's 35.8 cm (88.6 vs 51.4 cm on the strong-drift flight). Its constraints only relate walls to each other, so they can't anchor the heading; the wall heading input to the map EKF does that instead. |
| `docs/` | Guides 3 (navigation roadmap, milestones M1–M4), 6 (NanoSLAM port), 7 (port comparison), 8 (graph SLAM explained, our port), 9 (curved world, scan odometry), 10 (the old end-to-end overview), and their images. | Describe the ports and the plan before the switch to packages. Replaced by guide 3, [localization and SLAM](../docs/3_localization_and_slam.md). Guide 9 still explains guide 4's optional scan odometry (`--scan-odom`) and the curved world. |
| `tools/stand_in_sim.py` | Simple physics standing in for Gazebo, to test Betaflight + `fly.py` on any Linux PC. | Not used since Gazebo runs on the lab machine; `tools/dry_run.py` covers offline tests. |

How SoMaSLAM was selected, for reference: `sparse_gslam_ros/slam_image.sh` had a second case,
`SLAM=somaslam` → repo `https://github.com/ugrm/somaslam.git`, commit `0d609e7`, image
`msqto/somaslam:0d609e7`, config `somaslam.yaml`, results in `logs/somaslam/`. Its sweep
variants (round 3 in `tools/gslam_sweep.py`) changed `max_past_landmark_ID` (3, 10),
`max_past_landmark_dist` (1.0), `landmark_min_length_threshold` (0.3, 1.0),
`min_pl_edge_count` (5), the two landmark-landmark information values (0.1, 10), and the
intel-lab set; `past3` and `past10` failed on two flights. Recover any of it from git
history (`git log -- simulation/sparse_gslam_ros/slam_image.sh`).

## Earlier stages

| Folder | What | Superseded by |
|---|---|---|
| `x3_baseline/` | Sep 2026: Gazebo's stock X3 quadcopter flown with Gazebo's MulticopterVelocityControl (`controllers/`, `controlled_flight.sdf`, `motor_test.sdf`) and its result logs. Git tag `x3-flight-baseline-v1`. | everything |
| `velocity_control_v1/` | Oct 2026: first msqto model, still stabilised by Gazebo's velocity controller (`mission.py`), with hover/rise/waypoints/wobble result logs and plots. | `models/build_model.py`, `fly.py` |
| `betaflight_bringup/debug_tools/` | tools used to find the Betaflight scheduler bug: isolation test, gdb scheduler inspection, fake Gazebo feed, RC/MSP diagnostic logger. | `betaflight/scheduler_fix.patch` |

`betaflight_bringup/original_package/` (the package exactly as first validated in Gazebo
on 26 Oct 2026) was deleted on 1 Nov 2026, after the reorganised code passed the same
flights in Gazebo. Recover it from git history:
`git show 4665ccf:simulation/archive/betaflight_bringup/original_package/tools/msqto_flight.py`.
