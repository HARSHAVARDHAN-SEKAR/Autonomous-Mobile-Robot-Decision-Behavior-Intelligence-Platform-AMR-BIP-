# AMR-BIP v1.0.0 — First Validated Simulation Prototype

**Release scope:** AMR-BIP is a ROS 2 Humble / Gazebo Classic 11 simulation-first research and portfolio prototype. Version `v1.0.0` is a **documented simulation milestone, not a production or physical-robot release**.

## Implemented

- Three selectable executive architectures: **Behavior Tree**, **Finite State Machine**, and **Utility-based arbitration**.
- Shared mission progress and robot skills for patrol, location inspection and simulated pickup/drop-off navigation.
- Custom `GoToPose` ROS 2 action server, occupancy-grid **A*** global planner, path smoothing, lookahead-based heading control, 2D LiDAR blockage checks and bounded replanning. The heading controller is not the classical Pure Pursuit curvature-law implementation.
- Simulated battery drain, automatic dock navigation, charging logic, emergency-stop preemption and fault-injection infrastructure.
- Eight ROS 2 packages, Docker setup and core / ROS build CI jobs.

## Measured validation — 18 October 2026

| Executive | Scenario | Missions completed | Missions failed | Recorded duration |
|---|---|---:|---:|---:|
| Behavior Tree | baseline | **3/3** | **0** | **278.1 s** |
| Finite State Machine | baseline | **3/3** | **0** | **279.6 s** |

These separate controlled simulation runs used a benchmark start gate, a world reset and an initial simulated battery level of 100%. The final status traces show `DONE`, all three configured mission identifiers in the completed array and no failed missions.

**Raw evidence:** [BT baseline data and report](results/bt_full_mission/) · [FSM baseline data and report](results/fsm_baseline/).

**Separate recovery observation:** An earlier Behavior Tree trace captured low-battery interruption, docking, charging and resumption of the interrupted mission step. That earlier trace ends **before** final delivery. The [Gazebo demonstration video](docs/media/amr_bip_gazebo_demo.mp4) comes from another low-battery patrol-recovery run, not either completed benchmark.

**Tests:** The repo records 22 passing core tests; the last checked `main` CI run passed the `core-tests` and `ros-build` jobs on 18 October 2026.

## Navigation and benchmark improvements included

- Final-yaw alignment respects cancellation and emergency-stop conditions; a yaw timeout does not silently report goal success.
- Virtual obstacle changes trigger map-revision-based replanning.
- Controlled benchmark start gating, world / battery / obstacle / emergency reset and per-fault telemetry.
- ROS 2 package dependency metadata and automated build / test checks.

## Explicit limitations

- **Simulation only:** no physical mobile robot, certified safety system or real battery measurement has been validated.
- **Utility executive is implemented**, but no published end-to-end Utility mission baseline or three-engine repeated comparative experiment exists.
- **Battery-drop, blocked-path, emergency and combined-fault scenarios** need repeated end-to-end benchmark evidence before performance or reliability claims.
- Inspection is location-and-wait; delivery is simulated navigation-and-wait, not physical manipulation.
- A* uses a predefined 2D grid: no validated online SLAM or unknown-environment mapping.
- There is **one published successful baseline run per validated executive**. The 1.5-second time difference does not establish an architectural advantage.
- Full clean-clone reproduction and physical-system safety validation remain future work.

## Reproduction

Follow [README.md](README.md) and [RUN_GUIDE.md](RUN_GUIDE.md). The earlier [battery-recovery methodology](results/2026-10-18_bt_gazebo/REPORT.md) and [roadmap](ROADMAP.md) are also preserved. Later results should be added separately, without rewriting raw experiment evidence.

## Licensing

MIT license for this repository's own source. Third-party dependencies and simulator assets are subject to their own terms.
