# DeepSight: GPS-free navigation for inspecting offshore wind jackets

A simulation study of a BlueROV2 Heavy inspecting a four-legged offshore wind jacket without satellite positioning. The vehicle navigates on a Doppler velocity log (DVL), an inertial unit and a depth sensor, and runs stereo ORB-SLAM3 on its cameras. The jacket is almost four-fold symmetric, so ORB-SLAM3 sometimes matches one face to another and turns its whole position estimate by 90° or 180°. This repository holds the simulator setup, the navigation code, the experiments and the paper that measure that failure, what it costs and what stops it.

## Main results

In simulation, on one inspection lap:

- Dead reckoning (DVL, inertial unit, depth) stayed within 0.65 m of the truth.
- ORB-SLAM3 closed a loop to the wrong face in 9 of 20 complete missions.
- Fusing SLAM through our bridge left the estimate up to 4.7 m wrong.
- A check of each match against the heading sensor flagged all 5 wrong-face matches and none of 27 correct ones in 24 missions.
- Fusing SLAM did not beat dead reckoning, even with a drifting gyroscope. The bridge aligns SLAM to dead reckoning, so it inherits dead reckoning's drift.

The full write-up is [`docs/paper/Revised manuscript (LaTeX version).md`](<docs/paper/Revised manuscript (LaTeX version).md>), with all figures. The LaTeX source is [`docs/paper/main.tex`](docs/paper/main.tex).

## What a wrong face does to the reconstruction

![The jacket rebuilt from sonar under four position sources](eval/figures/recon_3d.png)

The jacket rebuilt from the vehicle's multibeam sonar in one mission, coloured by each point's distance to the CAD model. The sonar returns are the same in all four panels; only the position used to place them changes.

| Position used | Reconstruction error (RMS) |
|---|---|
| (a) true position | 7 cm |
| (b) dead reckoning | 9 cm |
| (c) SLAM fused, through our earlier bridge | 1.8 m |
| (d) SLAM trusted alone | 4.5 m |

## Layout

| Path | What it holds |
|---|---|
| `src/stonefish_bluerov2/` | Scenarios (`.scn`), launch files, filter configs (`ekf.yaml`, `ekf_dr.yaml`) and the vehicle's Python nodes: mission controller, SLAM bridge (`slam_pose_bridge.py`), DVL error model (`dvl_bridge.py`), depth bridge |
| `src/stonefish_ros2/`, `src/robot_localization/` | Simulator wrapper and the EKF, as used here |
| `slam_params/` | ORB-SLAM3 camera and run settings |
| `eval/` | Analysis and figure scripts (`fig_*.py`), replays of recorded missions (`replay_bridge.py`, `g3_replay.py`), closure classification |
| `eval/figures/` | Every figure in the paper, as `.pdf` and `.png` |
| `docs/paper/` | The paper: `main.tex`, `refs.bib`, the readable Markdown copy and `tex2md.py`, which regenerates it |
| `docs/experiments/` | Pre-registrations of every experiment (`PREREG_*.md`) and the flight list (`flights_manifest.csv`) |
| `run_stereo_slam.sh`, `record_run.sh` | Start ORB-SLAM3 in Docker; record a mission |

The recorded missions (`bags/`, several GB) are not in the repository.

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- Stonefish 1.3 and `stonefish_ros2` 1.3 (the versions must match)
- Docker, for ORB-SLAM3 (image `orb-slam3-humble:bluerov2`, built from [ORB-SLAM3-ROS2-Docker](https://github.com/suchetanrs/ORB-SLAM3-ROS2-Docker))
- Python 3 with NumPy, SciPy and Matplotlib, for the analysis

ArduSub SITL is not used, even though the ArduPilot source is in `src/`.

## The heading check (modified ORB-SLAM3)

The heading check changes ORB-SLAM3 itself, so it ships as two patches in `slam_params/`, each against a fixed commit of [ORB-SLAM3-ROS2-Docker](https://github.com/suchetanrs/ORB-SLAM3-ROS2-Docker):

| Patch | Applies to | What it changes |
|---|---|---|
| `orbslam3_heading_check.patch` | its `ORB_SLAM3` submodule at commit `2e3a130` | the check itself (`HeadingPrior.h`, `HeadingPrior.cc`) and where loop closing, tracking and relocalisation call it |
| `orbslam3_ros2_wrapper_heading.patch` | the repository at commit `ca6054b` | feeding the vehicle's heading into SLAM, and the Docker files that build the image |

From a fresh clone of ORB-SLAM3-ROS2-Docker, with `DEEPSIGHT` set to this repository's path:

```bash
git checkout ca6054b && git submodule update --init
```

```bash
git apply "$DEEPSIGHT/slam_params/orbslam3_ros2_wrapper_heading.patch"
```

```bash
git -C ORB_SLAM3 apply "$DEEPSIGHT/slam_params/orbslam3_heading_check.patch"
```

Then build the Docker image as that repository describes.

## Running a mission

Build once from the workspace root:

```bash
colcon build --event-handlers console_direct+
```

```bash
source install/setup.bash
```

Then, each in its own terminal:

```bash
ros2 launch stonefish_bluerov2 bluerov2_sim.py scenario:=bluerov2_turbine dvl_error:=a50 dvl_seed:=0 slam:=true dr_reference:=true
```

```bash
bash run_stereo_slam.sh
```

```bash
python3 src/stonefish_bluerov2/scripts/bluerov2_autonomous_controller.py
```

```bash
bash record_run.sh <group> <seed>
```

- `dvl_error:=a50` turns on the DVL's datasheet scale and misalignment errors; without it the DVL has white noise only.
- `dvl_seed` picks which simulated DVL unit is flown.
- `slam:=true` feeds ORB-SLAM3 into the navigation filter. It is off by default: in the recorded missions the fused estimate was no better than dead reckoning. The command above reproduces the SLAM missions.
- `dr_reference:=true` runs the dead-reckoning filter that the SLAM bridge aligns to.
- `record_run.sh` refuses to start if the running system does not match the group and seed named.

## Reproducing the figures

Each figure has its own script in `eval/`, for example:

```bash
python3 eval/fig_nav.py
```

The 3D figures (`eval/fig_recon.py`) need the system Python, `/usr/bin/python3`, because the virtual environment's Matplotlib cannot load its 3D module. Most scripts read the recorded missions, so they need `bags/`.

## Status

The paper's experiments are finished. Open work is on making SLAM useful around a symmetric structure: localising against the jacket's CAD model with one hypothesis per face, and a mission closer to real inspection work (visiting named nodes at close range).
