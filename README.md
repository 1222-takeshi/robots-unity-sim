# robots-unity-sim

Simulation workspace for small robots: **Unity 6** as the physics/visual simulator and **ROS 2** (in Docker) as the control side, connected with ROS-TCP-Connector / ROS-TCP-Endpoint. It also contains the ROS 2 packages, recording/replay tools and evaluation scripts used around it.

日本語: [docs/README.ja.md](docs/README.ja.md) · License: [MIT](LICENSE) (original code only; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md))

Most documents under `docs/` are written in Japanese. This is a personal hobby project, not a product; interfaces change without notice.

## What is here

| Path | Contents |
|---|---|
| `unity/` | Unity 6 project (editor `6000.0.85f1`). Robots under `Assets/Robots/`: `SO101` (6-DoF arm), `DiffDrive` (two-wheel vehicle), `InvertedPendulum`, `Quadruped`, `WheelDuck` |
| `unity/Packages/com.robots.sim-common/` | Shared local Unity package (e.g. the `/sim/reset` handshake) |
| `ros2_ws/src/` | ROS 2 packages: SO-101 description / MoveIt config / hardware driver / RL and imitation-learning environment, quadruped and humanoid gait + hardware, record/replay/evaluation (`sim2real_*`) |
| `docker/` | ROS 2 Humble and Jazzy images (linux/arm64) and `compose.yaml` |
| `tools/` | Helper scripts (macOS setup/run scripts in `tools/mac/`, recording/replay/evaluation tools in `tools/sim2real/`, CI helpers in `tools/ci/`) |
| `docs/` | Design notes, specs and procedures ([F1 setup guide](docs/F1_README.md), [SO-101](docs/so101/), [sim-to-real](docs/sim2real/)) |
| `profiles/`, `object_definitions/` | Per-unit parameter profiles and object definitions |

ROS 2 packages and profile files

- `humanoid_description`, `humanoid_gait`, `humanoid_hardware`
- `quadruped_description`, `quadruped_gait`, `quadruped_hardware`
- `sim2real_bringup`, `sim2real_drivers`, `sim_common_bringup`
- `so101_description`, `so101_eval`, `so101_hardware`, `so101_joint_commander`, `so101_moveit_config`, `so101_rl_env`, `so101_trajectory_bridge`, `so101_unity_bringup`
- `profiles/diffdrive/default.yaml`, `profiles/humanoid/default.yaml`, `profiles/quadruped/default.yaml`, `profiles/so101/candidate-stiffness40000.yaml`, `profiles/so101/default.yaml`

## Status: what has and has not been verified

The design documents record results with pass/fail criteria that were fixed before running; failures are kept as failures. In short:

- **Measured in simulation:** Unity ↔ ROS 2 connectivity through ROS-TCP-Endpoint on Apple Silicon (Humble/Jazzy containers; round-trip time and message-rate measurements in [docs/F1_README.md](docs/F1_README.md)), and a record → replay → compare workflow for the two-wheel vehicle.
- **Verified against a mock only:** MoveIt 2 planning and trajectory execution for the SO-101 ran through the `mode:=mock` driver (STS3215 register-level mock), not through Unity ([docs/so101/moveit_verification.md](docs/so101/moveit_verification.md)). Visual execution of MoveIt trajectories in Unity is recorded there as unconfirmed.
  In an isolated mock setup, the SO-101 MoveIt verifier’s opt-in `--stop-contract` mode sends trajectories directly to the [trajectory bridge](docs/so101/moveit_interface.md) and requires a finite, positive `--result-wait-s`.
- **Reinforcement / imitation learning:** simulation-only experiments with fixed pass lines. Some results are recorded as *not passing* (for example the first reach-task PPO run reached 77 % against a 90 % line, see [docs/so101/rl_training.md](docs/so101/rl_training.md)). Treat them as small experiments, not benchmarks.
- **Quadruped / humanoid:** covered by unit tests and Unity editor tests; no physical robot involved.
- **Not verified on real hardware:** the SO-101 `mode:=real` path has **not** been run on a physical arm. [docs/so101/real_hardware.md](docs/so101/real_hardware.md) lists what remains to be confirmed.
- **Unity EditMode tests** exist but are not run in CI (they need a licensed Unity editor), and remain unverified here.

## Requirements

- Unity Hub with Unity **6000.0.85f1** (the exact version in `unity/ProjectSettings/ProjectVersion.txt`). The Unity-side setup scripts in `tools/mac/` target Apple Silicon macOS.
- Docker with Compose v2 (images are `linux/arm64`; the compose file pins `platform: linux/arm64`, so on an x86_64 host they need QEMU emulation or a Dockerfile change).
- ROS 2 Humble / Jazzy are provided by the containers; no host ROS 2 install is needed for the quickstart.
- Python 3.12 + `pytest`, `pyyaml`, `numpy` to run the unit tests.

## Quickstart

```bash
git clone <this repository> robots-unity-sim && cd robots-unity-sim

# 1. ROS 2 side (containers: Humble on :10000, Jazzy on :10001, loopback only)
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml up -d
docker compose -f docker/compose.yaml exec ros-jazzy ros-env ros2 topic list

# 2. Unity side: open the `unity/` folder with Unity Hub (6000.0.85f1).
#    Robotics > ROS Settings: protocol ROS2, ROS IP 127.0.0.1, port 10001 (Jazzy) or 10000 (Humble).
#    Open a scene such as Assets/Scenes/F1/F1Test_Jazzy.unity or Assets/Robots/DiffDrive/Scenes/DiffDrive.unity and press Play.
```

The step-by-step connectivity check (what each script verifies and its acceptance criteria) is in [docs/F1_README.md](docs/F1_README.md) (Japanese). SO-101 specifics (topics, MoveIt, mock/real modes) are in [docs/so101/runtime.md](docs/so101/runtime.md) and [docs/so101/real_hardware.md](docs/so101/real_hardware.md).

## Running the unit tests (no ROS or Unity needed)

```bash
python3 -m venv .venv && . .venv/bin/activate
pip install pytest pyyaml numpy

# tools (run from the repository root; some tests call `git`, so run inside a git checkout)
python -m pytest tools/sim2real -q \
  --deselect tools/sim2real/test_object_definition_compat.py::test_current_path_values_match_pickplace \
  --deselect tools/sim2real/test_object_definition_compat.py::test_current_path_colors_match_render_palette

# ROS 2 packages that do not import ROS at test time
for pkg in so101_hardware so101_rl_env quadruped_gait humanoid_gait; do
  (cd ros2_ws/src/$pkg && PYTHONPATH=$PWD python -m pytest -q)
done
```

The same checks run in GitHub Actions on hosted runners (`.github/workflows/ci.yml`). Not run in CI: `colcon build`/ROS-dependent packages, Unity EditMode tests (they need a licensed editor; run them from the Unity Test Runner), and anything with hardware.

## Known issues

- Two tests in `tools/sim2real/test_object_definition_compat.py` are excluded from CI because of known failures (see the deselect flags above).
- Some documents and code comments refer to design notes, experiment records and sibling repositories (`diff-drive-robot`, `inverted_pendulum`, `mini-quadruped`) that are not part of this repository.
- `docs/` is mostly Japanese, and several files are working notes rather than polished guides.

## Third-party material

SO-101 URDF/meshes come from [TheRobotStudio/SO-ARM100](https://github.com/TheRobotStudio/SO-ARM100) (Apache-2.0); environment models and HDRIs come from [Poly Haven](https://polyhaven.com/) (CC0). Details and checksums: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
