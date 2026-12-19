# Unity Tests CI

`.github/workflows/unity-tests.yml` runs the Unity tests on a Mac
self-hosted runner (labels `self-hosted`, `macOS`, `ARM64`, `mac-unity`).
The Unity editor has no Linux ARM64 build, so these jobs cannot run on the
hosted runners or on Linux self-hosted runners. The runner is a single
runner: the two jobs queue and run one at a time.

| Job | What it runs |
| --- | --- |
| `unity-editmode-tests` | [run_editmode.py](editmode_runner.md) over the whole EditMode suite |
| `unity-playmode-ros-tests` | [run_ros_playmode.py](ros_playmode_runner.md) for LiveConnection, DriveDiagnostics, LoopDelay and Trace |

The workflow runs on pull requests that touch `unity/**`,
`tools/unity_tests/**` or the workflow itself, and manually through
`workflow_dispatch`. The 30 second hold test is not part of either job
(the PlayMode runner cannot select it).

## Runner host requirements

- Unity editor 6000.0.85f1 installed in the default Hub location.
- Docker Desktop installed. The PlayMode job starts it if it is not
  running.
- The ROS image `robots-unity-sim/ros-humble:f1` built on the host from
  `docker/ros-humble` (the runner never pulls it):

  ```bash
  docker build -t robots-unity-sim/ros-humble:f1 -f docker/ros-humble/Dockerfile docker
  ```

- A checkout of the `balance_bot_control` package and its sim parameter
  file on the host. They are not part of this repository. Their paths are
  passed to the workflow through the runner `.env` file (in the runner
  directory, next to `.runner`):

  ```text
  BALANCE_BOT_CONTROL_SRC=<path to the balance_bot_control package>
  BALANCE_BOT_PARAMS=<path to balance_controller.yaml>
  ```
