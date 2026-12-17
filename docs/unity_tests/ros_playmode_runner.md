# ROS + Unity PlayMode runner

`tools/unity_tests/run_ros_playmode.py` runs the InvertedPendulum PlayMode tests
that talk to a real ROS-TCP endpoint (`LiveConnection`, `DriveDiagnostics`,
`LoopDelay`, `Trace`) in one command. It starts a private container, builds the
`balance_bot_control` package in it, restarts the controller before each test,
runs the test in the Unity editor and classifies the result with
`tools/unity_tests/summarize_unity_results.py`. Needs docker, a licensed editor
and an image that has ROS 2 Humble, `colcon` and the ROS-TCP-Endpoint; it is not
run on hosted CI (only its stubbed tests are).

```bash
python3 tools/unity_tests/run_ros_playmode.py \
  --control-src <path to balance_bot_control> --params <balance_controller.yaml> [TEST ...]
```

| Option | Meaning |
| --- | --- |
| `TEST` | Any of the four names above (or `InvertedPendulum<Name>Tests`). Anything else, including the hold test, is rejected before anything starts. |
| `--control-src DIR` | The `balance_bot_control` package, mounted read-only. It is not part of this repository. |
| `--params YAML` | Controller parameters; copied into the output directory. |
| `--image` | Default `robots-unity-sim/ros-humble:f1`. It is never pulled; it must already exist. |
| `--timeout SEC` | Per test (default 900, a placeholder value). |
| `--out-dir DIR` | Default `eval/ros_playmode`; each invocation writes `run-<UTC>/` with `<Test>.xml/.log`, `summary_<Test>.json`, `meta.json`, `colcon-build.log`. |

The tests connect to `127.0.0.1:10002`, so that host port is fixed. The run is
refused (exit 2) if the editor, the paths or the image are missing, port 10002 is
in use, `unity/Temp/UnityLockfile` exists or the container name is taken. Exit 0
only if every test is `tests_passed` with no skipped case; 1 for any other
category; 3 if the container or the build fails. Only the container it created is
removed. Test output and logs can contain absolute paths; check before sharing.
