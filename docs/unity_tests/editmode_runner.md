# Unity EditMode runner

`tools/unity_tests/run_editmode.py` runs the Unity EditMode tests one or more
times, stops a run that takes too long and classifies every run with
`tools/unity_tests/summarize_unity_results.py`. It starts the editor the same
way as `tools/sim_common/run_f3a_tests.sh <humble|jazzy> unity-edit`; use that
script for a single plain run. The runner only adds repeats, a filter, a timeout
and the per-run record. It always passes `-testPlatform EditMode`; PlayMode
tests cannot be started with it. The editor is not run on hosted CI.

```bash
python3 tools/unity_tests/run_editmode.py --repeat 3 --timeout 900 --filter VirtualPicoServerTests
```

| Option | Meaning |
| --- | --- |
| `--repeat N` | Number of runs, greater than 0 (default 1). |
| `--timeout SEC` | Per-run limit in seconds, greater than 0 (default 1800). The editor's process group is killed and the run is classified `timeout`. |
| `--filter NAME` | Passed to `-testFilter` as one argument. Values that are empty or start with `-` are rejected. |
| `--out-dir DIR` | Default `eval/unity_editmode`. Each invocation writes a `run-<UTC time>/` directory. |

The editor path comes from `$UNITY` (default: the 6000.0.85f1 Hub install used
by `run_f3a_tests.sh`). Invalid options exit with a non-zero status before the
editor starts. The runner exits 0 only if every run is `tests_passed`.

Each run directory holds `results_N.xml`, `unity_N.log`, `summary_N.json` and one
`meta.json` (times, options, exit codes, timeout flag, category and the editor
command line). Exit codes and timeouts are handed to the summarizer unchanged, so
the categories are the summarizer's own.

Absolute paths: `meta.json` and `summary_N.json` store the repository and output
directory as `<repo>` and `<out>`, the editor by file name only, and results
files by name. Test names and failure messages are copied from the XML as they
are, and `unity_N.log` is the raw editor log, so check both before sharing them.
