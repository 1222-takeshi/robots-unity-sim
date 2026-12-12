# README maintenance

Run `python3 tools/ci/readme_freshness.py` from the root and run
`python3 -m unittest discover -s tools/ci -p test_readme_freshness.py` for tests.

Keep both READMEs in sync. Use inline code for ROS 2 manifest names and
repository-relative profile paths. Mention each Unity robot directory and
local package path. Markdown links resolve relative to the document. Example
commands use repository-root paths, with Unity's Assets paths relative to
the Unity project. The checker recognizes common script paths, Compose
services, ROS package loops, launch files, pytest deselections and Unity
editor versions. It does not execute commands, validate external dependencies
or infer arbitrary shell expressions.

Edit `tools/ci/readme_freshness.json` to change inventory roots, ordered
level-two section patterns (English then Japanese), or PR path globs.
Patterns match heading fragments outside triple-backtick fences.
PR globs use Python fnmatch, where a star also matches slashes.

On pull requests, hosted CI compares the merge base with the PR head.
Changes matching a configured path require an edit to either README.
For internal changes with no documentation impact, explain why in the PR
and ask a maintainer to apply the `readme-not-needed` label. Label changes
rerun CI. The label only waives the changed-file rule. Both documents must
still pass all content checks.
