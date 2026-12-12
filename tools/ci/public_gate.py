#!/usr/bin/env python3
"""Scan public material without printing matched values."""
import argparse
import hashlib
import os
import re
import subprocess
import sys
from pathlib import Path

RULES = {
    "network": r"(?<![\d.])(?:10\.\d{1,3}|192\.168|172\.(?:1[6-9]|2\d|3[01])|100\.(?:6[4-9]|[7-9]\d|1[01]\d|12[0-7]))\.\d{1,3}\.\d{1,3}(?!\d)",
    "private-ipv6": r"\bf[cd][a-f\d]{2}:(?:[a-f\d]{0,4}:){1,6}[a-f\d]{0,4}\b",
    "home": r"(?:(?<!\w)/(?:home|Users)/|[a-z]:[\\/]+Users[\\/]+)[\w.-]+",
    "email": r"[\w.+%-]{1,64}@(?:[\w-]+\.)+[a-z]{2,}\b",
    "key": r"-----BEGIN [A-Z0-9 ]*PRIVATE KEY-----|(?:AKIA|ASIA)[A-Z0-9]{16}",
    "token": r"(?:gh[pousr]_|github_pat_|glpat-|xox[baprs]-|sk-|AIza)[\w-]{16,}|\bbearer\s+[\w.~-]{8,}",
    "credential": r"""(?:password|passwd|secret|token|api[_-]?key|access[_-]?key|private[_-]?key)["']?\s*[:=]\s*(?!str\))["']?[^\s'";,<>]{4,}|://[^/\s:]+:[^/\s@]+@""",
}
ASSETS = set("stl fbx obj blend gltf glb dae hdr exr jpg jpeg png gif webp svg psd mp4 mov wav mp3 zip gz tar 7z unitypackage dll exe so bin pt onnx pth pdf ttf otf".split())
LIMIT = 5 * 1024**2


def patterns(path, optional):
    rules = [(k, re.compile(v, re.I)) for k, v in RULES.items()]
    try:
        lines = path.read_text().splitlines()
    except FileNotFoundError:
        if not optional:
            sys.exit("Missing local denylist. Configure PUBLIC_DENYLIST or use --allow-missing-denylist for generic tests only.")
        return rules
    for line in lines:
        line = line.strip()
        if line and not line.startswith("#"):
            expr = line[3:] if line.startswith("re:") else re.escape(line)
            rules.append(("denylist", re.compile(expr, re.I)))
    return rules


def matches(line, rules):
    for category, pattern in rules:
        if category == "email" and "@" not in line:
            continue
        for hit in pattern.finditer(line):
            if category == "email" and line.startswith("git@" + "github.com:", hit.start()):
                continue
            if category == "email" and hit.group().lower().endswith(("@example.com", "@example.org", "@example.net")):
                continue
            yield category
            break


def scan(name, data, rules, exceptions=(), oid="", body=False):
    issues = list(matches(name, rules))
    label = "<filename>" if issues else ascii(name)
    findings = [(0, k) for k in issues]
    if not body:
        if len(data) > LIMIT:
            findings.append((0, "size"))
        if Path(name).suffix.lower()[1:] in ASSETS or b"git-lfs.github.com/spec/" in data[:100]:
            findings.append((0, "asset"))
    try:
        if b"\0" in data:
            raise ValueError
        lines = data.decode("utf-8").splitlines()
    except ValueError:
        findings.append((0, "asset"))
    else:
        for n, line in enumerate(lines, 1):
            findings.extend((n, k) for k in matches(line, rules))
    failed = False
    for n, category in sorted(set(findings)):
        if (name, category, oid) not in exceptions:
            print(f"{label}:{n}: {category}")
            failed = True
    return failed


def git(*args):
    return subprocess.check_output(["git", *args], stderr=subprocess.DEVNULL)


def commits(args):
    if args.mode == "range":
        if not re.fullmatch(r"[^.].*?\.\.[^.].*", args.target):
            sys.exit("Specify BASE..TIP")
        yield from git("rev-list", "--end-of-options", args.target).splitlines()
    else:
        for line in sys.stdin:
            _, tip, _, base = line.split()
            if not tip.strip("0"):
                continue
            exclude = ["^" + base] if base.strip("0") else ["--not", "--remotes=" + args.target]
            yield from git("rev-list", tip, *exclude).splitlines()


def files(args):
    if args.mode == "tree":
        for item in git("ls-files", "-z").split(b"\0")[:-1]:
            path = Path(os.fsdecode(item))
            data = os.readlink(item) if path.is_symlink() else path.read_bytes()
            oid = hashlib.sha1(f"blob {len(data)}\0".encode() + data).hexdigest()
            yield str(path), oid, data
        return
    if args.mode == "staged":
        diffs = [git("diff", "--cached", "--raw", "--no-abbrev", "--no-renames", "-z", "--diff-filter=AMT")]
    else:
        revisions = set(commits(args))
        for commit in revisions:
            yield "commit-message", "", git("show", "-s", "--format=%B", commit)
        diffs = (git("diff-tree", "--root", "-m", "-r", "--no-commit-id", "--no-renames",
                     "--diff-filter=AMT", "-z", commit) for commit in revisions)
    seen = set()
    for diff in diffs:
        records = iter(diff.split(b"\0")[:-1])
        for header, name in zip(records, records):
            oid = header.split()[3].decode()
            if (name, oid) not in seen:
                seen.add((name, oid))
                yield os.fsdecode(name), oid, git("cat-file", "blob", oid)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["tree", "text", "staged", "range", "push"])
    parser.add_argument("target", nargs="?", default="")
    parser.add_argument("--allow-missing-denylist", action="store_true")
    args = parser.parse_args()
    path = Path(os.getenv("PUBLIC_DENYLIST", "~/.config/robots-unity-sim/public-denylist.txt"))
    rules = patterns(path.expanduser(), args.allow_missing_denylist)
    if args.mode != "text":
        os.chdir(os.fsdecode(git("rev-parse", "--show-toplevel").rstrip(b"\n")))
    if args.mode == "push" and not args.target:
        parser.error("push requires a remote name")
    if args.mode == "text":
        return scan("body", Path(args.target).read_bytes(), rules, body=True)
    exceptions = set()
    for row in Path(__file__).with_name("public_allowlist.tsv").read_text().splitlines():
        name, category, oid, reason = row.split("\t")
        if category in ("asset", "size") and reason.strip():
            exceptions.add((name, category, oid))
    failed = False
    for name, oid, data in files(args):
        failed |= scan(name, data, rules, exceptions, oid)
    return failed


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError, re.error, subprocess.CalledProcessError):
        sys.exit("Scan incomplete. Check inputs, denylist syntax and local Git history.")
