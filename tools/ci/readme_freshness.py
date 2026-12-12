#!/usr/bin/env python3
"""Check both README files against repository structure and PR scope."""
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from fnmatch import fnmatchcase
from pathlib import Path

from check_markdown_links import check_links

ROOT = Path(__file__).resolve().parents[2]
CONFIG = json.loads(Path(__file__).with_suffix(".json").read_text())


def inventory(root, config):
    packages = {ET.parse(p).findtext("name") for p in (root / config["packages"]).rglob("package.xml")}
    profiles = {p.relative_to(root).as_posix() for p in (root / config["profiles"]).rglob("*")
                if p.suffix in (".yaml", ".yml")}
    robots = {p.name for p in (root / config["robots"]).iterdir() if p.is_dir()}
    local = {p.parent.relative_to(root).as_posix()
             for p in (root / config["unity_packages"]).glob("*/package.json")}
    return packages, profiles, robots, local


def sections(text, config, language):
    result = []
    for i, chunk in enumerate(text.split("```")):
        if i % 2:
            continue
        for title in re.findall(r"^##\s+(.+)$", chunk, re.M):
            keys = [key for key, patterns in config["sections"].items()
                    if re.search(patterns[language], title, re.I)]
            result.append(keys[0] if len(keys) == 1 else "?" + title)
    return result


def references(root, text, config, packages):
    roots = "|".join(map(re.escape, config["path_roots"]))
    paths = set(re.findall(rf"(?<![\w/])(?:{roots})/[\w./-]*", text, re.ASCII))
    paths.update(re.findall(r"`((?:\.\.?/)?[\w.-]+/[\w./-]*)`", text, re.ASCII))
    paths.update(re.findall(r"(?:python3?|bash|sh|source)\s+([\w./-]+\.(?:py|sh))\b", text))
    paths.update(re.findall(r"(?<![\w./])\./([\w./-]+)", text))
    paths.update(re.findall(r"`([\w.-]+\.(?:py|sh))`", text))
    for package, launch in re.findall(r"ros2 launch (\w+) ([\w.-]+)", text):
        paths.add(f"{config['packages']}/{package}/launch/{launch}")
    paths.update(re.findall(r"docker compose -f (\S+)", text))
    for path in paths:
        path = path.rstrip(".")
        if path == "linux/arm64":
            continue
        base = root / "unity" if path.startswith("Assets/") else root
        if not (base / path).resolve().is_relative_to(root) or not (base / path).exists():
            yield f"missing path {path}"
    for path, test in re.findall(r"--deselect\s+(\S+?)::(\w+)", text):
        file = root / path
        if (not file.resolve().is_relative_to(root) or not file.is_file()
                or not re.search(rf"^def {re.escape(test)}\(", file.read_text(), re.M)):
            yield f"missing test {path}::{test}"
    names = set(re.findall(r"ros2 (?:run|launch) (\w+)", text))
    for group in re.findall(r"for pkg in ([^;]+);", text):
        names.update(group.split())
    # Inventory rows are comma-separated lists of inline package names.
    for row in re.findall(r"^- (`\w+`(?:, `\w+`)*)$", text, re.M):
        names.update(re.findall(r"`(\w+)`", row))
    for name in sorted(names - packages):
        yield f"unknown package {name}"
    for service in re.findall(r"docker compose .*? exec ([\w-]+)", text):
        compose = (root / "docker/compose.yaml").read_text()
        if not re.search(rf"^  {re.escape(service)}:", compose, re.M):
            yield f"unknown Compose service {service}"
    if "ros-env" in text and not (root / "docker/common/ros-env").is_file():
        yield "missing ros-env"
    version = (root / "unity/ProjectSettings/ProjectVersion.txt").read_text().split()[1]
    if set(re.findall(r"\b\d+\.\d+\.\d+f\d+\b", text)) != {version}:
        yield f"expected Unity {version}"


def check(root=ROOT, config=CONFIG):
    docs = [root / name for name in config["documents"]]
    _, errors = check_links(root, docs)
    packages, profiles, robots, local = inventory(root, config)
    for lang, doc in enumerate(docs):
        text = doc.read_text()
        name = doc.relative_to(root)
        actual = sections(text, config, lang)
        if actual != list(config["sections"]):
            errors.append(f"{name}: unexpected section order or mapping {actual}")
        tokens = set(re.findall(r"`([\w./-]+)`", text))
        for item in sorted((packages | profiles) - tokens):
            errors.append(f"{name}: undocumented {item}")
        for item in sorted(robots | local):
            if not re.search(rf"(?<!\w){re.escape(item)}(?!\w)", text, re.ASCII):
                errors.append(f"{name}: undocumented {item}")
        errors.extend(f"{name}: {error}" for error in references(root, text, config, packages))
    return errors


def needs_update(paths, exempt=False, config=CONFIG):
    return (not exempt and not set(paths).intersection(config["documents"])
            and any(fnmatchcase(path, glob) for path in paths for glob in config["relevant"]))


if __name__ == "__main__":
    errors = check()
    if os.getenv("GITHUB_EVENT_NAME") == "pull_request":
        diff = subprocess.check_output(["git", "diff", "--no-renames", "--name-only", "-z",
                                        os.environ["PR_BASE"] + "..." + os.environ["PR_HEAD"], "--"], cwd=ROOT)
        if needs_update(os.fsdecode(diff).split("\0"), os.getenv("README_EXEMPT") == "true"):
            errors.append("Update a README or request the readme-not-needed label.")
    for error in errors:
        print("README check:", error)
    sys.exit(bool(errors))
