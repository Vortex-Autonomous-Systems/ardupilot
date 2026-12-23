#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: the common parts of the CI check tools (vortex_run_gtests.py,
vortex_static_analysis.py, vortex_mutation_check.py)."""

import os
import re
import subprocess

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# the tag Copter-4.7.3 of ArduPilot. The commit, not the tag: the fork
# repository does not always have the tag
UPSTREAM_BASE = "d9c5097c3d8333435712ffed86bca8ce00c4bb46"
FLEET_BRANCH = "vortex/fleet-4.7"
# a directory with GTests, for each package that adds one
GTEST_SOURCE = re.compile(r"^libraries/(?:[^/]+/)+tests/[^/]+\.cpp$")
SUPPRESSION_DIR = os.path.join(ROOT, "Tools", "scripts", "vortex_suppressions")


class CheckError(Exception):
    """The check cannot run, thus it proves nothing."""


def git(*args):
    """The output of a git command. An error stops the check."""
    result = subprocess.run(("git", "-C", ROOT) + args, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            encoding="utf-8", errors="replace")
    if result.returncode != 0:
        raise CheckError(f"git {' '.join(args)}: {result.stderr.strip()}")
    return result.stdout


def tracked_files():
    return git("ls-files").splitlines()


def gtest_sources(files=None):
    """The source files of the GTests, by a pattern and not by a list."""
    return sorted(path for path in (files or tracked_files()) if GTEST_SOURCE.match(path))


def read_text(path):
    """The text of a file of the repository, with LF line ends."""
    with open(os.path.join(ROOT, path), encoding="utf-8", errors="replace") as fh:
        return fh.read()


def load_suppressions(name):
    """Read a suppression file: a list of (entry, reason).

    Each entry must have a reason: a comment on the lines directly above it.
    An empty line ends the reason. Thus each entry has its own reason.
    """
    path = os.path.join(SUPPRESSION_DIR, name)
    entries = []
    reason = []
    try:
        with open(path, encoding="utf-8") as fh:
            lines = fh.read().splitlines()
    except OSError as error:
        raise CheckError(f"cannot read the suppression file: {error}") from None
    for number, line in enumerate(lines, 1):
        text = line.strip()
        if text.startswith("#"):
            reason.append(text.lstrip("# "))
        elif not text:
            reason = []
        else:
            if not reason:
                raise CheckError(f"{path}:{number}: '{text}' has no reason. Write a comment on the line above it")
            entries.append((text, " ".join(reason)))
            reason = []
    return entries


def add_to_summary(text):
    """Print a text, and add it to the summary of the GitHub job."""
    print(text, flush=True)
    path = os.environ.get("GITHUB_STEP_SUMMARY")
    if path:
        with open(path, "a", encoding="utf-8") as fh:
            fh.write(text + "\n")
