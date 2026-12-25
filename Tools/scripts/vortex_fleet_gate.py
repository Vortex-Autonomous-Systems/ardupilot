#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Make the gate record of one commit of the Vortex fleet firmware.

Owner rulings S-78, S-83 and S-87: the gate of a fleet head does not depend
on a person who reads results. This tool reads the facts and writes a
gate record (JSON) with a verdict. The workflow "vortex fleet gate"
(.github/workflows/vortex_gate.yml) runs this tool and makes a commit status
from the verdict.

    Tools/scripts/vortex_fleet_gate.py --sha <40 hex> --aws-record aws.json \\
        --out record.json
    Tools/scripts/vortex_fleet_gate.py --sha <40 hex> --github-only
    Tools/scripts/vortex_fleet_gate.py --self-test

The GitHub rules (coordination rule of 2026-12-18)

 a. Each GitHub Actions run with head_sha equal to the commit counts, on all
    branches and for all events. The tool selects the runs by head_sha, never
    by branch. Only attempt 1 of a run counts. A rerun does not repair an
    attempt 1 that is not green.
 b. Each workflow in the "expected" list of vortex_gate_workflows.json must
    have one run or more on the commit itself. A workflow that did not start
    is a gap: a person starts it with workflow_dispatch on that commit.
 c. An attempt 1 is green only with the conclusion "success". A workflow with
    "may_skip" can also have the conclusion "skipped".
 d. A run that is not completed gives PENDING, not RED.
 e. Each workflow file of the commit must be in the "expected" list or in
    the "not_expected" list. If one is in neither list, the tool stops with
    exit status 4. Thus a new workflow cannot be forgotten.
 f. The runs of the workflow that runs this tool do not count
    ("runs_count": false in the "not_expected" list), if their event is
    workflow_dispatch. A run of that workflow file with a different event
    counts as each other run.
 g. A workflow with a "jobs" list must have each of these jobs in attempt 1
    of each run, with the conclusion "success". A run with an absent job
    has the conclusion "success" all the same. The self test compares the
    list with the matrix of the workflow file.

The AWS record (--aws-record)

The operator of the fw-e2e runs (vortex-sim) gives the facts of the AWS runs
as a JSON file. Tools/scripts/vortex_gate_aws_record.example.json is an
example. The schema:

  runs                   list, one entry for each AWS run:
    run_id               text
    image_tag            text
    image_digest         text or null
    fork_commit          the commit that the run built (40 hex)
    status               the state of the run; only "succeeded" is accepted
    phases               object: phase name -> exit code, or null
    sets                 object: set name -> {"passed": n, "total": n}
    stalls               object: set name -> byte count of stalls.log, or null
    item_tests           object: test name -> exit code
    airframe             optional object: name, inputs_sha256, env, result
  locks                  {"ardupilot_lock_sha256": ..., "stack_lock_commit": ...}
  accepted_failures      list, usually empty
  flight_code_changes    list of {"commit": ..., "summary": ..., "test": ...}
  operator_note          text
  release_image_sha256   object: file name -> SHA-256 of the release image
                         files (arducopter.apj, .abin, .bin). It can be
                         absent when --release-image-dir gives the files

The release image rule

GREEN needs the SHA-256 of each release image file. Without these values the
record does not say which image passed the gate. --release-image-dir names a
directory with the artifact of the release image run: the tool then
calculates the values. Else the AWS record must have them. If the two have
values, they must be the same.

A set is one flight of the fw-e2e job (for example "copter_ppp"). The file
manifest.json of the job (aws/fw_e2e_job.sh) has "fork_commit", "phases",
"sets" and "stalls" in this form.

The AWS rules (the same rules as vortex-sim eb53231 and as
Tools/ros2/companion_control_tests/aws/fw_e2e_verdict.py)

 1. The fork_commit of each run is the gated commit.
 2. The status of each run is "succeeded".
 3. One run carries all the phases: companion and ppp.
 4. Each phase exit code is 0. A value that is null or absent is a failure.
 5. Each set of each phase that a run carries is in "sets". Each set has
    passed equal to total, and total more than 0.
 6. Each set has a "stalls" value of 0. A stall voids the timing of the
    flight. A value that is null or absent is a failure.
 7. Each item_tests value is 0.
 8. An airframe result is "pass".

Exit status: 0 GREEN, 1 RED, 2 not complete (--github-only), 3 PENDING,
4 usage error or API error.

The token for the API comes from GITHUB_TOKEN or GH_TOKEN. Without a token
the calls are anonymous.

A gate record is not a release (S-74, S-27a, S-1, S-78).
"""

import argparse
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.parse
import urllib.request

API_URL = "https://api.github.com"
DEFAULT_REPO = "Vortex-Autonomous-Systems/ardupilot"
HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_WORKFLOWS_FILE = os.path.join(HERE, "vortex_gate_workflows.json")
FIXTURE_DIR = os.path.join(HERE, "vortex_gate_fixtures")
WORKFLOW_DIR = ".github/workflows"
SHA_RE = re.compile(r"^[0-9a-f]{40}$")
SHA256_RE = re.compile(r"^[0-9a-f]{64}$")

GREEN = "GREEN"
RED = "RED"
PENDING = "PENDING"
ABSENT = "ABSENT"
NOT_EVALUATED = "NOT_EVALUATED"
INCOMPLETE = "INCOMPLETE"
MISSING = "MISSING"

EXIT_GREEN = 0
EXIT_RED = 1
EXIT_INCOMPLETE = 2
EXIT_PENDING = 3
EXIT_ERROR = 4

# The phases of the fw-e2e job and the flights (sets) of each phase. Keep
# this the same as Tools/ros2/companion_control_tests/aws/fw_e2e_job.sh.
AWS_PHASE_SETS = {
    "companion": [
        "copter",
        "copter_implicit",
        "copter_latch",
        "copter_failsafe",
        "rover",
        "quadplane",
        "quadplane_fw",
        "copter_serial",
        "rover_serial",
    ],
    "ppp": ["copter_ppp", "rover_ppp", "quadplane_ppp"],
}
AWS_RUN_KEYS = ("run_id", "image_tag", "image_digest", "fork_commit", "status", "phases", "sets", "stalls", "item_tests")
AWS_TOP_KEYS = ("runs", "locks", "accepted_failures", "flight_code_changes", "operator_note")
AWS_RULES = ("fork_commit", "status", "full_run", "phases", "sets", "stalls", "item_tests", "airframe")
AWS_STATUS_OK = "succeeded"
RELEASE_IMAGE_FILES = ("arducopter.apj", "arducopter.abin", "arducopter.bin")
# the artifacts of the workflow "vortex release image" (S-83)
RELEASE_IMAGE_ARTIFACTS = ("vortex-cube-orange-plus-release-a", "vortex-cube-orange-plus-release-b")

NOT_RELEASED_REASONS = [
    "S-74: the autopilot is released only as a part of a system version",
    "S-27a: a system version is released only when every gate passed and it is signed",
    "S-1: the HIL, bench and flight gates have not run",
    "S-78: this record is a gate record of a gated head, not a release",
]

MISSING_TEXT = "not run on this commit: start it with workflow_dispatch"
STATUS_DESCRIPTION_MAX = 140


class GateError(Exception):
    """A usage error or an API error. The tool gives no verdict."""


def sha256_of_file(path):
    with open(path, "rb") as fh:
        return hashlib.sha256(fh.read()).hexdigest()


def read_json(path, what):
    try:
        with open(path, encoding="utf-8") as fh:
            return json.load(fh)
    except OSError as error:
        raise GateError(f"cannot read {what} {path}: {error}") from None
    except ValueError as error:
        raise GateError(f"{what} {path} is not JSON: {error}") from None


# ---------------------------------------------------------------------------
# the GitHub API
# ---------------------------------------------------------------------------


class Api:
    """Read calls on the GitHub API, or the same answers from fixture files.

    A fixture file has the name <kind>_<key>.json. If that file does not
    exist, <kind>_default.json is used.
    """

    def __init__(self, repo, token=None, fixture_dir=None, per_page=100):
        self.repo = repo
        self.token = token
        self.fixture_dir = fixture_dir
        self.per_page = per_page

    def _fixture(self, kind, key):
        for name in (f"{kind}_{key}.json", f"{kind}_default.json"):
            path = os.path.join(self.fixture_dir, name)
            if os.path.exists(path):
                return read_json(path, "fixture")
        raise GateError(f"no fixture {kind}_{key}.json in {self.fixture_dir}")

    def _get(self, url):
        """Return (decoded JSON, URL of the next page or None)."""
        request = urllib.request.Request(url)
        request.add_header("Accept", "application/vnd.github+json")
        request.add_header("X-GitHub-Api-Version", "2022-11-28")
        request.add_header("User-Agent", "python-urllib-gate-tool")
        if self.token:
            request.add_header("Authorization", f"Bearer {self.token}")
        last_error = None
        for attempt in range(3):
            if attempt:
                time.sleep(2 * attempt)
            try:
                with urllib.request.urlopen(request, timeout=30) as response:
                    data = json.loads(response.read().decode("utf-8"))
                    match = re.search(r'<([^>]+)>;\s*rel="next"', response.headers.get("Link") or "")
                    return data, match.group(1) if match else None
            except urllib.error.HTTPError as error:
                if error.code in (403, 429) and error.headers.get("X-RateLimit-Remaining") == "0":
                    reset = error.headers.get("X-RateLimit-Reset") or ""
                    when = ""
                    if reset.isdigit():
                        when = datetime.datetime.fromtimestamp(int(reset), datetime.timezone.utc).strftime(
                            " The limit starts again at %Y-%m-%dT%H:%M:%SZ."
                        )
                    how = "" if self.token else " Set GITHUB_TOKEN or GH_TOKEN for a higher limit."
                    raise GateError(f"the GitHub API rate limit is used.{when}{how}") from None
                if error.code < 500:
                    raise GateError(f"GitHub API error {error.code} for {url}: {error.reason}") from None
                last_error = error
            except (urllib.error.URLError, OSError, ValueError) as error:
                last_error = error
        raise GateError(f"GitHub API call failed for {url}: {last_error}")

    def runs(self, sha):
        """Each workflow run with this head_sha (the last attempt of each)."""
        if self.fixture_dir:
            data = self._fixture("runs", sha)
            return list(data["workflow_runs"])
        query = urllib.parse.urlencode({"head_sha": sha, "per_page": self.per_page})
        url = f"{API_URL}/repos/{self.repo}/actions/runs?{query}"
        runs = {}
        total = None
        while url:
            data, url = self._get(url)
            total = data.get("total_count")
            for run in data.get("workflow_runs", []):
                runs[run["id"]] = run
        if total is not None and total != len(runs):
            raise GateError(f"the API gave {len(runs)} of {total} runs for {sha}: run the tool again")
        return list(runs.values())

    def first_attempt(self, run_id):
        if self.fixture_dir:
            return self._fixture("attempt1", run_id)
        return self._get(f"{API_URL}/repos/{self.repo}/actions/runs/{run_id}/attempts/1")[0]

    def jobs(self, run_id):
        """The jobs of attempt 1 of a run."""
        if self.fixture_dir:
            return self._fixture("jobs", run_id).get("jobs", [])
        url = f"{API_URL}/repos/{self.repo}/actions/runs/{run_id}/attempts/1/jobs?per_page={self.per_page}"
        jobs = []
        total = None
        while url:
            data, url = self._get(url)
            total = data.get("total_count")
            jobs.extend(data.get("jobs", []))
        if total is not None and total != len(jobs):
            raise GateError(f"the API gave {len(jobs)} of {total} jobs for run {run_id}: run the tool again")
        return jobs

    def artifacts(self, run_id):
        if self.fixture_dir:
            return self._fixture("artifacts", run_id).get("artifacts", [])
        url = f"{API_URL}/repos/{self.repo}/actions/runs/{run_id}/artifacts?per_page={self.per_page}"
        artifacts = []
        while url:
            data, url = self._get(url)
            artifacts.extend(data.get("artifacts", []))
        return artifacts

    def commit(self, sha):
        """The head data of a commit that the local repository does not have."""
        if self.fixture_dir:
            data = self._fixture("commit", sha)
        else:
            data = self._get(f"{API_URL}/repos/{self.repo}/git/commits/{sha}")[0]
        return {
            "commit": sha,
            "tree": data["tree"]["sha"],
            "parents": [parent["sha"] for parent in data["parents"]],
            "date": data["committer"]["date"],
            "source": "fixture" if self.fixture_dir else "api",
        }

    def workflow_files(self, sha):
        if self.fixture_dir:
            data = self._fixture("workflow_files", sha)
        else:
            data = self._get(f"{API_URL}/repos/{self.repo}/contents/{WORKFLOW_DIR}?ref={sha}")[0]
        return [entry["path"] for entry in data if entry.get("type", "file") == "file"]


# ---------------------------------------------------------------------------
# git
# ---------------------------------------------------------------------------


def git(*args):
    """Return the output of a git command, or None if the command fails."""
    try:
        result = subprocess.run(
            ("git", "-C", HERE) + args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, universal_newlines=True
        )
    except OSError:
        return None
    if result.returncode != 0:
        return None
    return result.stdout.strip()


def git_has_commit(sha):
    return git("cat-file", "-e", sha + "^{commit}") is not None


def head_from_git(sha):
    stamp = int(git("show", "-s", "--format=%ct", sha))
    date = datetime.datetime.fromtimestamp(stamp, datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    return {
        "commit": sha,
        "tree": git("rev-parse", sha + "^{tree}"),
        "parents": git("show", "-s", "--format=%P", sha).split(),
        "date": date,
        "source": "git",
    }


def is_workflow_file(path):
    return path.startswith(WORKFLOW_DIR + "/") and path.endswith((".yml", ".yaml"))


def workflow_files_of(sha, api, use_git):
    """The workflow files in the tree of the commit."""
    listed = git("ls-tree", "--full-tree", "--name-only", sha, WORKFLOW_DIR + "/") if use_git else None
    paths = listed.splitlines() if listed is not None else api.workflow_files(sha)
    return sorted(path for path in paths if is_workflow_file(path))


def is_docs_path(path):
    return path.startswith("docs/") or path.endswith(".md")


# ---------------------------------------------------------------------------
# the GitHub part
# ---------------------------------------------------------------------------


def load_workflow_lists(path):
    data = read_json(path, "workflows file")
    problems = []
    for key in ("expected", "not_expected"):
        if not isinstance(data.get(key), list):
            raise GateError(f"workflows file {path}: the key {key} must be a list")
        for entry in data[key]:
            if not isinstance(entry, dict) or not entry.get("name") or not entry.get("path"):
                problems.append(f"an entry of {key} has no name or no path")
    for entry in data["expected"]:
        if entry.get("may_skip") and not entry.get("skip_reason"):
            problems.append(f"{entry.get('path')}: may_skip needs a skip_reason")
        jobs = entry.get("jobs")
        if jobs is not None and not (isinstance(jobs, list) and jobs and all(isinstance(j, str) and j for j in jobs)):
            problems.append(f"{entry.get('path')}: jobs must be a list of job names that is not empty")
    for entry in data["not_expected"]:
        if not entry.get("reason"):
            problems.append(f"{entry.get('path')}: a not_expected workflow needs a reason")
    paths = [entry.get("path") for entry in data["expected"] + data["not_expected"]]
    for path_twice in sorted(set(p for p in paths if paths.count(p) > 1)):
        problems.append(f"{path_twice} is in the lists two times")
    if problems:
        raise GateError(f"workflows file {path}: " + "; ".join(problems))
    return data


def check_lists_cover(lists, files, where):
    """Stop if a workflow file is in neither list."""
    known = set(entry["path"] for entry in lists["expected"] + lists["not_expected"])
    unknown = [path for path in files if path not in known]
    if unknown:
        raise GateError(
            f"{where} has a workflow file that is in neither list of the workflows file: "
            + ", ".join(unknown)
            + ". Add it to 'expected' or to 'not_expected' (with a reason)."
        )


def matrix_jobs(text):
    """The names that GitHub gives to the jobs of a workflow file, or None for a form that this function does not know.

    It knows a job with no matrix, and a job with a matrix of one list. PyYAML is not in the image of the docs check.
    """
    names = []
    lines = [re.sub(r"(^|\s)#.*$", "", line).rstrip() for line in text.splitlines()]
    if "jobs:" not in lines:
        return None
    lines = lines[lines.index("jobs:") + 1:]
    starts = [i for i, line in enumerate(lines) if re.match(r"^  [\w-]+:$", line)]
    for start, end in zip(starts, starts[1:] + [len(lines)]):
        name = lines[start].strip()[:-1]
        body = "\n".join(lines[start + 1:end])
        if re.search(r"^    name:", body, re.M):
            return None
        matrix = re.search(r"^      matrix:\n((?:(?: {8}.*)?\n)*)", body + "\n", re.M)
        if matrix is None:
            names.append(name)
            continue
        keys = re.findall(r"^        ([\w-]+):", matrix.group(1), re.M)
        values = re.search(r"^        [\w-]+: *\[([^\]]*)\]", matrix.group(1), re.M)
        if len(keys) != 1 or values is None:
            return None
        names += [f"{name} ({value.strip()})" for value in values.group(1).split(",") if value.strip()]
    return names


def check_jobs_agree(lists, root):
    """Stop if a "jobs" list and the workflow file do not have the same jobs."""
    for entry in lists["expected"]:
        if "jobs" not in entry:
            continue
        with open(os.path.join(root, entry["path"]), encoding="utf-8") as fh:
            names = matrix_jobs(fh.read())
        if names is None:
            raise GateError(f"{entry['path']}: the tool cannot read the job names of this file")
        if sorted(names) != sorted(entry["jobs"]):
            only_file = sorted(set(names) - set(entry["jobs"]))
            only_list = sorted(set(entry["jobs"]) - set(names))
            raise GateError(f"{entry['path']}: jobs only in the file: {only_file}, jobs only in the list: {only_list}")


def judge_jobs(entry, wanted, api):
    """Return a reason if a job of the list is absent or not green in attempt 1 of a green run."""
    if not wanted or entry["result"] != GREEN:
        return None
    found = {}
    for job in api.jobs(entry["run_id"]):
        found.setdefault(job.get("name"), []).append(job.get("conclusion"))
    bad = [f"{name} ({found[name][0]})" if name in found else f"{name} (absent)"
           for name in wanted if found.get(name) != ["success"]]
    entry["jobs_not_green"] = bad
    if not bad:
        return None
    entry["result"] = RED
    label = "{name} ({path}): run {run_id} ({event}, {head_branch})".format(**entry)
    url = entry["html_url"] or ""
    return f'{label}: a job of the list does not have the conclusion "success": {", ".join(bad)}. {url}'


def run_entry(run, api):
    """The record entry of one run, with the result of its first attempt."""
    attempt = run.get("run_attempt") or 1
    entry = {
        "name": run.get("name"),
        "path": (run.get("path") or "").split("@")[0],
        "run_id": run.get("id"),
        "event": run.get("event"),
        "head_branch": run.get("head_branch"),
        "run_attempt": attempt,
        "status": run.get("status"),
        "conclusion": run.get("conclusion"),
        "created_at": run.get("created_at"),
        "html_url": run.get("html_url"),
        "reruns": attempt > 1,
    }
    first = api.first_attempt(run["id"]) if attempt > 1 else run
    entry["first_attempt_status"] = first.get("status")
    entry["first_attempt_conclusion"] = first.get("conclusion")
    return entry


def judge_run(entry, may_skip):
    """Set entry["result"] and return (reason or None, warning or None)."""
    label = "{name} ({path}): run {run_id} ({event}, {head_branch})".format(**entry)
    url = entry["html_url"] or ""
    first = entry["first_attempt_conclusion"]
    warning = None
    if entry["reruns"]:
        warning = (
            f"{label} has {entry['run_attempt']} attempts. Only attempt 1 counts. "
            f"Attempt 1: {first}. Last attempt: {entry['conclusion'] or entry['status']}."
        )
    if entry["first_attempt_status"] != "completed":
        entry["result"] = PENDING
        return f"{label} is not completed (status {entry['first_attempt_status']}): {url}", warning
    allowed = ("success", "skipped") if may_skip else ("success",)
    if first not in allowed:
        entry["result"] = RED
        rerun = " A rerun does not repair it." if entry["reruns"] else ""
        return f'{label} has the first attempt conclusion "{first}".{rerun} {url}', warning
    if entry["status"] != "completed":
        entry["result"] = PENDING
        return f"{label}: attempt {entry['run_attempt']} is not completed (status {entry['status']}): {url}", warning
    entry["result"] = GREEN
    return None, warning


def worst(results):
    for value in (RED, MISSING, PENDING):
        if value in results:
            return value
    return GREEN


def evaluate_github(sha, lists, files, runs, api):
    """Apply the GitHub rules. Return the GitHub part of the record."""
    expected = {entry["path"]: entry for entry in lists["expected"]}
    ignored = set(entry["path"] for entry in lists["not_expected"] if entry.get("runs_count") is False)
    workflows = {
        path: {
            "name": entry["name"],
            "path": path,
            "may_skip": bool(entry.get("may_skip")),
            "skip_reason": entry.get("skip_reason"),
            "role": entry.get("role"),
            "jobs": entry.get("jobs"),
            "file_in_commit": path in files,
            "runs": [],
        }
        for path, entry in expected.items()
    }
    other_runs = []
    gate_tool_runs = []
    reasons = {RED: [], PENDING: []}
    warnings = []
    for run in sorted(runs, key=lambda item: (item.get("created_at") or "", item.get("id") or 0)):
        entry = run_entry(run, api)
        path = entry["path"]
        if path in ignored and entry["event"] == "workflow_dispatch":
            # the runs of the gate tool itself: recorded, not counted
            gate_tool_runs.append(entry)
            continue
        workflow = workflows.get(path)
        reason, warning = judge_run(entry, workflow["may_skip"] if workflow else False)
        reason = reason or judge_jobs(entry, workflow["jobs"] if workflow else None, api)
        if reason:
            reasons[entry["result"]].append(reason)
        if warning:
            warnings.append(warning)
        if workflow is not None:
            workflow["runs"].append(entry)
            if entry["name"] != workflow["name"]:
                warnings.append(f"{path}: the run has the name '{entry['name']}', the list has '{workflow['name']}'.")
        else:
            other_runs.append(entry)
    for workflow in sorted(workflows.values(), key=lambda item: item["name"].lower()):
        if not workflow["runs"]:
            workflow["result"] = MISSING
            if workflow["file_in_commit"]:
                workflow["text"] = MISSING_TEXT
            else:
                workflow["text"] = "not run on this commit: the workflow file is not in this commit"
            reasons[RED].append(f"{workflow['name']} ({workflow['path']}): {workflow['text']}")
        else:
            workflow["result"] = worst([entry["result"] for entry in workflow["runs"]])
            count = len(workflow["runs"])
            workflow["text"] = f"{count} run" + ("s" if count != 1 else "")
    results = [workflow["result"] for workflow in workflows.values()] + [entry["result"] for entry in other_runs]
    verdict = worst(results)
    if verdict == MISSING:
        verdict = RED
    return {
        "workflows": sorted(workflows.values(), key=lambda item: item["name"].lower()),
        "other_runs": other_runs,
        "gate_tool_runs": gate_tool_runs,
        "verdict": verdict,
        "reasons": reasons[RED] + reasons[PENDING],
        "warnings": warnings,
    }


def release_image_sha256(image_dir, operator_sha256):
    """Return (values, source, reasons). No value is guessed."""
    reasons = []
    measured = None
    if image_dir:
        measured = {}
        for name in RELEASE_IMAGE_FILES:
            path = os.path.join(image_dir, name)
            if os.path.isfile(path):
                measured[name] = sha256_of_file(path)
    values = measured if measured else (operator_sha256 or {})
    source = "the files of the release image artifact" if measured else None
    if not measured and operator_sha256:
        source = "the operator's AWS record; this tool did not check the values"
    for name in RELEASE_IMAGE_FILES:
        if not values.get(name):
            reasons.append(f"The SHA-256 of the release image file {name} is absent.")
        elif measured and operator_sha256 and operator_sha256.get(name) != measured[name]:
            reasons.append(f"The SHA-256 of {name} in the AWS record is not the SHA-256 of the release image artifact.")
    return values or None, source, reasons


def release_image_part(workflows, api, values, source, warnings):
    """The release image runs (S-83) and the SHA-256 values."""
    part = {"runs": [], "sha256": values, "sha256_source": source}
    for workflow in workflows:
        if workflow.get("role") != "release_image":
            continue
        for entry in workflow["runs"]:
            if entry["result"] != GREEN:
                continue
            artifacts = api.artifacts(entry["run_id"])
            usable = [a.get("name") for a in artifacts if not a.get("expired")]
            for name in RELEASE_IMAGE_ARTIFACTS:
                if name not in usable:
                    warnings.append(f"The release image run {entry['run_id']} has no artifact {name} (or it is expired).")
            part["runs"].append(
                {
                    "run_id": entry["run_id"],
                    "html_url": entry["html_url"],
                    "artifacts": sorted(
                        ({"name": a.get("name"), "expired": bool(a.get("expired"))} for a in artifacts),
                        key=lambda item: item["name"] or "",
                    ),
                }
            )
    return part


# ---------------------------------------------------------------------------
# the AWS part
# ---------------------------------------------------------------------------


def is_int(value):
    return isinstance(value, int) and not isinstance(value, bool)


def check_aws_schema(record, path):
    problems = []
    if not isinstance(record, dict):
        raise GateError(f"AWS record {path}: the top level must be an object")
    for key in AWS_TOP_KEYS:
        if key not in record:
            problems.append(f"the key '{key}' is absent")
    for key, kind in (("runs", list), ("locks", dict), ("accepted_failures", list), ("flight_code_changes", list)):
        if key in record and not isinstance(record[key], kind):
            problems.append(f"'{key}' must be {'a list' if kind is list else 'an object'}")
    runs = record.get("runs") if isinstance(record.get("runs"), list) else []
    if "runs" in record and not runs:
        problems.append("'runs' has no entry")
    for index, run in enumerate(runs):
        if not isinstance(run, dict):
            problems.append(f"runs[{index}] must be an object")
            continue
        for key in AWS_RUN_KEYS:
            if key not in run:
                problems.append(f"runs[{index}]: the key '{key}' is absent")
        for key in ("phases", "sets", "stalls", "item_tests"):
            if key in run and not isinstance(run[key], dict):
                problems.append(f"runs[{index}]: '{key}' must be an object")
        if "airframe" in run and not isinstance(run["airframe"], dict):
            problems.append(f"runs[{index}]: 'airframe' must be an object")
    image = record.get("release_image_sha256")
    if image is not None:
        if not isinstance(image, dict):
            problems.append("'release_image_sha256' must be an object")
        else:
            for name, value in image.items():
                if name not in RELEASE_IMAGE_FILES or not isinstance(value, str) or not SHA256_RE.match(value):
                    problems.append(f"release_image_sha256: '{name}' is not a release image file with 64 hex characters")
    if problems:
        raise GateError(f"AWS record {path}: " + "; ".join(problems))


def evaluate_aws(record, sha):
    """Apply the AWS rules. Return (rules, reasons, warnings, full runs)."""
    failures = {name: [] for name in AWS_RULES}
    full_runs = []
    for run in record["runs"]:
        rid = f"AWS run {run['run_id']}"
        if run["fork_commit"] != sha:
            failures["fork_commit"].append(f"{rid}: the fork commit is {run['fork_commit']}, not the gated commit {sha}")
        if not isinstance(run["status"], str) or run["status"].lower() != AWS_STATUS_OK:
            failures["status"].append(f"{rid}: the status is '{run['status']}', not '{AWS_STATUS_OK}'")
        phases = run["phases"]
        if all(phase in phases for phase in AWS_PHASE_SETS):
            full_runs.append(run["run_id"])
        for phase in sorted(phases):
            code = phases[phase]
            if code is None:
                failures["phases"].append(f"{rid}: phase {phase} has no exit code")
            elif not is_int(code) or code != 0:
                failures["phases"].append(f"{rid}: phase {phase} has the exit code {code}")
        sets = run["sets"]
        needed = [name for phase in sorted(phases) for name in AWS_PHASE_SETS.get(phase, [])]
        for name in needed:
            if name not in sets:
                failures["sets"].append(f"{rid}: the set {name} has no result")
        for name in sorted(sets):
            result = sets[name] if isinstance(sets[name], dict) else {}
            passed, total = result.get("passed"), result.get("total")
            if not is_int(passed) or not is_int(total) or total <= 0 or passed != total:
                failures["sets"].append(f"{rid}: the set {name} has {passed}/{total} passed, not n/n with n > 0")
        stalls = run["stalls"]
        for name in sorted(set(needed) | set(sets) | set(stalls)):
            size = stalls.get(name)
            if size is None:
                failures["stalls"].append(f"{rid}: the set {name} has no stalls value")
            elif not is_int(size) or size != 0:
                failures["stalls"].append(
                    f"{rid}: the stalls log of the set {name} has {size} bytes; a stall voids the timing"
                )
        for name in sorted(run["item_tests"]):
            code = run["item_tests"][name]
            if not is_int(code) or code != 0:
                failures["item_tests"].append(f"{rid}: the item test {name} has the exit code {code}")
        if "airframe" in run and run["airframe"].get("result") != "pass":
            failures["airframe"].append(
                f"{rid}: the airframe {run['airframe'].get('name')} has the result "
                f"'{run['airframe'].get('result')}', not 'pass'"
            )
    if not full_runs:
        failures["full_run"].append("no AWS run carries all the phases: " + ", ".join(AWS_PHASE_SETS))
    rules = [{"rule": name, "pass": not texts, "failures": texts} for name, texts in failures.items()]
    reasons = [text for texts in failures.values() for text in texts]
    warnings = []
    if record["accepted_failures"]:
        warnings.append(
            f"The AWS record has {len(record['accepted_failures'])} accepted failure(s). "
            "This tool does not use them to change a verdict."
        )
    for change in record["flight_code_changes"]:
        if not isinstance(change, dict) or not change.get("test"):
            warnings.append(f"A flight code change in the AWS record names no test: {json.dumps(change, sort_keys=True)}")
    return rules, reasons, warnings, full_runs


# ---------------------------------------------------------------------------
# the record
# ---------------------------------------------------------------------------


def status_description(overall, github, aws, reasons):
    """The text of the commit status: the verdict, and the first reason in a short form."""
    tail = f" (GitHub {github}, AWS {aws}"
    if reasons:
        tail += f"; {len(reasons)} reason" + ("s" if len(reasons) != 1 else "")
    tail += ")"
    head = overall
    if reasons:
        first = re.sub(r" \(\.github/workflows/[^)]*\)|\s*https?://\S+", "", reasons[0])
        head += ": " + first
    room = STATUS_DESCRIPTION_MAX - len(tail)
    if len(head) > room:
        head = head[: room - 3] + "..."
    return head + tail


def generated_by(workflows_file):
    data = {
        "script": "Tools/scripts/vortex_fleet_gate.py",
        "script_sha256": sha256_of_file(os.path.abspath(__file__)),
        "workflows_file_sha256": sha256_of_file(workflows_file),
        "tool_commit": git("rev-parse", "HEAD"),
        "run_url": None,
    }
    if os.environ.get("GITHUB_RUN_ID"):
        data["run_url"] = "{}/{}/actions/runs/{}".format(
            os.environ.get("GITHUB_SERVER_URL", "https://github.com"),
            os.environ.get("GITHUB_REPOSITORY", ""),
            os.environ["GITHUB_RUN_ID"],
        )
    return data


def make_record(args, api):
    """Read the facts, apply the rules and return (record, exit status)."""
    sha = args.sha
    use_git = args.api_fixture_dir is None
    lists = load_workflow_lists(args.workflows_file)

    head = head_from_git(sha) if use_git and git_has_commit(sha) else api.commit(sha)
    files = workflow_files_of(sha, api, head["source"] == "git")
    check_lists_cover(lists, files, f"commit {sha}")

    previous_gate = None
    changed_files = None
    docs_only = None
    if args.previous_gate_sha:
        previous = args.previous_gate_sha
        if not use_git or not git_has_commit(previous) or not git_has_commit(sha):
            raise GateError(f"--previous-gate-sha: the local repository must have the commits {previous} and {sha}")
        previous_gate = {"commit": previous, "tree": git("rev-parse", previous + "^{tree}")}
        diff = git("diff", "--name-only", previous, sha)
        if diff is None:
            raise GateError(f"git diff --name-only {previous} {sha} failed")
        changed_files = diff.splitlines()
        # an empty list is "no change", not "documents only"
        docs_only = bool(changed_files) and all(is_docs_path(path) for path in changed_files)

    github = evaluate_github(sha, lists, files, api.runs(sha), api)
    reasons = list(github["reasons"])
    warnings = list(github["warnings"])
    if head["source"] == "api":
        warnings.append("The local repository does not have the commit. The head data come from the GitHub API.")

    aws = {"present": False, "record": None, "record_sha256": None, "rules": [], "full_runs": [], "verdict": ABSENT}
    operator = {}
    if args.github_only:
        aws["verdict"] = NOT_EVALUATED
        warnings.append("--github-only: the AWS part is not in this record. The record is not complete.")
    elif args.aws_record:
        operator = read_json(args.aws_record, "AWS record")
        aws["record_sha256"] = sha256_of_file(args.aws_record)
        for path, value in (getattr(args, "aws_change", None) or {}).items():
            # the self test only: one change to the record that was read
            change_value(operator, path, value)
            aws["record_sha256"] = None
        check_aws_schema(operator, args.aws_record)
        rules, aws_reasons, aws_warnings, full_runs = evaluate_aws(operator, sha)
        aws.update(present=True, record=operator, rules=rules, full_runs=full_runs)
        aws["verdict"] = RED if aws_reasons else GREEN
        reasons += aws_reasons
        warnings += aws_warnings
    else:
        reasons.append("No AWS record: the AWS part of the gate is absent.")

    # GREEN needs the identity of the release image. A record without the
    # AWS part is not complete, and it cannot be GREEN
    sha256, sha256_source, image_reasons = release_image_sha256(
        getattr(args, "release_image_dir", None), operator.get("release_image_sha256")
    )
    image_verdict = RED if image_reasons else GREEN
    if args.github_only:
        image_verdict = NOT_EVALUATED
        warnings += image_reasons
    else:
        reasons += image_reasons

    if github["verdict"] == RED or aws["verdict"] in (RED, ABSENT) or image_verdict == RED:
        overall, status = RED, EXIT_RED
    elif github["verdict"] == PENDING:
        overall, status = PENDING, EXIT_PENDING
    elif args.github_only:
        overall, status = INCOMPLETE, EXIT_INCOMPLETE
    else:
        overall, status = GREEN, EXIT_GREEN

    release_image = release_image_part(github["workflows"], api, sha256, sha256_source, warnings)
    record = {
        "schema_version": 1,
        "generated_by": generated_by(args.workflows_file),
        "generated_at": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "repo": args.repo,
        "complete": not args.github_only,
        "head": head,
        "previous_gate": previous_gate,
        "changed_files": changed_files,
        "docs_only": docs_only,
        "workflows": github["workflows"],
        "other_runs": github["other_runs"],
        "gate_tool_runs": github["gate_tool_runs"],
        "release_image": release_image,
        "aws": aws,
        "locks": operator.get("locks"),
        "accepted_failures": operator.get("accepted_failures", []),
        "flight_code_changes": operator.get("flight_code_changes", []),
        "verdict": {
            "github": github["verdict"],
            "aws": aws["verdict"],
            "release_image": image_verdict,
            "overall": overall,
            "reasons": reasons,
            "warnings": warnings,
            "status_description": status_description(overall, github["verdict"], aws["verdict"], reasons),
        },
        "not_released": True,
        "not_released_reasons": list(NOT_RELEASED_REASONS),
    }
    return record, status


def print_summary(record, out=sys.stdout):
    verdict = record["verdict"]
    print(f"gate record of {record['head']['commit']} ({record['repo']})", file=out)
    for workflow in record["workflows"]:
        print(f"  {workflow['result']:8} {workflow['name']}: {workflow['text']}", file=out)
    for entry in record["other_runs"]:
        print(f"  {entry['result']:8} (not in the expected list) {entry['name']}: run {entry['run_id']}", file=out)
    for run in record["release_image"]["runs"]:
        names = ", ".join(artifact["name"] for artifact in run["artifacts"])
        print(f"  release image: run {run['run_id']}, artifacts: {names or 'none'}", file=out)
    for name, value in sorted((record["release_image"]["sha256"] or {}).items()):
        print(f"  release image: {name} SHA-256 {value}", file=out)
    for reason in verdict["reasons"]:
        print(f"  REASON: {reason}", file=out)
    for warning in verdict["warnings"]:
        print(f"  WARNING: {warning}", file=out)
    print(f"GitHub: {verdict['github']}  AWS: {verdict['aws']}  OVERALL: {verdict['overall']}", file=out)
    print("This record is not a release (S-74, S-27a, S-1, S-78).", file=out)


def write_record(record, path):
    text = json.dumps(record, indent=2, sort_keys=True) + "\n"
    try:
        with open(path, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
    except OSError as error:
        raise GateError(f"cannot write the record {path}: {error}") from None


# ---------------------------------------------------------------------------
# the self test
# ---------------------------------------------------------------------------


def change_value(data, path, value):
    """Set data at a path such as "runs.0.phases.ppp". "__absent__" removes the key."""
    keys = [int(key) if key.isdigit() else key for key in path.split(".")]
    for key in keys[:-1]:
        data = data[key]
    if value == "__absent__":
        del data[keys[-1]]
    else:
        data[keys[-1]] = value


def self_test():
    """Run the rules on the fixture cases. Return 0 only if each case agrees."""
    cases = read_json(os.path.join(FIXTURE_DIR, "cases.json"), "fixture")["cases"]
    differences = 0
    for case in cases:
        args = argparse.Namespace(
            sha=case["sha"],
            repo="fixture/fixture",
            workflows_file=os.path.join(FIXTURE_DIR, "workflows.json"),
            aws_record=os.path.join(FIXTURE_DIR, case["aws_record"]) if case.get("aws_record") else None,
            github_only=bool(case.get("github_only")),
            aws_change=case.get("aws_change"),
            previous_gate_sha=None,
            api_fixture_dir=FIXTURE_DIR,
            release_image_dir=None,
        )
        if case.get("release_image_files"):
            args.release_image_dir = tempfile.mkdtemp()
            for name in case["release_image_files"]:
                with open(os.path.join(args.release_image_dir, name), "w", encoding="utf-8", newline="\n") as fh:
                    fh.write(f"fixture {name}\n")
        want = case["expect"]
        try:
            record, status = make_record(args, Api(args.repo, fixture_dir=FIXTURE_DIR))
            verdict = record["verdict"]
            got = {
                "github": verdict["github"],
                "aws": verdict["aws"],
                "release_image": verdict["release_image"],
                "overall": verdict["overall"],
                "exit": status,
            }
            texts = verdict["reasons"] + verdict["warnings"]
        except GateError as error:
            got = {"exit": EXIT_ERROR}
            texts = [str(error)]
        finally:
            if args.release_image_dir:
                shutil.rmtree(args.release_image_dir)
        problems = [f"{key}: expected {want[key]}, got {got.get(key)}" for key in sorted(want) if got.get(key) != want[key]]
        for fragment in case.get("text_contains", []):
            if not any(fragment in text for text in texts):
                problems.append(f"no reason or warning has the text '{fragment}'")
        if problems:
            differences += 1
            print(f"DIFFERENCE {case['name']}: " + "; ".join(problems))
            for text in texts:
                print(f"    {text}")
        else:
            print(f"ok         {case['name']}: {got}")

    # the real lists must cover each workflow file of this checkout
    workflow_dir = os.path.join(HERE, "..", "..", ".github", "workflows")
    name = "the workflow lists cover each workflow file of this checkout"
    if os.path.isdir(workflow_dir):
        files = sorted(WORKFLOW_DIR + "/" + item for item in os.listdir(workflow_dir))
        try:
            lists = load_workflow_lists(DEFAULT_WORKFLOWS_FILE)
            check_lists_cover(lists, [path for path in files if is_workflow_file(path)], "this checkout")
            absent = [entry["path"] for entry in lists["expected"] + lists["not_expected"] if entry["path"] not in files]
            if absent:
                raise GateError("the lists name a file that this checkout does not have: " + ", ".join(absent))
            print(f"ok         {name}")
            name = "the job lists agree with the workflow files of this checkout"
            check_jobs_agree(lists, os.path.join(HERE, "..", ".."))
            print(f"ok         {name}")
        except GateError as error:
            differences += 1
            print(f"DIFFERENCE {name}: {error}")
    else:
        print(f"skipped    {name}: no {WORKFLOW_DIR} directory")

    print(f"self test: {len(cases)} cases, {differences} difference(s)")
    return 0 if differences == 0 else 1


# ---------------------------------------------------------------------------


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--sha", help="the gated commit: 40 hexadecimal characters")
    parser.add_argument("--repo", default=DEFAULT_REPO, help="the GitHub repository (default %(default)s)")
    parser.add_argument("--workflows-file", default=DEFAULT_WORKFLOWS_FILE, help="the lists of workflows")
    parser.add_argument("--aws-record", help="the operator's JSON file with the facts of the AWS runs")
    parser.add_argument("--release-image-dir", help="a directory with the files of the release image artifact")
    parser.add_argument("--github-only", action="store_true", help="make a record without the AWS part (exit status 2)")
    parser.add_argument("--previous-gate-sha", help="the gated commit before this one, for the list of changed files")
    parser.add_argument("--out", help="the path of the record to write")
    parser.add_argument("--api-fixture-dir", help="read the API answers from files in this directory")
    parser.add_argument("--self-test", action="store_true", help="run the rules on the fixture cases")
    parser.add_argument("--per-page", type=int, default=100, help=argparse.SUPPRESS)
    args = parser.parse_args()

    if args.self_test:
        return self_test()
    try:
        if not args.sha or not SHA_RE.match(args.sha):
            raise GateError("--sha must be 40 hexadecimal characters in lower case")
        if args.previous_gate_sha and not SHA_RE.match(args.previous_gate_sha):
            raise GateError("--previous-gate-sha must be 40 hexadecimal characters in lower case")
        if args.github_only and args.aws_record:
            raise GateError("use --github-only or --aws-record, not the two together")
        token = os.environ.get("GITHUB_TOKEN") or os.environ.get("GH_TOKEN")
        api = Api(args.repo, token=token, fixture_dir=args.api_fixture_dir, per_page=args.per_page)
        record, status = make_record(args, api)
        if args.out:
            write_record(record, args.out)
    except GateError as error:
        print(f"vortex_fleet_gate: {error}", file=sys.stderr)
        return EXIT_ERROR
    print_summary(record)
    if args.out:
        print(f"record: {args.out}")
    return status


if __name__ == "__main__":
    sys.exit(main())
