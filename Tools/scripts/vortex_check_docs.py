#!/usr/bin/env python3
"""
Vortex: check that the fleet documentation matches the code.

For README.md, VORTEX.md, the Vortex documents listed in DOCS and every
Markdown page of the books in docs/vortex, every

- relative link and every path written in backticks must exist in the tree;
- parameter written in backticks must be a parameter of Copter, Plane or
  Rover (or of a Lua applet), as the parameter documentation generator
  finds them;
- DDS topic or service written in backticks (`/ap/...`) must be named in
  libraries/AP_DDS;
- autotest written in backticks as `Vortex<Name>` must be defined in
  Tools/autotest;
- anchor in a link to a Markdown file (`file.md#heading`) must be a heading
  of that file.

  Tools/scripts/vortex_check_docs.py

Exit status 0: everything matches; 1: something does not (each problem is
printed as file:line: message); 2: the check could not run.
"""

import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

DOCS = [
    "README.md",
    "VORTEX.md",
    "libraries/AP_DDS/COMPANION_CONTROL.md",
    "libraries/AP_BuildIdentity/README.md",
    "libraries/AP_Scripting/applets/vortex_cloud_arm_auth.md",
    "Tools/ros2/companion_setup/README.md",
    "Tools/ros2/companion_setup/radio_signing_bench.md",
    "Tools/ros2/companion_control_tests/README.md",
]

# the Vortex fleet firmware books: every Markdown file under docs/vortex
BOOKS = os.path.join("docs", "vortex")


def book_pages():
    pages = []
    for dirpath, _, files in os.walk(os.path.join(ROOT, BOOKS)):
        for name in files:
            if name.endswith(".md"):
                pages.append(os.path.relpath(os.path.join(dirpath, name), ROOT).replace(os.sep, "/"))
    return sorted(pages)


# upper-case words in backticks that look like parameters but are not
# (MAVLink messages, commands and enums, C macros, log messages)
NOT_PARAMETERS_PREFIXES = (
    "MAV_CMD_", "MAV_COMP_ID", "MAV_RESULT_", "MAV_SEVERITY_", "MAV_FRAME_",
    "MAV_MODE_", "MAV_TYPE_", "MAV_STATE_", "MAV_PROTOCOL_", "MAVLINK_",
    "AP_", "HAL_", "GIT_", "RC_CHANNELS",
)
NOT_PARAMETERS = {
    "MANUAL_CONTROL", "COMMAND_LONG", "COMMAND_ACK", "COMMAND_INT", "STATUSTEXT",
    "PARAM_SET", "PARAM_VALUE", "SETUP_SIGNING", "RADIO_STATUS", "HEARTBEAT",
    "AUTOPILOT_VERSION", "SYSTEM_TIME", "FILE_TRANSFER_PROTOCOL", "SET_POSITION_TARGET_LOCAL_NED",
    "SET_POSITION_TARGET_GLOBAL_INT", "SET_ATTITUDE_TARGET", "MISSION_ITEM_INT",
    "FENCE_POINT", "ADSB_VEHICLE", "RC_CHANNELS_OVERRIDE", "RC_CHANNELS",
    "DO_AUX_FUNCTION", "VBLD",
}

TOP_LEVEL = None


def line_of(text, index):
    return text.count("\n", 0, index) + 1


def load_parameters():
    """every parameter name of Copter, Plane, Rover and the Lua applets"""
    script = os.path.join(ROOT, "Tools", "autotest", "param_metadata", "param_parse.py")
    names = set()
    for vehicle in ("ArduCopter", "ArduPlane", "Rover"):
        with tempfile.TemporaryDirectory() as out:
            result = subprocess.run(
                [sys.executable, script, "--vehicle", vehicle, "--format", "json"],
                cwd=out, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
            if result.returncode != 0:
                print(result.stdout)
                print("param_parse.py failed for %s" % vehicle)
                sys.exit(2)
            with open(os.path.join(out, "apm.pdef.json")) as f:
                groups = json.load(f)
        for group, params in groups.items():
            if group == "json":
                continue
            for name in params:
                names.add(name.split(":")[-1])
    if len(names) < 1000:
        print("param_parse.py found only %u parameters" % len(names))
        sys.exit(2)
    return names


def parameter_pattern(token):
    """a regular expression for a parameter written with n for an index
    (SERIALn_PROTOCOL, MAVn_OPTIONS, NET_Pn), or None"""
    if not re.search(r"[A-Z0-9]n(_|$)", token):
        return None
    return re.compile("^" + re.sub(r"(?<=[A-Z0-9_])n(?=_|$)", r"\\d+", token) + "$")


def looks_like_parameter(token, prefixes):
    if not re.match(r"^[A-Z][A-Z0-9]*n?_[A-Z0-9_]*[A-Z0-9]n?$", token):
        return False
    if token in NOT_PARAMETERS or token.startswith(NOT_PARAMETERS_PREFIXES):
        return False
    first = re.sub(r"n$", "", token.split("_")[0])
    first = re.sub(r"\d+$", "", first)
    return first in prefixes


def dds_names():
    names = set()
    for dirpath, _, files in os.walk(os.path.join(ROOT, "libraries", "AP_DDS")):
        for name in files:
            if name.endswith((".h", ".cpp")):
                with open(os.path.join(dirpath, name), errors="replace") as f:
                    names.update(re.findall(r'"r[tqr]?/?(ap/[A-Za-z0-9_/]+?)(?:Request|Reply)?"', f.read()))
    return {"/" + n for n in names}


def autotest_names():
    names = set()
    autotest = os.path.join(ROOT, "Tools", "autotest")
    for name in os.listdir(autotest):
        if name.endswith(".py"):
            with open(os.path.join(autotest, name), errors="replace") as f:
                names.update(re.findall(r"^\s+def (Vortex\w+)\(self", f.read(), re.MULTILINE))
    return names


def anchors(path):
    """GitHub's heading anchors of a Markdown file"""
    result = set()
    with open(path, encoding="utf-8") as f:
        in_code = False
        for line in f:
            if line.startswith("```"):
                in_code = not in_code
            if in_code:
                continue
            m = re.match(r"^#+\s+(.*?)\s*$", line)
            if m:
                text = m.group(1).lower()
                text = re.sub(r"[^\w\- ]", "", text)
                result.add(text.replace(" ", "-"))
    return result


def strip_code_blocks(text):
    """blank out fenced code blocks, keeping the line numbers"""
    return re.sub(r"```.*?```", lambda m: "\n" * m.group(0).count("\n"), text, flags=re.DOTALL)


def check_path(doc, target, problems, where):
    target = target.split("#")[0]
    if not target or re.match(r"^[a-z]+://", target) or target.startswith("mailto:"):
        return
    path = os.path.normpath(os.path.join(ROOT, os.path.dirname(doc), target))
    if not path.startswith(ROOT) or not os.path.exists(path):
        problems.append("%s: %s does not exist" % (where, target))


def main():
    global TOP_LEVEL
    TOP_LEVEL = set(os.listdir(ROOT))
    parameters = load_parameters()
    prefixes = {re.sub(r"\d+$", "", p.split("_")[0]) for p in parameters if "_" in p}
    topics = dds_names()
    tests = autotest_names()
    problems = []
    docs = DOCS + book_pages()

    for doc in docs:
        path = os.path.join(ROOT, doc)
        if not os.path.exists(path):
            problems.append("%s: listed in DOCS but missing" % doc)
            continue
        with open(path, encoding="utf-8") as f:
            text = strip_code_blocks(f.read())

        # links
        for m in re.finditer(r"\]\(([^)\s]+)\)", text):
            where = "%s:%u" % (doc, line_of(text, m.start()))
            target = m.group(1)
            check_path(doc, target, problems, where)
            if "#" in target and not re.match(r"^[a-z]+://", target):
                file_part, anchor = target.split("#", 1)
                md = os.path.normpath(os.path.join(ROOT, os.path.dirname(doc), file_part)) if file_part else path
                if md.endswith(".md") and os.path.exists(md) and anchor not in anchors(md):
                    problems.append("%s: no heading #%s in %s" % (where, anchor, file_part or doc))

        # words in backticks
        for m in re.finditer(r"`([^`\n]+)`", text):
            token = m.group(1).strip()
            where = "%s:%u" % (doc, line_of(text, m.start()))
            if token.startswith("/ap/"):
                if token != "/ap/" and token not in topics:
                    problems.append("%s: DDS topic or service %s is not in libraries/AP_DDS" % (where, token))
                continue
            if re.match(r"^Vortex[A-Z]\w+$", token):
                if token not in tests:
                    problems.append("%s: autotest %s is not defined in Tools/autotest" % (where, token))
                continue
            if re.match(r"^[\w.\-]+(/[\w.\-]+)+/?$", token) and token.split("/")[0] in TOP_LEVEL:
                # from the top of the tree, or from the document's directory
                if not os.path.exists(os.path.join(ROOT, os.path.dirname(doc), token)):
                    check_path("", token, problems, where)
                continue
            if looks_like_parameter(token, prefixes):
                # a parameter, or the prefix of a group of them (NET_P1)
                pattern = parameter_pattern(token) or re.compile("^" + re.escape(token) + "$")
                found = any(pattern.match(p) or pattern.match(p.rsplit("_", 1)[0]) for p in parameters)
                if not found:
                    problems.append("%s: parameter %s does not exist" % (where, token))

    for p in problems:
        print(p)
    print("%u documents checked, %u problems" % (len(docs), len(problems)))
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
