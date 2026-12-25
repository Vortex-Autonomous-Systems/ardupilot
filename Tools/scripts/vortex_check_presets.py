#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: the image has no value of a drone model.

Some parameters have a value that only the setup of a model knows. In the
image their default is "not set", or the value of ArduPilot. The setup file of
the model has the real value. A default that comes back to the value of one
model gives a wrong value to each other model, with no text.

This script reads the default of each parameter in PRESETS in the source, and
it looks for a different default in the board files of the image.

    Tools/scripts/vortex_check_presets.py
    Tools/scripts/vortex_check_presets.py --self-test

Exit status 0: each default is correct. 1: a difference. 2: the script cannot
read a source file, thus it proves nothing.
"""

import collections
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# parameter: the full name. entry: its name in the table of the library.
# wanted: the default. headers: the files with the constant of the default
Preset = collections.namedtuple("Preset", "parameter path entry wanted headers reason")

DDS = "libraries/AP_DDS/AP_DDS_Client.cpp"
DDS_CONFIG = ("libraries/AP_DDS/AP_DDS_config.h",)

PRESETS = [
    Preset("FENCE_BRK_WAIT", "libraries/AC_Fence/AC_Fence.cpp", "BRK_WAIT", -1,
           ("libraries/AC_Fence/AC_Fence_BrakeWait.h",), "not set"),
    Preset("DDS_IMU_MS", DDS, "_IMU_MS", 5, DDS_CONFIG, "the value of ArduPilot"),
    Preset("DDS_TIME_MS", DDS, "_TIME_MS", 10, DDS_CONFIG, "the value of ArduPilot"),
    Preset("DDS_CLK_MS", DDS, "_CLK_MS", 10, DDS_CONFIG, "the value of ArduPilot"),
    Preset("GRIP_MAV_COMPID", "libraries/AP_Gripper/AP_Gripper.cpp", "MAV_COMPID", 0, (), "not set"),
    Preset("NTF_BOOT_TUNE", "libraries/AP_Notify/AP_Notify.cpp", "BOOT_TUNE", 0, (), "the tune of ArduPilot"),
    Preset("AVOID_OBS_DELAY", "libraries/AC_Avoidance/AC_Avoid.cpp", "OBS_DELAY", 0, (), "not measured"),
]

# the files that can change a default of the image
BOARD_FOLDERS = ("libraries/AP_HAL_ChibiOS/hwdef", "libraries/AP_HAL_Linux/hwdef", "libraries/AP_HAL_ESP32/hwdef")
BOARD_FILES = (".dat", ".parm", ".inc", ".h")

NUMBER = re.compile(r"[-+]?\d+(?:\.\d*)?f?")


class ReadError(Exception):
    """The source does not have the form that this script can read."""


def value_of(expression, headers, texts):
    """The number of a default: a number, a macro of a header or a constant of a header."""
    expression = expression.strip()
    if NUMBER.fullmatch(expression):
        return float(expression.rstrip("f"))
    name = expression.split("::")[-1]
    if not re.fullmatch(r"\w+", name):
        raise ReadError(f"the default {expression} is not a number and not a name")
    pattern = re.compile(r"(?m)^\s*#\s*define\s+%s\s+(\S+)\s*$|\b%s\s*=\s*([^;]+);" % (name, name))
    found = [match.group(1) or match.group(2) for path in headers for match in pattern.finditer(texts[path])]
    if len(found) != 1:
        raise ReadError(f"{name} has {len(found)} values in {headers}, 1 is necessary")
    if not NUMBER.fullmatch(found[0].strip()):
        raise ReadError(f"{name} is {found[0]}, a number is necessary")
    return float(found[0].strip().rstrip("f"))


def default_of(preset, texts):
    """The default of a parameter in the table of its library."""
    pattern = re.compile(r'(?m)^\s*AP_GROUPINFO\w*\(\s*"%s"\s*,([^\n]*)\)\s*,\s*$' % re.escape(preset.entry))
    found = pattern.findall(texts[preset.path])
    if len(found) != 1:
        raise ReadError(f"{preset.path} has {len(found)} entries {preset.entry}, 1 is necessary")
    fields = found[0].split(",")
    if len(fields) < 4:
        raise ReadError(f"the entry {preset.entry} has only {len(fields) + 1} fields")
    # the fields after the name: the index, the class, the variable, the default, and the flags
    return value_of(fields[3], preset.headers, texts)


def compare(presets, texts, boards):
    """Return the problems. boards: the texts of the board files."""
    problems = []
    for preset in presets:
        value = default_of(preset, texts)
        if value != preset.wanted:
            problems.append(f"{preset.parameter}: the default is {value:g}, want {preset.wanted} ({preset.reason})")
        names = [preset.parameter] + re.findall(r"\bAP_DDS_DELAY_\w+", " ".join(
            line for line in texts[preset.path].splitlines() if f'"{preset.entry}"' in line))
        for path, text in boards.items():
            for name in names:
                if re.search(r"(?m)^[^#\n]*\b%s\b|^\s*#\s*define\s+%s\b" % (name, name), text):
                    problems.append(f"{preset.parameter}: {path} gives a value of one board or model")
    return problems


def read(path):
    try:
        with open(os.path.join(ROOT, path), encoding="utf-8", errors="replace") as file:
            return file.read()
    except OSError as error:
        raise ReadError(f"{path}: {error}") from error


def board_files():
    """The text of each board file of the image."""
    result = {}
    for folder in BOARD_FOLDERS:
        for base, _, names in os.walk(os.path.join(ROOT, folder)):
            for name in names:
                if name.endswith(BOARD_FILES):
                    path = os.path.relpath(os.path.join(base, name), ROOT).replace(os.sep, "/")
                    result[path] = read(path)
    if not result:
        raise ReadError("no board file was found")
    return result


def self_test():
    """The script must see each kind of difference. Return the failures."""
    presets = [
        Preset("A_WAIT", "a.cpp", "WAIT", -1, ("a.h",), "not set"),
        Preset("B_ID", "b.cpp", "_ID", 0, (), "not set"),
        Preset("C_MS", "c.cpp", "_MS", 5, ("c.h",), "ArduPilot"),
    ]
    good = {
        "a.cpp": '    AP_GROUPINFO_FRAME("WAIT", 50, A, _wait, Wait::DEFAULT_S, AP_PARAM_FRAME_COPTER | FRAME_HELI),\n',
        "a.h": "    static constexpr int16_t DEFAULT_S = -1;\n",
        "b.cpp": '    AP_GROUPINFO("_ID", 8, B, config.id, 0),\n',
        "c.cpp": '    AP_GROUPINFO("_MS", 16, C, period_ms, AP_DDS_DELAY_C),\n',
        "c.h": "#ifndef AP_DDS_DELAY_C\n#define AP_DDS_DELAY_C 5\n#endif\n",
    }
    boards = {"hwdef.dat": "# A_WAIT 300\ndefine OTHER 1\n", "defaults.parm": "B_IDS 26\n"}
    checks = [
        ("no difference", {}, {}, None),
        ("a constant", {"a.h": "    static constexpr int16_t DEFAULT_S = 300;\n"}, {}, "A_WAIT: the default is 300"),
        ("a number", {"b.cpp": good["b.cpp"].replace(" 0)", " 26)")}, {}, "B_ID: the default is 26"),
        ("a number in place of the constant", {"a.cpp": good["a.cpp"].replace("Wait::DEFAULT_S", "300")}, {}, "A_WAIT"),
        ("a macro", {"c.h": good["c.h"].replace(" 5", " 100")}, {}, "C_MS: the default is 100"),
        ("a parameter in a board file", {}, {"defaults.parm": "B_ID 26\n"}, "B_ID: defaults.parm"),
        ("a macro in a board file", {}, {"hwdef.dat": "define AP_DDS_DELAY_C 100\n"}, "C_MS: hwdef.dat"),
    ]
    failures = 0
    for name, texts, board, want in checks:
        problems = compare(presets, dict(good, **texts), dict(boards, **board))
        right = (not problems) if want is None else (len(problems) == 1 and want in problems[0])
        print(f"{'ok        ' if right else 'DIFFERENCE'} {name}: {problems}")
        failures += not right
    for name, texts in (("an entry that is absent", {"b.cpp": ""}), ("a constant that is absent", {"a.h": ""})):
        try:
            compare(presets, dict(good, **texts), boards)
            print(f"DIFFERENCE {name}: no error")
            failures += 1
        except ReadError as error:
            print(f"ok         {name}: {error}")
    return failures


def main():
    if self_test():
        print("vortex_check_presets: the self test failed", file=sys.stderr)
        return 2
    if "--self-test" in sys.argv[1:]:
        return 0
    try:
        texts = {path: read(path) for preset in PRESETS for path in (preset.path,) + preset.headers}
        problems = compare(PRESETS, texts, board_files())
    except ReadError as error:
        print(f"vortex_check_presets: {error}", file=sys.stderr)
        return 2
    for problem in problems:
        print(f"ERROR: {problem}")
    print(f"{len(PRESETS)} presets, {len(problems)} difference(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
