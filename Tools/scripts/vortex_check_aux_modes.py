#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: check the lists of the aux functions that select a flight mode.

The pre-arm check "RCn: mode button is high" uses a list in each vehicle
(aux_function_selects_mode). The list must have each aux function that
calls a mode change in do_aux_function(), and no other. If a function is
absent, the vehicle arms with a high mode button, and the first push of
the pilot does nothing.

This script reads the two functions of each vehicle and compares:

  - the aux functions;
  - the build conditions (#if) of each aux function.

    Tools/scripts/vortex_check_aux_modes.py
    Tools/scripts/vortex_check_aux_modes.py --self-test

Exit status 0: the lists agree. 1: a difference. 2: the script cannot read
a source file, thus it proves nothing.
"""

import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))

# the vehicles that have the list. The fleet flies Copter and Plane, and
# the companion tests use Rover
VEHICLES = [
    "ArduCopter/RC_Channel_Copter.cpp",
    "ArduPlane/RC_Channel_Plane.cpp",
    "Rover/RC_Channel_Rover.cpp",
]
# the common handler. It must not select a flight mode
COMMON = "libraries/RC_Channel/RC_Channel.cpp"

MODE_CHANGE = re.compile(r"\bdo_aux_function_change_mode\s*\(|(?<!mount->)\bset_mode(?:_by_number)?\s*\(")
LABEL = re.compile(r"\bcase\s+(?:RC_Channel\s*::\s*)?AUX_FUNC\s*::\s*(\w+)\s*:(?!:)|\bdefault\s*:(?!:)")
DIRECTIVE = re.compile(r"^\s*#\s*(ifdef|ifndef|if|elif|else|endif)\b(.*)$")


class ReadError(Exception):
    """The source does not have the form that this script can read."""


def strip_comments(text):
    """Remove comments and the contents of strings. Keep the line ends."""
    pattern = re.compile(r"//[^\n]*|/\*.*?\*/|\"(?:\\.|[^\"\\\n])*\"|'(?:\\.|[^'\\\n])*'", re.S)

    def blank(match):
        found = match.group(0)
        if found[0] in "\"'":
            return found[0] * 2
        return " " + "\n" * found.count("\n")

    return pattern.sub(blank, text)


def function_body(text, name):
    """The text between the braces of the member function "name"."""
    starts = [m for m in re.finditer(r"::\s*" + name + r"\s*\([^;{)]*\)\s*(?:const\s*)?\{", text)]
    if len(starts) != 1:
        raise ReadError(f"{name}: {len(starts)} definitions, 1 is necessary")
    depth = 1
    for pos in range(starts[0].end(), len(text)):
        if text[pos] == "{":
            depth += 1
        elif text[pos] == "}":
            depth -= 1
            if depth == 0:
                return text[starts[0].end():pos]
    raise ReadError(f"{name}: the function has no end")


def cases(body, name):
    """The blocks of the switch: (aux function, build conditions, code)."""
    conditions = []
    depth = 0
    labels = []
    code = ""
    result = []

    def close():
        if not labels:
            return
        if re.search(r"\bFALLTHROUGH\b|\[\[fallthrough\]\]", code):
            raise ReadError(f"{name}: {labels[0][0]} continues in the next case. This script cannot read that")
        for label, active in labels:
            result.append((label, active, code))

    for line in body.splitlines():
        directive = DIRECTIVE.match(line)
        if directive:
            word, rest = directive.group(1), " ".join(directive.group(2).split())
            if word in ("if", "ifdef", "ifndef"):
                conditions.append(rest if word == "if" else f"{word} {rest}")
            elif not conditions:
                raise ReadError(f"{name}: #{word} with no #if")
            elif word == "endif":
                conditions.pop()
            else:
                conditions[-1] = f"not({conditions[-1]}) {rest}".strip()
            continue
        pos = 0
        while pos < len(line):
            label = LABEL.match(line, pos) if depth == 1 else None
            if label:
                if code.strip():
                    close()
                    labels, code = [], ""
                labels.append((label.group(1) or "default", tuple(conditions)))
                pos = label.end()
                continue
            char = line[pos]
            if char == "{":
                depth += 1
            elif char == "}":
                depth -= 1
                if depth == 0:
                    close()
                    labels, code = [], ""
            if depth >= 1 and labels:
                code += char
            pos += 1
        code += "\n"
    if not result:
        raise ReadError(f"{name}: no case")
    return result


def compare(text, path):
    """Return the differences of one vehicle as texts."""
    clean = strip_comments(text)
    listed = {}
    for label, active, code in cases(function_body(clean, "aux_function_selects_mode"), "aux_function_selects_mode"):
        if re.search(r"\breturn\s+true\b", code):
            listed[label] = active
        elif not re.search(r"\breturn\s+false\b", code):
            raise ReadError(f"{path}: aux_function_selects_mode: {label} has no return value")
    called = {}
    for label, active, code in cases(function_body(clean, "do_aux_function"), "do_aux_function"):
        if MODE_CHANGE.search(code):
            called[label] = active
    if not called:
        raise ReadError(f"{path}: do_aux_function selects no mode. The script does not read it correctly")
    problems = []
    for label in sorted(set(called) - set(listed)):
        problems.append(f"{path}: {label} selects a mode, but aux_function_selects_mode() does not have it")
    for label in sorted(set(listed) - set(called)):
        problems.append(f"{path}: aux_function_selects_mode() has {label}, but do_aux_function() selects no mode for it")
    for label in sorted(set(listed) & set(called)):
        if listed[label] != called[label]:
            problems.append(
                f"{path}: {label} has the build condition {called[label]} in do_aux_function() "
                f"and {listed[label]} in aux_function_selects_mode()"
            )
    return problems, len(called)


def read(path):
    try:
        with open(os.path.join(ROOT, path), encoding="utf-8") as fh:
            return fh.read()
    except OSError as error:
        raise ReadError(f"{path}: {error}") from None


SAMPLE = """
bool RC_Channel_X::aux_function_selects_mode(const AUX_FUNC ch_option) const
{
    switch (ch_option) {
    case AUX_FUNC::LAND:   // a comment: case AUX_FUNC::NO:
    case AUX_FUNC::FLIP:
        return true;
#if MODE_RTL_ENABLED
    case AUX_FUNC::RTL:
        return true;
#endif
    default:
        return false;
    }
}
bool RC_Channel_X::do_aux_function(const AuxFuncTrigger &trigger)
{
    switch(ch_option) {
        case AUX_FUNC::FLIP:
            if (ch_flag == AuxSwitchPos::HIGH) {
                copter.set_mode(Mode::Number::FLIP, ModeReason::AUX_FUNCTION);
            }
            break;
        case AUX_FUNC::SIMPLE_MODE: {
            switch (ch_flag) {
            case AuxSwitchPos::LOW:
                copter.set_simple_mode(newmode);
                break;
            default:
                break;
            }
            break;
        }
#if MODE_RTL_ENABLED
        case AUX_FUNC::RTL:
            do_aux_function_change_mode(Mode::Number::RTL, ch_flag);
            break;
#endif
        case AUX_FUNC::LAND:
            do_aux_function_change_mode(Mode::Number::LAND, ch_flag);
            break;
    default:
        return RC_Channel::do_aux_function(trigger);
    }
    return true;
}
"""


def self_test():
    """The script must see each kind of difference. Return the failures."""
    checks = [
        ("no difference", SAMPLE, None),
        ("a function is absent in the list", SAMPLE.replace("    case AUX_FUNC::FLIP:\n        return", "        return"),
         "FLIP selects a mode"),
        ("a function is only in the list",
         SAMPLE.replace("case AUX_FUNC::LAND:   //", "case AUX_FUNC::LAND: case AUX_FUNC::HOLD: //"),
         "has HOLD"),
        ("a different build condition", SAMPLE.replace("#if MODE_RTL_ENABLED", "#if MODE_OTHER", 1), "build condition"),
        ("a new mode function", SAMPLE.replace("copter.set_simple_mode(newmode)", "do_aux_function_change_mode(1, ch_flag)"),
         "SIMPLE_MODE selects a mode"),
    ]
    failures = 0
    for name, text, want in checks:
        problems, _ = compare(text, "sample")
        good = (not problems) if want is None else (len(problems) == 1 and want in problems[0])
        print(f"{'ok        ' if good else 'DIFFERENCE'} {name}: {problems}")
        failures += not good
    return failures


def main():
    if self_test():
        print("vortex_check_aux_modes: the self test failed", file=sys.stderr)
        return 2
    if "--self-test" in sys.argv[1:]:
        return 0
    try:
        problems = []
        for path in VEHICLES:
            found, count = compare(read(path), path)
            problems += found
            print(f"{path}: {count} aux functions select a mode")
        for label, _, code in cases(function_body(strip_comments(read(COMMON)), "do_aux_function"), "do_aux_function"):
            if MODE_CHANGE.search(code):
                problems.append(f"{COMMON}: {label} selects a mode in the common handler. No vehicle list has it")
    except ReadError as error:
        print(f"vortex_check_aux_modes: {error}", file=sys.stderr)
        return 2
    for problem in problems:
        print(f"ERROR: {problem}")
    print(f"{len(problems)} difference(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
