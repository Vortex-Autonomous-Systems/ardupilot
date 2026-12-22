#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: check the mode lists of the companion rules (R2, R3).

The rules of the companion are in libraries/AP_ExternalControl and have
GTests. Three functions of each vehicle give them their facts:

  companion_mode()         the guided mode of the vehicle
  companion_safety_mode()  the modes that the companion can select in flight
  flies_mission()          when a mission change of the companion changes the
                           path of a failsafe action

A GTest cannot link a vehicle. This script thus has a second copy of the
three functions, as they must be, and of the mode numbers. A change of a
function is an error until a person also changes the copy here. Comments and
spaces have no effect. The build conditions (#if) are a part of the copy.

    Tools/scripts/vortex_check_companion_modes.py
    Tools/scripts/vortex_check_companion_modes.py --self-test

Exit status 0: the functions agree. 1: a difference. 2: the script cannot
read a source file, thus it proves nothing.
"""

import re
import sys

from vortex_check_aux_modes import ReadError, function_body, read, strip_comments

GUIDED = """
    mode = uint8_t(Mode::Number::GUIDED);
    return true;
"""


def safety_modes(cases):
    """The body of companion_safety_mode() with these lines of cases."""
    return """
    switch (Mode::Number(mode)) {
%s
        return true;
    default:
        break;
    }
    return false;
""" % cases


# vehicle: (the mode numbers, the function bodies)
EXPECTED = {
    "ArduCopter/AP_ExternalControl_Copter.cpp": (
        {"GUIDED": 4, "LAND": 9, "RTL": 6, "SMART_RTL": 21, "BRAKE": 17, "LOITER": 5, "AUTO": 3, "AUTO_RTL": 27},
        {
            "companion_mode": GUIDED,
            "companion_safety_mode": safety_modes("""
    case Mode::Number::LAND:
    case Mode::Number::RTL:
    case Mode::Number::SMART_RTL:
    case Mode::Number::BRAKE:
    case Mode::Number::LOITER:"""),
            "flies_mission": """
#if MODE_AUTO_ENABLED
    if (copter.flightmode != static_cast<const Mode *>(&copter.mode_auto)) {
        return false;
    }
    landing_sequence = copter.flightmode->mode_number() == Mode::Number::AUTO_RTL ||
                       copter.mode_auto.mission.get_in_landing_sequence_flag() ||
                       copter.mode_auto.mission.get_in_return_path_flag();
    return true;
#else
    return false;
#endif
""",
        },
    ),
    "ArduPlane/AP_ExternalControl_Plane.cpp": (
        {"GUIDED": 15, "RTL": 11, "LOITER": 12, "QLAND": 20, "QRTL": 21, "QLOITER": 19, "AUTO": 10},
        {
            "companion_mode": GUIDED,
            "companion_safety_mode": safety_modes("""
    case Mode::Number::RTL:
    case Mode::Number::LOITER:
#if HAL_QUADPLANE_ENABLED
    case Mode::Number::QLAND:
    case Mode::Number::QRTL:
    case Mode::Number::QLOITER:
#endif"""),
            "flies_mission": """
    if (plane.control_mode == &plane.mode_auto) {
        landing_sequence = plane.failsafe_in_landing_sequence() ||
                           plane.mission.get_in_return_path_flag();
        return true;
    }
    if (plane.control_mode != &plane.mode_rtl || plane.auto_state.checked_for_autoland) {
        return false;
    }
    switch (RtlAutoland(plane.g.rtl_autoland.get())) {
    case RtlAutoland::RTL_THEN_DO_LAND_START:
    case RtlAutoland::RTL_IMMEDIATE_DO_LAND_START:
    case RtlAutoland::DO_RETURN_PATH_START:
        landing_sequence = true;
        return true;
    case RtlAutoland::RTL_DISABLE:
    case RtlAutoland::NO_RTL_GO_AROUND:
        break;
    }
    return false;
""",
        },
    ),
    "Rover/AP_ExternalControl_Rover.cpp": (
        {"GUIDED": 15, "HOLD": 4, "RTL": 11, "SMART_RTL": 12, "AUTO": 10},
        {
            "companion_mode": GUIDED,
            "companion_safety_mode": safety_modes("""
    case Mode::Number::HOLD:
    case Mode::Number::RTL:
    case Mode::Number::SMART_RTL:"""),
            "flies_mission": """
    if (rover.control_mode != &rover.mode_auto) {
        return false;
    }
    landing_sequence = rover.mode_auto.mission.get_in_landing_sequence_flag() ||
                       rover.mode_auto.mission.get_in_return_path_flag();
    return true;
""",
        },
    ),
}


def normal(code):
    """The code with no comments and no empty lines. One space between words."""
    lines = (" ".join(line.split()) for line in strip_comments(code).splitlines())
    return [line for line in lines if line]


def compare_functions(text, functions, path):
    """Return the differences of the functions of one vehicle as texts."""
    problems = []
    clean = strip_comments(text)
    for name, expected in functions.items():
        have = normal(function_body(clean, name))
        want = normal(expected)
        if have == want:
            continue
        less = [line for line in want if line not in have]
        more = [line for line in have if line not in want]
        problems.append(f"{path}: {name}() is different. Absent: {less}. New: {more}. (If both are empty, the sequence is)")
    return problems


def compare_numbers(text, numbers, path):
    """Return the differences of the mode numbers of one vehicle as texts."""
    match = re.search(r"\benum\s+(?:class\s+)?Number\b[^{;]*\{(.*?)\}", strip_comments(text), re.S)
    if match is None:
        raise ReadError(f"{path}: no enum Number")
    have = {name: int(value) for name, value in re.findall(r"\b(\w+)\s*=\s*(\d+)", match.group(1))}
    return [f"{path}: the mode {name} has the number {have.get(name)}, it must be {number}"
            for name, number in numbers.items() if have.get(name) != number]


def self_test():
    """The script must see each kind of difference. Return the failures."""
    functions = {"companion_safety_mode": safety_modes("    case A:\n#if QUAD\n    case B:\n#endif")}
    good = ("bool X::companion_safety_mode(uint8_t mode) const\n{" + functions["companion_safety_mode"] + "}\n")
    checks = [
        ("no difference", good, 0),
        ("a comment and spaces", good.replace("case A:", "case  A:   // the first"), 0),
        ("a mode is absent", good.replace("    case A:\n", ""), 1),
        ("a new mode", good.replace("case A:", "case A:\n    case C:"), 1),
        ("a different build condition", good.replace("#if QUAD", "#if OTHER"), 1),
        ("no build condition", good.replace("#if QUAD\n", "").replace("#endif\n", ""), 1),
        ("each mode", good.replace("return false", "return true"), 1),
    ]
    enum = "enum Number : uint8_t {\n A = 1, // B = 7\n B = 2,\n#if C\n C = 3,\n#endif\n};\n"
    numbers = {"A": 1, "B": 2, "C": 3}
    results = [(name, compare_functions(text, functions, "sample"), want) for name, text, want in checks]
    results += [
        ("the numbers agree", compare_numbers(enum, numbers, "sample"), 0),
        ("a different number", compare_numbers(enum.replace("B = 2", "B = 4"), numbers, "sample"), 1),
        ("no number", compare_numbers(enum.replace(" C = 3,\n", ""), numbers, "sample"), 1),
    ]
    failures = 0
    for name, problems, want in results:
        good_result = len(problems) == want
        print(f"{'ok        ' if good_result else 'DIFFERENCE'} {name}: {problems}")
        failures += not good_result
    return failures


def main():
    if self_test():
        print("vortex_check_companion_modes: the self test failed", file=sys.stderr)
        return 2
    if "--self-test" in sys.argv[1:]:
        return 0
    problems = []
    try:
        for path, (numbers, functions) in EXPECTED.items():
            problems += compare_functions(read(path), functions, path)
            enum = path.split("/")[0] + "/mode.h"
            problems += compare_numbers(read(enum), numbers, enum)
            print(f"{path}: {len(functions)} functions, {len(numbers)} mode numbers")
    except ReadError as error:
        print(f"vortex_check_companion_modes: {error}", file=sys.stderr)
        return 2
    for problem in problems:
        print(f"ERROR: {problem}")
    print(f"{len(problems)} difference(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
