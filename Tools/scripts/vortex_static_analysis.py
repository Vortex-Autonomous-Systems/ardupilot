#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: static analysis of the code that differs from Copter-4.7.3.

Three tools read each changed C++ file of the vehicles and the libraries:

  gcc         the compiler of the build, with -Wall -Wextra and more
              warnings, at -O2
  clang-tidy  the groups bugprone, cert and concurrency. No style check
  cppcheck    the groups warning and portability

A finding counts if it is in a new file, or on a line that Vortex changed in
an upstream file. The tools also see the other upstream code, but the fleet
does not change it, so its findings do not count.

The pass condition is zero findings. A finding that is not a fault goes into
Tools/scripts/vortex_suppressions/static.txt, with its reason. An entry that
no finding uses is an error, so the list stays short.

    ./waf configure --board sitl --debug --enable-DDS
    ./waf copter plane rover
    Tools/scripts/vortex_static_analysis.py
    Tools/scripts/vortex_static_analysis.py --self-test

The build must exist: the tool uses its compile_commands.json and its
generated headers. The tool prints each finding on one line that starts with
"FINDING". The lines with "SUPPRESS" have the form of the suppression file.

Exit status 0: no finding. 1: findings. 2: the tool cannot run.
"""

import argparse
import collections
import concurrent.futures
import json
import os
import re
import subprocess
import sys
import tempfile

from vortex_ci_common import ROOT, UPSTREAM_BASE, CheckError, add_to_summary, git, load_suppressions

# the flown code. The tests have their own proof, and the simulation files
# are not in the image of an aircraft (vortex_check_sim_only.sh proves it)
FLOWN = re.compile(r"^(?:ArduCopter|ArduPlane|Rover|libraries)/")
NOT_FLOWN = re.compile(r"/tests/|/examples/|/SITL/|SITL")

GCC_FLAGS = ["-O2", "-Wall", "-Wextra", "-Wduplicated-cond", "-Wlogical-op", "-Wno-error"]

# the checks that do not operate for this code. The other checks of the
# three groups are on
TIDY_OFF = {
    "bugprone-easily-swappable-parameters": "each function with two numbers gives a finding",
    "bugprone-narrowing-conversions": "ArduPilot mixes float and integer types. The compiler checks the constants",
    "bugprone-implicit-widening-of-multiplication-result": "it is noise for the time and size calculations of a 32 bit target",
    "bugprone-branch-clone": "the rule tables have cases with the same result, by design",
    "bugprone-macro-parentheses": "a style check of the upstream macros",
    "bugprone-reserved-identifier": "upstream names",
    "cert-dcl37-c": "an alias of bugprone-reserved-identifier",
    "cert-dcl51-cpp": "an alias of bugprone-reserved-identifier",
    "cert-dcl50-cpp": "the text functions of ArduPilot use a variable argument list",
    "cert-err58-cpp": "the build has no exceptions (-fno-exceptions)",
    "cert-dcl16-c": "a style check of the suffix of a number",
    "cert-msc32-c": "the random functions of the C library are not used for security",
    "cert-msc51-cpp": "an alias of cert-msc32-c",
}
TIDY_CHECKS = "-*,bugprone-*,cert-*,concurrency-*," + ",".join("-" + name for name in sorted(TIDY_OFF))

# the arguments of the compile command that clang-tidy also gets. The other
# arguments are optimization and warning flags of gcc
KEEP_FOR_CLANG = re.compile(r"^-(?:I|D|U|std=|isystem|include$)|^-f(?:no-)?(?:exceptions|rtti|signed-char)$")

CPPCHECK_FLAGS = [
    "--enable=warning,portability",
    "--language=c++",
    "--std=c++11",
    "--quiet",
    "--max-configs=12",
    "--suppress=missingInclude",
    "--suppress=missingIncludeSystem",
    "--template={file}:{line}:{column}: {severity}: {message} [{id}]",
]
# cppcheck does not read the headers of the other libraries. These macros
# are not C++ without their definition
CPPCHECK_MACROS = """
#define FALLTHROUGH
#define CLASS_NO_COPY(c) c(const c &) = delete
#define CLASS_NO_MOVE(c) c(c &&) = delete
#define PACKED
#define WARN_IF_UNUSED
#define NOINLINE
#define __INITFUNC__
#define FMT_PRINTF(a, b)
#define WITH_SEMAPHORE(s) (void)(s)
#define UNUSED_RESULT(e) (void)(e)
#define IGNORE_RETURN(e) (void)(e)
"""

CPPCHECK_STOPS = ("syntaxError", "unknownMacro", "internalAstError", "internalError", "cppcheckError")

FINDING = re.compile(r"^(?P<path>[^\s:][^:]*):(?P<line>\d+):(?:(?P<column>\d+):)? "
                     r"(?:fatal )?(?P<kind>warning|error|portability|style|performance|information): "
                     r"(?P<text>.*?)(?: \[(?P<id>[^\]\s]+)\])?$")

Finding = collections.namedtuple("Finding", "tool id path line text")


def changed_lines(diff):
    """The new line numbers of each file in a "git diff -U0" text."""
    lines = {}
    path = None
    for line in diff.splitlines():
        if line.startswith("+++ "):
            path = line[6:] if line.startswith("+++ b/") else None
        match = re.match(r"^@@ -\S+ \+(\d+)(?:,(\d+))? @@", line)
        if match and path:
            first, count = int(match.group(1)), int(match.group(2) or 1)
            lines.setdefault(path, set()).update(range(first, first + count))
    return lines


def vortex_code(base):
    """Return (the changed lines of each file, the files to analyse)."""
    lines = changed_lines(git("diff", "-U0", "--no-renames", "--no-ext-diff", base, "--", "*.cpp", "*.h"))
    lines = {path: numbers for path, numbers in lines.items() if FLOWN.match(path) and not NOT_FLOWN.search(path)}
    files = sorted(path for path in lines if path.endswith(".cpp"))
    if not files:
        raise CheckError(f"no C++ file differs from {base}")
    return lines, files


def parse(tool, output, directory):
    """The findings in the output of a tool."""
    found = []
    for line in output.splitlines():
        match = FINDING.match(line)
        if not match:
            continue
        path = os.path.relpath(os.path.join(directory, match.group("path")), ROOT).replace(os.sep, "/")
        name = (match.group("id") or match.group("kind")).split(",")[0]
        name = re.sub(r"^-W(?:error=)?", "-W", name)
        found.append(Finding(tool, name, path, int(match.group("line")), match.group("text")))
    return found


def compile_command(entry):
    """The arguments of one entry of compile_commands.json, with no output."""
    args = list(entry["arguments"])
    result = []
    skip = False
    for arg in args:
        if skip:
            skip = False
        elif arg == "-o":
            skip = True
        elif arg != "-c" and not (arg.startswith("-o") and arg.endswith(".o")):
            result.append(arg)
    return result


def clang_arguments(command):
    result = []
    take = False
    for arg in command[1:]:
        if take or KEEP_FOR_CLANG.match(arg):
            result.append(arg)
        take = not take and arg in ("-I", "-D", "-U", "-isystem", "-include")
    return result + ["-cl-single-precision-constant", "-Wno-everything"]


def run(command, directory):
    result = subprocess.run(command, cwd=directory, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            encoding="utf-8", errors="replace")
    return result.returncode, result.stdout


def run_gcc(path, entry):
    command = compile_command(entry)
    code, output = run(command + GCC_FLAGS + ["-c", "-o", os.devnull], entry["directory"])
    found = parse("gcc", output, entry["directory"])
    if code != 0 and not found:
        raise CheckError(f"gcc failed for {path}: {output[-2000:]}")
    return found


def run_clang_tidy(tool, path, entry):
    source = os.path.join(ROOT, path)
    code, output = run([tool, source, "--quiet", "--checks=" + TIDY_CHECKS, "--warnings-as-errors=",
                        "--header-filter=.*/(ArduCopter|ArduPlane|Rover|libraries)/.*", "--"] +
                       clang_arguments(compile_command(entry)), entry["directory"])
    found = parse("clang-tidy", output, entry["directory"])
    errors = [item for item in found if item.id == "clang-diagnostic-error"]
    if errors or (code != 0 and not found):
        # a file that clang cannot read is not analysed: this always counts
        text = errors[0].text if errors else output[-500:].replace("\n", " ")
        where = f"{errors[0].path}:{errors[0].line}: " if errors else ""
        return found + [Finding("clang-tidy", "not-analysed", path, 0, where + text)]
    return found


def run_cppcheck(tool, path, macros):
    code, output = run([tool] + CPPCHECK_FLAGS + ["--include=" + macros, path], ROOT)
    found = parse("cppcheck", output, ROOT)
    if code != 0 and not found:
        raise CheckError(f"cppcheck failed for {path}: {output[-2000:]}")
    # cppcheck stops at these errors: the file is not analysed
    return found + [Finding("cppcheck", "not-analysed", path, 0, f"{item.id} in line {item.line}: {item.text}")
                    for item in found if item.id in CPPCHECK_STOPS]


def counts(finding, lines):
    """True for a finding on a line of Vortex, or a file with no analysis."""
    if finding.line == 0:
        return True
    return finding.line in lines.get(finding.path, ())


def entry_text(finding):
    return f"{finding.tool}:{finding.id}:{finding.path}"


def split_suppressed(findings, entries):
    """Return (the findings that count, the entries that no finding uses)."""
    used = set()
    left = []
    for finding in findings:
        for entry, _ in entries:
            head, _, text = entry.partition(" ")
            if head == entry_text(finding) and text.strip() in finding.text:
                used.add(entry)
                break
        else:
            left.append(finding)
    return left, [entry for entry, _ in entries if entry not in used]


def analyse(args):
    lines, files = vortex_code(args.base)
    database = {}
    path = os.path.join(ROOT, args.build_dir, "compile_commands.json")
    try:
        with open(path, encoding="utf-8") as fh:
            for entry in json.load(fh):
                name = os.path.relpath(os.path.join(entry["directory"], entry["file"]), ROOT).replace(os.sep, "/")
                database[name] = entry
    except (OSError, ValueError) as error:
        raise CheckError(f"no compile commands: {error}. Build Copter, Plane and Rover first") from None

    findings = [Finding("build", "not-in-the-build", name, 0, "the build does not compile this file, thus no tool read it")
                for name in files if name not in database]
    analysed = [name for name in files if name in database]
    with tempfile.TemporaryDirectory() as folder:
        macros = os.path.join(folder, "macros.h")
        with open(macros, "w", encoding="utf-8") as fh:
            fh.write(CPPCHECK_MACROS)
        with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
            work = []
            for name in analysed:
                work.append(pool.submit(run_gcc, name, database[name]))
                work.append(pool.submit(run_clang_tidy, args.clang_tidy, name, database[name]))
            for name in files:
                work.append(pool.submit(run_cppcheck, args.cppcheck, name, macros))
            for item in work:
                findings += item.result()

    everything = set(findings)
    ours = sorted(finding for finding in everything if counts(finding, lines))
    entries = load_suppressions("static.txt")
    left, unused = split_suppressed(ours, entries)

    print(f"{len(files)} files, {sum(len(numbers) for numbers in lines.values())} changed lines")
    print(f"{len(everything)} findings of the tools, {len(ours)} in the Vortex code, {len(ours) - len(left)} suppressed")
    for finding in left:
        print(f"FINDING {finding.tool} {finding.path}:{finding.line}: [{finding.id}] {finding.text}")
    for text in sorted(set(entry_text(finding) for finding in left)):
        print(f"SUPPRESS {text}")
    add_to_summary(f"### Static analysis: {len(files)} files, {len(left)} finding(s), {len(ours) - len(left)} suppressed\n")
    if left:
        add_to_summary("| Tool and check | Findings |\n|---|---|")
        for (tool, name), count in collections.Counter((item.tool, item.id) for item in left).most_common():
            add_to_summary(f"| {tool} {name} | {count} |")
        summary = "\n".join(f"{item.path}:{item.line}: [{item.tool} {item.id}] {item.text}" for item in left)
        # the limit of a summary is 1 MiB. The log has each finding
        add_to_summary("\n```\n" + summary[:500000] + "\n```")
    for entry in unused:
        add_to_summary(f"- The suppression `{entry}` has no finding. Remove it.")
    if left or unused:
        print(f"::error::static analysis: {len(left)} finding(s), {len(unused)} suppression(s) with no finding")
        return 1
    return 0


def self_test():
    problems = []

    def expect(name, got, want):
        print(f"{'ok        ' if got == want else 'DIFFERENCE'} {name}")
        if got != want:
            problems.append(name)
            print(f"    got  {got}\n    want {want}")

    diff = ("--- a/libraries/A/a.cpp\n+++ b/libraries/A/a.cpp\n@@ -1,0 +2,3 @@ x\n+a\n+b\n+c\n@@ -9 +12 @@\n-x\n+y\n"
            "@@ -20,2 +22,0 @@\n-x\n-y\n--- a/old.cpp\n+++ /dev/null\n@@ -1,3 +0,0 @@\n")
    lines = changed_lines(diff)
    expect("the changed lines of a diff", lines, {"libraries/A/a.cpp": {2, 3, 4, 12}})
    directory = os.path.join(ROOT, "build", "sitl")
    output = ("../../libraries/A/a.cpp: In function 'int f()':\n"
              "../../libraries/A/a.cpp:3:9: warning: unused variable 'x' [-Wunused-variable]\n"
              "../../libraries/A/a.cpp:9:9: error: bad [-Werror=format]\n"
              "../../libraries/A/a.cpp:4:1: warning: text with [brackets] in it [bugprone-x,cert-y]\n")
    found = parse("gcc", output, directory)
    expect("the findings of an output", [(item.id, item.path, item.line) for item in found],
           [("-Wunused-variable", "libraries/A/a.cpp", 3), ("-Wformat", "libraries/A/a.cpp", 9),
            ("bugprone-x", "libraries/A/a.cpp", 4)])
    expect("only the changed lines count", [item.line for item in found if counts(item, lines)], [3, 4])
    left, unused = split_suppressed(found[:1], [("gcc:-Wunused-variable:libraries/A/a.cpp variable 'x'", "r"),
                                                ("gcc:-Wother:libraries/A/a.cpp", "r")])
    expect("a suppression with a text", (left, unused), ([], ["gcc:-Wother:libraries/A/a.cpp"]))
    left, _ = split_suppressed(found[:1], [("gcc:-Wunused-variable:libraries/A/a.cpp variable 'y'", "r")])
    expect("a suppression with a different text", len(left), 1)
    command = ["/usr/lib/ccache/g++", "-O0", "-I/x", "-I", "/y", "-DA=1", "-include", "ap_config.h", "-std=gnu++11",
               "-fsingle-precision-constant", "-Werror=format", "../../a.cpp", "-c", "-o/z/a.cpp.0.o"]
    expect("the compile command with no output", compile_command({"arguments": command}), command[:-2])
    expect("the arguments for clang", clang_arguments(command[:-2])[:-2],
           ["-I/x", "-I", "/y", "-DA=1", "-include", "ap_config.h", "-std=gnu++11"])
    try:
        entries = load_suppressions("static.txt")
        form = re.compile(r"^(?:gcc|clang-tidy|cppcheck|build):[^:\s]+:[^:\s]+( .+)?$")
        bad = [entry for entry, _ in entries if not form.match(entry)]
        expect("the form of the suppression file", bad, [])
    except CheckError as error:
        expect(str(error), 1, 0)
    return 1 if problems else 0


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--base", default=UPSTREAM_BASE, help="the upstream commit (default: the tag Copter-4.7.3)")
    parser.add_argument("--build-dir", default="build/sitl")
    parser.add_argument("--clang-tidy", default="clang-tidy-14")
    parser.add_argument("--cppcheck", default="cppcheck")
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--list-files", action="store_true", help="print the files, then stop")
    args = parser.parse_args()
    if args.self_test:
        return self_test()
    try:
        if args.list_files:
            print("\n".join(vortex_code(args.base)[1]))
            return 0
        return analyse(args)
    except (CheckError, OSError) as error:
        print(f"::error::vortex_static_analysis: {error}")
        return 2


if __name__ == "__main__":
    sys.exit(main())
