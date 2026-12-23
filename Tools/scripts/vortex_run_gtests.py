#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: run the GTests of a waf build, also with the sanitizers.

    ./waf configure --board sitl --debug --asan --ubsan
    ./waf tests
    Tools/scripts/vortex_run_gtests.py --sanitizers address,undefined

The tool finds the tests by a pattern (libraries/*/tests/*.cpp), so a new
test needs no change here. These are errors:

  - a test that fails, or that gives no result in the time limit;
  - a test source that has no binary in the build, thus does not run;
  - a binary that runs no test;
  - each report of a sanitizer, also from a child process of a death test,
    and also when the test itself passes;
  - a build that has no code of the sanitizer in it.

Before the tests, the tool compiles small programs with a known fault. The
sanitizer must report each one: this proves that a report stops the job.

--list-thread-tests prints the waf targets of the tests that start a thread.
The thread sanitizer runs only these.

The reports that are permitted are in Tools/scripts/vortex_suppressions.
Leaks are not reported: the firmware frees none of its objects.
"""

import argparse
import collections
import glob
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time

from vortex_ci_common import ROOT, CheckError, add_to_summary, gtest_sources, load_suppressions, read_text

# the tests that a SITL build does not have, with the reason
NOT_IN_SITL = {
    r"^libraries/AP_HAL_(?!SITL/)[^/]+/": "a test of a different HAL",
}
# the tests that only a build with --enable-DDS has
ONLY_WITH_DDS = {
    r"^libraries/AP_DDS/": "it can need the generated DDS types",
}
THREAD_START = re.compile(r"\bstd::j?thread\b|\bstd::async\b|\bpthread_create\b")

# for each sanitizer: the compile flag, a symbol of an instrumented object,
# and the start of a report
SANITIZERS = {
    "address": ("address", "__asan_report_(?:load|store)", re.compile(r"ERROR: AddressSanitizer: .*")),
    "undefined": ("undefined,float-cast-overflow", "__ubsan_handle_", re.compile(r"\S+: runtime error: .*")),
    "thread": ("thread", "__tsan_(?:read|write)", re.compile(r"WARNING: ThreadSanitizer: .*|FATAL: ThreadSanitizer: .*")),
}
OTHER_REPORT = re.compile(r"(?:ERROR|FATAL): \w+Sanitizer.*")

CONTROLS = {
    "address": """
#include <stdlib.h>
int main(int argc, char **argv) { char *p = (char *)malloc(8); p[0] = 1; free(p); return p[argc - 1]; }
""",
    "undefined": """
#include <limits.h>
int main(int argc, char **argv) { volatile int v = INT_MAX; v = v + argc; return 0; }
""",
    "thread": """
#include <pthread.h>
static int value;
static void *add(void *) { for (int i = 0; i < 100000; i++) { value++; } return nullptr; }
int main() { pthread_t t; pthread_create(&t, nullptr, add, nullptr); add(nullptr); pthread_join(t, nullptr); return 0; }
""",
}


def matches(path, patterns):
    return any(re.search(pattern, path) for pattern in patterns)


def environment(out, name, suppressions):
    """The options of the sanitizers. The reports go to files, so that the
    report of a child process is not lost. The two runtimes of gcc must not
    write the same file."""
    env = dict(os.environ)

    def options(kind, *more):
        return ":".join([f"log_path={os.path.join(out, name)}.{kind}"] + list(more))

    # the memory of "new" is zero in ArduPilot (AP_Common/c++.cpp). One test
    # checks this with the "new" of the sanitizer
    env["ASAN_OPTIONS"] = options("asan", "detect_leaks=0", "detect_stack_use_after_return=1", "malloc_fill_byte=0")
    env["UBSAN_OPTIONS"] = options("ubsan", "halt_on_error=0", "print_stacktrace=1",
                                   f"suppressions={suppressions['undefined']}")
    env["TSAN_OPTIONS"] = options("tsan", "halt_on_error=0", "second_deadlock_stack=1",
                                  f"suppressions={suppressions['thread']}")
    # clang needs llvm-symbolizer for the source lines
    env["PATH"] = os.pathsep.join([env["PATH"]] + sorted(glob.glob("/usr/lib/llvm-*/bin")))
    # the hook in AP_HAL_SITL/Scheduler.cpp writes a second log
    env["UBSAN_LOG_PATH"] = os.devnull
    return env


def run(command, out, name, suppressions, timeout):
    """Run one program. Return (exit code or None, output, reports, seconds)."""
    for old in glob.glob(os.path.join(glob.escape(out), name + ".*san.*")):
        os.unlink(old)
    start = time.monotonic()
    try:
        result = subprocess.run(command, cwd=ROOT, env=environment(out, name, suppressions), stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, timeout=timeout)
        code, output = result.returncode, result.stdout
    except subprocess.TimeoutExpired as error:
        code, output = None, error.stdout or b""
    seconds = time.monotonic() - start
    output = output.decode("utf-8", errors="replace")
    texts = [output]
    for path in sorted(glob.glob(os.path.join(glob.escape(out), name + ".*san.*"))):
        with open(path, encoding="utf-8", errors="replace") as fh:
            texts.append(fh.read())
    reports = []
    for text in texts:
        for line in text.splitlines():
            found = None
            for _, _, pattern in SANITIZERS.values():
                found = found or pattern.search(line)
            found = found or OTHER_REPORT.search(line)
            if found:
                reports.append(re.sub(r"0x[0-9a-f]+|==\d+==|\(pid=\d+\)", "", found.group(0)).strip())
    return code, output, reports, seconds, texts[1:]


def check_controls(sanitizers, compiler, out, suppressions):
    """Each sanitizer must report its known fault."""
    with tempfile.TemporaryDirectory() as folder:
        for sanitizer in sanitizers:
            source = os.path.join(folder, sanitizer + ".cpp")
            binary = os.path.join(folder, sanitizer)
            with open(source, "w", encoding="utf-8") as fh:
                fh.write(CONTROLS[sanitizer])
            flags = ["-g", "-O0", f"-fsanitize={SANITIZERS[sanitizer][0]}", "-pthread"]
            subprocess.run([compiler] + flags + [source, "-o", binary], check=True)
            _, output, reports, _, _ = run([binary], out, "control_" + sanitizer, suppressions, 60)
            if not any(SANITIZERS[sanitizer][2].search(report) for report in reports):
                raise CheckError(f"the control program for '{sanitizer}' gave no report. Output: {output}")
            if "FATAL" in " ".join(reports):
                raise CheckError(f"the sanitizer '{sanitizer}' does not operate on this computer: {reports}")
            print(f"control program for '{sanitizer}': {reports[0]}")


def check_instrumented(build_dir, sanitizers):
    """The objects of the build must have calls of each sanitizer. The
    binaries always have its runtime library, thus they prove nothing."""
    objects = glob.glob(os.path.join(build_dir, "libraries", "AP_ExternalControl", "*.o"))
    if not objects:
        raise CheckError(f"{build_dir} has no object of AP_ExternalControl")
    symbols = subprocess.run(["nm"] + objects, stdout=subprocess.PIPE, text=True, check=True).stdout
    for sanitizer in sanitizers:
        if not re.search(SANITIZERS[sanitizer][1], symbols):
            raise CheckError(f"the build has no code of the sanitizer '{sanitizer}'")


def write_suppressions(out):
    """Check the reasons, and give the entries to the sanitizers."""
    paths = {}
    for sanitizer, name in (("undefined", "ubsan.txt"), ("thread", "tsan.txt")):
        entries = load_suppressions(name)
        paths[sanitizer] = os.path.join(out, name)
        with open(paths[sanitizer], "w", encoding="utf-8") as fh:
            fh.writelines(entry + "\n" for entry, _ in entries)
        for entry, reason in entries:
            print(f"suppression ({sanitizer}): {entry}: {reason}")
    return paths


def thread_tests(sources):
    return [path for path in sources if THREAD_START.search(read_text(path)) and not matches(path, NOT_IN_SITL)]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--build-dir", default="build/sitl")
    parser.add_argument("--sanitizers", default="", help="address, undefined or thread, with commas between them")
    parser.add_argument("--dds", action="store_true", help="the build has --enable-DDS: each DDS test must have a binary")
    parser.add_argument("--threads-only", action="store_true", help="run only the tests that start a thread")
    parser.add_argument("--list-thread-tests", action="store_true", help="print the waf targets of these tests")
    parser.add_argument("--out", default="/tmp/buildlogs/gtests", help="the directory for the outputs")
    parser.add_argument("--timeout", type=int, default=600, help="the time limit of one binary in seconds")
    args = parser.parse_args()

    try:
        sanitizers = [name for name in args.sanitizers.split(",") if name]
        if set(sanitizers) - set(SANITIZERS):
            raise CheckError(f"--sanitizers: permitted are {', '.join(SANITIZERS)}")
        sources = gtest_sources()
        if args.list_thread_tests or args.threads_only:
            sources = thread_tests(sources)
            if not sources:
                raise CheckError("no GTest starts a thread. The thread sanitizer has nothing to examine")
        if args.list_thread_tests:
            print(",".join("tests/" + os.path.basename(path)[:-4] for path in sources))
            return 0

        shutil.rmtree(args.out, ignore_errors=True)
        os.makedirs(args.out)
        suppressions = write_suppressions(args.out)
        if sanitizers:
            check_instrumented(os.path.join(ROOT, args.build_dir), sanitizers)
        check_controls(sanitizers, os.environ.get("CXX", "g++"), args.out, suppressions)

        problems = []
        rows = []
        all_reports = collections.Counter()
        seen = set()
        for source in sources:
            name = os.path.basename(source)[:-4]
            binary = os.path.join(ROOT, args.build_dir, "tests", name)
            if name in seen:
                problems.append(f"{source}: two tests have the name {name}. The build keeps only one of them")
            seen.add(name)
            if not os.path.exists(binary):
                if matches(source, NOT_IN_SITL) or (not args.dds and matches(source, ONLY_WITH_DDS)):
                    print(f"not in this build: {source}")
                else:
                    problems.append(f"{source}: the build has no binary for it. The test does not run")
                continue
            code, output, reports, seconds, texts = run([binary], args.out, name, suppressions, args.timeout)
            with open(os.path.join(args.out, name + ".txt"), "w", encoding="utf-8") as fh:
                fh.write(output)
            passed = re.search(r"^\[  PASSED  \] (\d+) tests?\.", output, re.M)
            count = int(passed.group(1)) if passed else 0
            all_reports.update(reports)
            bad = []
            if code is None:
                bad.append(f"no result in {args.timeout} s")
            elif code != 0:
                bad.append(f"exit code {code}")
            elif count == 0:
                bad.append("the binary ran no test")
            if reports:
                bad.append(f"{len(reports)} sanitizer report(s)")
            result = ", ".join(bad) or "ok"
            print(f"{name}: {count} tests, {seconds:.1f} s: {result}", flush=True)
            rows.append((name, count, seconds, result))
            if bad:
                problems.append(f"{source}: {result}")
                print(f"::group::output of {name}")
                print("\n".join([output[-20000:]] + [text[:20000] for text in texts]))
                print("::endgroup::", flush=True)
        if not rows:
            raise CheckError("no test ran")
    except (CheckError, subprocess.CalledProcessError) as error:
        print(f"::error::vortex_run_gtests: {error}")
        return 2

    title = " and ".join(sanitizers) or "no sanitizer"
    add_to_summary(f"### GTests ({title}): {len(rows)} binaries, {sum(row[1] for row in rows)} tests, "
                   f"{sum(row[2] for row in rows):.0f} s, {len(problems)} problem(s)")
    for problem in problems:
        add_to_summary(f"- {problem}")
    if all_reports:
        add_to_summary("\nThe sanitizer reports, with the number of each:\n\n```")
        for report, count in all_reports.most_common():
            add_to_summary(f"{count:6} {report}")
        add_to_summary("```")
    if problems:
        print(f"::error::GTests ({title}): {len(problems)} problem(s)")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
