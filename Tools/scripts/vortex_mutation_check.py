#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Vortex: prove that the GTests see a change of a safety rule.

A test that passes proves little if it also passes with a wrong rule. This
tool makes one wrong rule at a time (a mutant), builds only the tests of that
rule and runs them. One test must fail: the mutant is then "killed". A mutant
that no test sees "survived", and that is an error.

The file vortex_mutants.json has two kinds of mutants:

  mutants   one change of one text in one file. The old text must be in the
            file exactly one time. Else the rule changed, and a person must
            examine the entry: this is an error, not a skip.
  tables    a table of permitted or refused items in the C++ code, between
            the two comment lines

                // VORTEX-TABLE-BEGIN <name>
                // VORTEX-TABLE-END <name>

            The tool makes one mutant for each row: it removes the row. Each
            row is one line that ends with a comma or a colon (a row of an
            array, or a "case" label). Comment lines, empty lines and
            preprocessor lines are not rows. The tool finds each table by
            its comments: a new table needs no entry in the file.

The tests of a mutant are <directory of the file>/tests/*.cpp, or the
patterns in the entry.

A header of a library is in many objects, and a change of it compiles them
all again. If a test uses only the header itself, the entry can have
"in_test": true. The tool then writes the wrong rule into a copy of the
header, and only the test includes the copy. A test that gets the header two
times does not compile: the mutant is then INVALID.

    Tools/scripts/vortex_mutation_check.py --self-test   no build
    Tools/scripts/vortex_mutation_check.py --check       no build: is each
                                                         entry correct?
    Tools/scripts/vortex_mutation_check.py --list
    Tools/scripts/vortex_mutation_check.py --configure
    Tools/scripts/vortex_mutation_check.py --only <part of an id>

These are errors: a mutant that survives, a mutant that does not compile, a
test that fails without a mutant, and a mutant that did not run in the time
limit. The tool writes the original file again after each mutant, also after
an error or a stop signal. It does not start when a file has a change that is
not committed.

Exit status 0: each mutant is killed. 1: an error above. 2: the entries are
not correct, or the tool cannot run.
"""

import argparse
import collections
import fnmatch
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time

from vortex_ci_common import FLEET_BRANCH, GTEST_SOURCE, ROOT, CheckError, add_to_summary, git, gtest_sources, tracked_files

DATA = "Tools/scripts/vortex_mutants.json"
# a change of one of these files changes the check itself
TOOL_FILES = (DATA, "Tools/scripts/vortex_mutation_check.py", "Tools/scripts/vortex_ci_common.py")
MARKER = re.compile(r"^[ \t]*//[ \t]*VORTEX-TABLE-(BEGIN|END)[ \t]+(\S+)[ \t]*$")
TABLE_NAME = re.compile(r"^[a-z0-9][a-z0-9_-]*$")
CODE_FILE = re.compile(r"\.(?:cpp|h)$")
NAME = re.compile(r"\b[A-Za-z_]\w*")
NOT_CODE = re.compile(r'//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\\n])*"', re.S)
LOCAL = re.compile(r"^( {4,})(?:const |static )*(?:bool|int|char|float|double|size_t|auto|u?int\d+_t) ?[&*]?(\w+)(?: = |;)")

# old and new are the complete texts of the file with LF line ends. If in_test
# is true, new is the text of the copy of the header that the tests include
Mutant = collections.namedtuple("Mutant", "id file old new tests reason in_test", defaults=(False,))


def read_code(root, path):
    """Return (text with LF line ends, the original bytes)."""
    try:
        with open(os.path.join(root, path), "rb") as fh:
            data = fh.read()
    except OSError as error:
        raise CheckError(f"cannot read {path}: {error}") from None
    return data.decode("utf-8", errors="surrogateescape").replace("\r\n", "\n"), data


def write_code(root, path, text, original):
    """Write a text with the line ends of the original file."""
    if original is not None and b"\r\n" in original:
        text = text.replace("\n", "\r\n")
    with open(os.path.join(root, path), "wb") as fh:
        fh.write(text.encode("utf-8", errors="surrogateescape"))


def include_line(path):
    """The line with which a test includes a header of a library."""
    return f"#include <{path.split('/', 1)[1]}>\n"


def copy_path(path):
    """The copy of a header for a mutant with in_test. It is in the same
    directory: the header can include its neighbours."""
    folder, name = os.path.split(path)
    return f"{folder}/vortex_mutant_{name}"


def changes_of(root, mutant):
    """Return a dict: path -> (the text of the mutant, the original bytes or
    None for a file that does not exist)."""
    text, original = read_code(root, mutant.file)
    if text != mutant.old:
        raise CheckError(f"{mutant.file} changed while the tool operates")
    if not mutant.in_test:
        return {mutant.file: (mutant.new, original)}
    copy = copy_path(mutant.file)
    if os.path.exists(os.path.join(root, copy)):
        raise CheckError(f"{copy} exists. Remove it")
    changes = {copy: (mutant.new, None)}
    for test in mutant.tests:
        text, original = read_code(root, test)
        changes[test] = (text.replace(include_line(mutant.file), include_line(copy)), original)
    return changes


def restore(root, changes):
    for path, (_, original) in changes.items():
        full = os.path.join(root, path)
        if original is not None:
            with open(full, "wb") as fh:
                fh.write(original)
        elif os.path.exists(full):
            os.remove(full)


def row_text(line):
    """The code of a table row, without its comment."""
    return re.sub(r"\s*//.*$|\s*/\*.*?\*/\s*$", "", line).strip()


def find_tables(root, files):
    """Return a dict: table name -> (file, list of (line index, row text))."""
    tables = {}
    problems = []
    for path in files:
        if not CODE_FILE.search(path) or GTEST_SOURCE.match(path):
            continue
        text, _ = read_code(root, path)
        if "VORTEX-TABLE-" not in text:
            continue
        name = None
        rows = []
        in_comment = False
        for index, line in enumerate(text.split("\n")):
            where = f"{path}:{index + 1}"
            marker = MARKER.match(line)
            if marker:
                kind, found = marker.groups()
                if not TABLE_NAME.match(found):
                    problems.append(f"{where}: the table name '{found}' must have only small letters, digits, - and _")
                if kind == "BEGIN":
                    if name is not None:
                        problems.append(f"{where}: the table {name} has no end before this line")
                    if found in tables:
                        problems.append(f"{where}: the table name {found} is used two times")
                    name, rows = found, []
                elif name != found:
                    problems.append(f"{where}: the end of the table {found} has no start")
                    name = None
                else:
                    if not rows:
                        problems.append(f"{where}: the table {name} has no row")
                    tables[name] = (path, rows)
                    name = None
                continue
            if re.match(r"^\s*//\s*VORTEX-TABLE", line):
                problems.append(f"{where}: this is not a correct table comment")
                continue
            if name is None:
                continue
            stripped = line.strip()
            if in_comment:
                in_comment = "*/" not in stripped
                continue
            if stripped.startswith("/*") and "*/" not in stripped:
                in_comment = True
                continue
            row = row_text(line)
            if not row or row.startswith("#"):
                continue
            if not row.endswith((",", ":")):
                problems.append(f"{where}: a row must be one line that ends with a comma or a colon: {row}")
                continue
            rows.append((index, row))
        if name is not None:
            problems.append(f"{path}: the table {name} has no end")
    if problems:
        raise CheckError("\n".join(problems))
    return tables


def join_lines(value):
    return "\n".join(value) if isinstance(value, list) else value


def code_only(text):
    """The text with no comments and no strings. The lines stay."""
    return NOT_CODE.sub(lambda match: "\n" * match.group().count("\n"), text)


def unused_locals(text, wanted):
    """The local variables of a simple type that have no use after their line.
    Only the names in wanted are examined."""
    lines = code_only(text).split("\n")
    names = set()
    for index, line in enumerate(lines):
        match = LOCAL.match(line)
        if not match:
            continue
        indent, name = match.groups()
        if name not in wanted:
            continue
        use = re.compile(rf"\b{name}\b")
        for later in lines[index + 1:]:
            if later.strip() and len(later) - len(later.lstrip()) < len(indent):
                names.add((index, name))
                break
            if use.search(later):
                break
    return set(name for (_, name) in names)


def name_problem(text, old, new):
    """Return why the compiler does not accept the names of a mutant, or
    None. It is not a compiler: it finds two usual errors with no build."""
    start = text.index(old)
    end = start + len(old)
    for first, second in ((start - 1, start), (end - 1, end)):
        if 0 <= first and second < len(text) and re.fullmatch(r"\w\w", text[first] + text[second]):
            return "the old text starts or ends in a name"
    removed = set(NAME.findall(code_only(old))) - set(NAME.findall(code_only(new)))
    if not removed:
        return None
    unused = unused_locals(text.replace(old, new), removed) - unused_locals(text, removed)
    if unused:
        return f"no line uses the variable {', '.join(sorted(unused))} of the mutant"
    return None


def names_not_in_code(root, entries):
    """Return a problem for each entry with a name in its new text that no
    source file of the repository has."""
    names = {}
    own_names = {}
    for entry in entries:
        path = entry["file"]
        if path not in own_names:
            own_names[path] = set(NAME.findall(read_code(root, path)[0]))
        for name in set(NAME.findall(code_only(join_lines(entry["new"])))) - own_names[path]:
            names.setdefault(name, []).append(entry["id"])
    problems = []
    for name in sorted(names):
        # git grep stops at the first match
        call = ["git", "-C", root, "grep", "-qwF", "-e", name, "--", "*.h", "*.cpp"]
        code = subprocess.run(call, stdin=subprocess.DEVNULL).returncode
        if code == 1:
            problems.append(f"{', '.join(names[name])}: no source file has the name {name} of the new text")
        elif code != 0:
            raise CheckError(f"git grep for {name} failed with {code}")
    return problems


def load_mutants(root, data, files):
    """Return the mutants of the entries and of the tables. Each problem of
    an entry is an error."""
    problems = []
    mutants = []
    seen = set()
    sources = gtest_sources(files)

    def tests_of(name, path, patterns):
        folder = os.path.dirname(path)
        patterns = patterns or [folder + "/tests/*.cpp"]
        found = []
        for pattern in patterns:
            match = [source for source in sources if fnmatch.fnmatch(source, pattern)]
            if not match:
                problems.append(f"{name}: no GTest has the name {pattern}")
            found += match
        return tuple(sorted(set(found)))

    for entry in data.get("mutants", []):
        name = entry.get("id", "")
        absent = [key for key in ("id", "file", "old", "new", "reason") if key not in entry or entry[key] == ""]
        if [key for key in absent if key != "new"] or "new" not in entry:
            problems.append(f"entry '{name}': {', '.join(absent)} is absent")
            continue
        unknown = set(entry) - {"id", "file", "old", "new", "reason", "tests", "in_test"}
        if unknown:
            problems.append(f"{name}: unknown keys {sorted(unknown)}")
        if name in seen:
            problems.append(f"{name}: the id is used two times")
        seen.add(name)
        old, new = join_lines(entry["old"]), join_lines(entry["new"])
        try:
            text, _ = read_code(root, entry["file"])
        except CheckError as error:
            problems.append(f"{name}: {error}")
            continue
        count = text.count(old)
        if count != 1:
            problems.append(f"{name}: the old text is in {entry['file']} {count} times, 1 is necessary: {old!r}")
            continue
        if old == new:
            problems.append(f"{name}: the new text is the old text")
            continue
        problem = name_problem(text, old, new)
        if problem:
            problems.append(f"{name}: {problem}")
            continue
        tests = tests_of(name, entry["file"], entry.get("tests"))
        in_test = entry.get("in_test", False)
        if in_test:
            line = include_line(entry["file"])
            tests = tuple(test for test in tests if read_code(root, test)[0].count(line) == 1)
            if not entry["file"].endswith(".h") or not tests:
                problems.append(f"{name}: in_test needs a header, and a test with one line {line.strip()}")
                continue
        mutants.append(Mutant(name, entry["file"], text, text.replace(old, new), tests, entry["reason"], in_test))

    try:
        tables = find_tables(root, files)
    except CheckError as error:
        problems.append(str(error))
        tables = {}
    for name in data.get("required_tables", []):
        if name not in tables:
            problems.append(f"the table {name} is in required_tables, but the code does not have it")
    table_tests = data.get("table_tests", {})
    for name in table_tests:
        if name not in tables:
            problems.append(f"table_tests names the table {name}, but the code does not have it")
    skips = {}
    for skip in data.get("skip_rows", []):
        if not skip.get("reason"):
            problems.append(f"skip_rows: {skip} has no reason")
        skips[(skip.get("table"), skip.get("row"))] = False
    for name, (path, rows) in sorted(tables.items()):
        text, _ = read_code(root, path)
        lines = text.split("\n")
        tests = tests_of(f"table {name}", path, table_tests.get(name))
        for index, row in rows:
            if (name, row) in skips:
                skips[(name, row)] = True
                continue
            changed = "\n".join(lines[:index] + lines[index + 1:])
            mutants.append(Mutant(f"table:{name}:{row}", path, text, changed, tests, f"the row {row} is necessary"))
    for (table, row), used in skips.items():
        if not used:
            problems.append(f"skip_rows: the table {table} has no row '{row}'")
    names = [mutant.id for mutant in mutants]
    for name in sorted(set(name for name in names if names.count(name) > 1)):
        problems.append(f"{name}: two rows of the table are the same")
    if problems:
        raise CheckError("\n".join(problems))
    return sorted(mutants, key=lambda mutant: (mutant.file, mutant.tests, mutant.id))


def select_changed(mutants, changed):
    """The mutants whose rule or whose tests can be different: a change in
    the directory of the file (its headers and tests too), or in the tool."""
    if any(path in TOOL_FILES for path in changed):
        return mutants
    folders = set(os.path.dirname(path) for path in changed)

    def concerned(mutant):
        folder = os.path.dirname(mutant.file)
        return any(item == folder or item.startswith(folder + "/") for item in folders) or \
            any(test in changed for test in mutant.tests)

    return [mutant for mutant in mutants if concerned(mutant)]


def comparison_base(before):
    """The commit for "the changed files", or None for the full list.

    On a topic branch it is the merge base with the fleet branch. On the
    fleet branch itself the merge base is the commit itself. Then it is the
    commit before the push, if that commit is an ancestor.
    """
    head = git("rev-parse", "HEAD").strip()
    try:
        base = git("merge-base", "HEAD", f"origin/{FLEET_BRANCH}").strip()
    except CheckError:
        return None
    if base != head:
        return base
    if before and re.match(r"^[0-9a-f]{40}$", before) and set(before) != {"0"}:
        try:
            git("merge-base", "--is-ancestor", before, "HEAD")
        except CheckError:
            return None
        return before if before != head else None
    return None


def take_shard(mutants, shard):
    """Part i of n, in one piece: thus a shard has few files to build."""
    match = re.match(r"^(\d+)/(\d+)$", shard)
    if not match or int(match.group(1)) >= int(match.group(2)):
        raise CheckError(f"--shard {shard}: use <index>/<count>, with the first index 0")
    index, count = int(match.group(1)), int(match.group(2))
    return mutants[len(mutants) * index // count: len(mutants) * (index + 1) // count]


class WafRunner:
    """Build and run the tests with waf."""

    def __init__(self, root, build_dir):
        self.root = root
        self.build_dir = build_dir
        self.env = dict(os.environ)
        # fixed values: the change in the work tree must not change the
        # version header, else each build compiles more files
        self.env.update(GIT_VERSION="abcdef", GIT_VERSION_EXTENDED="0123456789abcdef", GIT_VERSION_INT="15",
                        GIT_VERSION_FULL="0" * 40, GIT_VERSION_DIRTY="1", CHIBIOS_GIT_VERSION="12345667")

    def waf(self, *args):
        result = subprocess.run([sys.executable, "modules/waf/waf-light"] + list(args), cwd=self.root, env=self.env,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                                errors="replace")
        return result.returncode == 0, result.stdout

    def configure(self):
        good, output = self.waf("configure", "--board", "sitl", "--debug", "--enable-DDS", "--no-submodule-update")
        if not good:
            raise CheckError("waf configure failed:\n" + output[-5000:])

    def build(self, tests):
        """Return (True if the build passed, the output)."""
        return self.waf("--targets", ",".join("tests/" + os.path.basename(test)[:-4] for test in tests))

    def run_test(self, test, limit):
        """Return (True if the test passed, a short result, the output)."""
        binary = os.path.join(self.root, self.build_dir, "tests", os.path.basename(test)[:-4])
        try:
            result = subprocess.run([binary], cwd=self.root, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=limit, text=True, encoding="utf-8", errors="replace")
        except subprocess.TimeoutExpired:
            return False, f"no result in {limit:.0f} s", ""
        failed = re.findall(r"^\[  FAILED  \] (\w+\.\w+)", result.stdout, re.M)
        if result.returncode == 0:
            return True, "passed", result.stdout
        return False, failed[0] if failed else f"exit code {result.returncode}", result.stdout


def check_mutants(root, mutants, runner, time_limit=None):
    """Run the mutants. Return (results, problems). A result is (id, kind,
    text, seconds)."""
    problems = []
    results = []
    start = time.monotonic()

    # without a mutant each test must pass. Else a failure proves nothing
    tests = sorted(set(test for mutant in mutants for test in mutant.tests))
    good, output = runner.build(tests)
    if not good:
        raise CheckError("the build without a mutant failed:\n" + output[-5000:])
    limits = {}
    for test in tests:
        begin = time.monotonic()
        good, text, output = runner.run_test(test, 600)
        if not good:
            raise CheckError(f"{test} fails without a mutant ({text}):\n{output[-5000:]}")
        limits[test] = max(60, 10 * (time.monotonic() - begin))
    print(f"without a mutant: {len(tests)} test binaries pass, {time.monotonic() - start:.0f} s", flush=True)

    for mutant in mutants:
        if time_limit is not None and time.monotonic() - start > time_limit:
            results.append((mutant.id, "NOT RUN", "the time limit of the shard", 0))
            problems.append(f"{mutant.id}: NOT RUN: the time limit of the shard. Use more shards")
            continue
        begin = time.monotonic()
        changes = changes_of(root, mutant)
        try:
            for path, (text, original) in changes.items():
                write_code(root, path, text, original)
            good, output = runner.build(mutant.tests)
            if not good:
                kind, detail = "INVALID", "it does not compile, thus it proves nothing"
                print(output[-3000:])
            else:
                kind, detail = "SURVIVED", "no test sees it: " + mutant.reason
                for test in mutant.tests:
                    good, result, _ = runner.run_test(test, limits[test])
                    if not good:
                        kind, detail = "killed", f"{os.path.basename(test)}: {result}"
                        break
        finally:
            restore(root, changes)
        seconds = time.monotonic() - begin
        results.append((mutant.id, kind, detail, seconds))
        print(f"{kind:8} {seconds:5.0f} s  {mutant.id}: {detail}", flush=True)
        if kind != "killed":
            problems.append(f"{mutant.id} ({mutant.file}): {kind}: {detail}")
    return results, problems


# ---------------------------------------------------------------------------
# the self test
# ---------------------------------------------------------------------------

SAMPLE_CPP = """static const char *const names[] = {
    // VORTEX-TABLE-BEGIN names
    // a comment, with a comma,
    "ATC_",      // the first
#if FEATURE
    "PSC_",
#endif
    /* a comment
       of two lines, */
    "FFT_",
    // VORTEX-TABLE-END names
};
bool permitted(int id)
{
    switch (id) {
    // VORTEX-TABLE-BEGIN commands
    case 1:
    case 2:   // two
    // VORTEX-TABLE-END commands
        return true;
    default:
        return false;
    }
}
static constexpr int LIMIT = 10;
"""


class FakeRunner:
    """A build and a test that only read the source."""

    def __init__(self, root, sees, action=None, source="libraries/A/a.cpp"):
        self.root = root
        self.source = source
        self.sees = sees        # the texts that the test needs in the source
        self.action = action    # called in each build after the first one
        self.builds = 0

    def text(self):
        text = read_code(self.root, self.source)[0]
        # a test source: also the headers that it includes
        for name in re.findall(r"^#include <(.*)>$", text, re.M):
            text += read_code(self.root, "libraries/" + name)[0]
        return text

    def build(self, tests):
        self.builds += 1
        if self.action and self.builds > 1:
            self.action()
        return "SYNTAX" not in self.text(), "output"

    def run_test(self, test, limit):
        good = all(item in self.text() for item in self.sees)
        return good, "passed" if good else "A.Test", ""


def self_test():
    failures = []

    def expect(name, got, want):
        good = got == want
        print(f"{'ok        ' if good else 'DIFFERENCE'} {name}")
        if not good:
            failures.append(name)
            print(f"    got  {got!r}\n    want {want!r}")

    def expect_error(name, call, fragment):
        try:
            call()
        except CheckError as error:
            expect(name, fragment in str(error), True)
            if fragment not in str(error):
                print(f"    {error}")
        else:
            expect(name, "no error", fragment)

    files = ["libraries/A/a.cpp", "libraries/A/tests/test_a.cpp", "libraries/B/tests/test_b.cpp"]
    with tempfile.TemporaryDirectory() as root:
        source = os.path.join(root, "libraries", "A", "a.cpp")
        for path in files:
            os.makedirs(os.path.join(root, os.path.dirname(path)), exist_ok=True)
            with open(os.path.join(root, path), "w", encoding="utf-8") as fh:
                fh.write("// a file\n")

        def write(text, line_end="\n"):
            with open(source, "wb") as fh:
                fh.write(text.replace("\n", line_end).encode())

        def raw():
            with open(source, "rb") as fh:
                return fh.read()

        def load(data=None, text=SAMPLE_CPP):
            write(text)
            return load_mutants(root, data or {}, files)

        entry = {"id": "limit", "file": files[0], "old": "LIMIT = 10", "new": "LIMIT = 99", "reason": "a limit"}
        rows = ["table:commands:case 1:", "table:commands:case 2:", 'table:names:"ATC_",', 'table:names:"FFT_",',
                'table:names:"PSC_",']
        mutants = load({"mutants": [entry]})
        expect("the mutants of the entries and of the tables", [mutant.id for mutant in mutants], ["limit"] + rows)
        removed = [mutant for mutant in mutants if mutant.id == rows[1]][0]
        expect("a row mutant removes one line", removed.new, SAMPLE_CPP.replace("    case 2:   // two\n", ""))
        expect("the tests are found by a pattern", mutants[0].tests, ("libraries/A/tests/test_a.cpp",))
        expect("a pattern for the tests", load({"mutants": [dict(entry, tests=["libraries/B/tests/*.cpp"])]})[-1].tests,
               ("libraries/B/tests/test_b.cpp",))
        two_lines = dict(entry, old=["    default:", "        return false;"])
        expect("an old text of two lines", len(load({"mutants": [two_lines]})), 6)

        def bad(**change):
            return lambda: load({"mutants": [dict(entry, **change)]})

        expect_error("an old text that is not found", bad(old="LIMIT = 11"), "0 times")
        expect_error("an old text that is not unique", bad(old="return"), "2 times")
        expect_error("a new text that is the old text", bad(new="LIMIT = 10"), "the new text is the old text")
        expect_error("an entry with no reason", bad(reason=""), "reason is absent")
        expect_error("an old text that starts in a name", bad(old="IMIT = 10", new="IMIT = 99"), "in a name")
        expect_error("an old text that ends in a name", bad(old="LIMIT = 1", new="LIMIT = 9"), "in a name")
        local = "int f(int a)\n{\n    const int b = a;\n    return a + b;\n}\nint b(int a);\n"
        for old, new, problem in (("return a + b;", "return a;", "no line uses the variable b of the mutant"),
                                  ("return a + b;", "return b;", None),
                                  ("return a + b;", "return a;  // b", "no line uses the variable b of the mutant"),
                                  ("const int b = a;", "const int b = 1;", None)):
            expect(f"the local variables of: {new}", name_problem(local, old, new), problem)
        expect_error("a test that does not exist", bad(tests=["libraries/C/tests/*.cpp"]), "no GTest has the name")
        expect_error("a file that does not exist", bad(file="libraries/A/b.cpp"), "cannot read")
        expect_error("an id that is used two times", lambda: load({"mutants": [entry, entry]}), "used two times")
        expect_error("a required table that is absent", lambda: load({"required_tables": ["files"]}), "does not have it")
        no_end = SAMPLE_CPP.replace("// VORTEX-TABLE-END names", "")
        expect_error("a table with no end", lambda: load(text=no_end), "no end")
        expect_error("a table with no row", lambda: load(text="// VORTEX-TABLE-BEGIN x\n// VORTEX-TABLE-END x\n"), "no row")
        start = SAMPLE_CPP + "// VORTEX-TABLE-START x\n"
        expect_error("an incorrect table comment", lambda: load(text=start), "not a correct")
        prose = "/*\n  The lines between VORTEX-TABLE-BEGIN and\n  VORTEX-TABLE-END are rows.\n */\n" + SAMPLE_CPP
        expect("a text that names the comments is not a table", len(load(text=prose)), 5)
        expect_error("a row of two lines", lambda: load(text=SAMPLE_CPP.replace('"FFT_",', '"FFT_"\n,')), "must be one line")
        expect_error("two rows that are the same", lambda: load(text=SAMPLE_CPP.replace("FFT_", "ATC_")), "are the same")
        skip = {"table": "names", "row": '"PSC_",', "reason": "the feature is off"}
        expect("a row that is skipped", len(load({"skip_rows": [skip]})), 4)
        expect_error("a skipped row that is absent", lambda: load({"skip_rows": [dict(skip, row="x,")]}), "has no row")

        data = {"mutants": [entry, dict(entry, id="syntax", new="SYNTAX")]}
        sees = ["LIMIT = 10", '"ATC_"', '"PSC_"', '"FFT_"', "case 1:"]
        for line_end in ("\n", "\r\n"):
            mutants = load(data)
            write(SAMPLE_CPP, line_end)
            before = raw()
            results, problems = check_mutants(root, mutants, FakeRunner(root, sees))
            expect("the results of the mutants", {name: kind for name, kind, _, _ in results},
                   {"limit": "killed", "syntax": "INVALID", rows[0]: "killed", rows[1]: "SURVIVED", rows[2]: "killed",
                    rows[3]: "killed", rows[4]: "killed"})
            expect("a survivor and an invalid mutant are problems", len(problems), 2)
            expect("the file is restored", raw() == before, True)
        mutants = load(data)
        expect_error("a test that fails without a mutant",
                     lambda: check_mutants(root, mutants, FakeRunner(root, ["ABSENT"])), "fails without a mutant")
        _, problems = check_mutants(root, mutants, FakeRunner(root, sees), time_limit=-1)
        expect("the time limit is a problem for each mutant", len(problems), len(mutants))
        for error in (KeyboardInterrupt, OSError):
            def stop():
                raise error()
            try:
                check_mutants(root, mutants, FakeRunner(root, sees, stop))
                expect("the stop goes up", False, True)
            except error:
                expect(f"the file is restored after {error.__name__}", raw() == SAMPLE_CPP.encode(), True)

        # a header: only the test includes the copy with the wrong rule
        header, test = "libraries/A/a.h", "libraries/A/tests/test_a.cpp"
        texts = {header: "int limit = 5;\n", test: "#include <A/a.h>\n// a file\n"}
        for path, text in texts.items():
            with open(os.path.join(root, path), "w", encoding="utf-8", newline="") as fh:
                fh.write(text)
        in_test = dict(entry, file=header, old="limit = 5", new="limit = 6", in_test=True)
        copies = load({"mutants": [in_test, dict(in_test, id="reason", reason="r", new="limit =  5")]}, "// a file\n")
        expect("the tests of a header mutant", [mutant.tests for mutant in copies], [(test,), (test,)])
        for action in (None, lambda: expect("the header stays", read_code(root, header)[0], texts[header])):
            results, _ = check_mutants(root, copies, FakeRunner(root, ["limit = 5"], action, test))
            expect("a header mutant is seen through the copy", [kind for _, kind, _, _ in results], ["killed", "killed"])
        results, _ = check_mutants(root, copies, FakeRunner(root, ["limit ="], None, test))
        expect("a header mutant that no test sees", [kind for _, kind, _, _ in results], ["SURVIVED", "SURVIVED"])
        expect("the test and the header are restored", {path: read_code(root, path)[0] for path in texts}, texts)
        expect("the copy is removed", os.path.exists(os.path.join(root, copy_path(header))), False)
        with open(os.path.join(root, test), "w", encoding="utf-8") as fh:
            fh.write("// a file\n")
        expect_error("a header that no test includes", lambda: load({"mutants": [in_test]}), "in_test needs a header")
        expect_error("in_test for a file that is not a header", bad(in_test=True), "in_test needs a header")

        for count in (1, 2, 3, 20):
            parts = [take_shard(mutants, f"{index}/{count}") for index in range(count)]
            expect(f"{count} shards have each mutant one time", [item for part in parts for item in part], mutants)
        expect_error("a shard that does not exist", lambda: take_shard(mutants, "2/2"), "use <index>/<count>")
        expect("a change in the directory of the rule", len(select_changed(mutants, ["libraries/A/a.h"])), len(mutants))
        expect("a change of a test", len(select_changed(mutants, ["libraries/A/tests/test_a.cpp"])), len(mutants))
        expect("a change in a different directory", select_changed(mutants, ["libraries/AB/a.h", "README.md"]), [])
        expect("a change of the list", len(select_changed(mutants, [DATA])), len(mutants))
    print(f"self test: {len(failures)} difference(s)")
    return 1 if failures else 0


# ---------------------------------------------------------------------------


def stop_signal(number, frame):
    raise KeyboardInterrupt(f"signal {number}")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--self-test", action="store_true", help="test this tool, with no build")
    parser.add_argument("--check", action="store_true", help="examine the entries and the tables, with no build")
    parser.add_argument("--list", action="store_true", help="print the selected mutants")
    parser.add_argument("--plan", action="store_true", help="print the shards for the workflow, with no build")
    parser.add_argument("--per-shard", type=int, default=60, help="for --plan: the mutants of one shard")
    parser.add_argument("--before", default="", help="for --plan: the commit before the push")
    parser.add_argument("--full", action="store_true", help="for --plan: the full list")
    parser.add_argument("--changed-since", default="", help="only the mutants of the files that changed since this commit")
    parser.add_argument("--only", default="", help="only the mutants with this text in the id")
    parser.add_argument("--shard", default="0/1", help="<index>/<count>")
    parser.add_argument("--time-limit", type=float, default=None, help="minutes. No new mutant starts after it")
    parser.add_argument("--configure", action="store_true", help="run waf configure first")
    parser.add_argument("--build-only", action="store_true", help="build the tests without a mutant, then stop")
    parser.add_argument("--build-dir", default="build/sitl")
    args = parser.parse_args()

    if args.self_test:
        return self_test()
    try:
        files = tracked_files()
        with open(os.path.join(ROOT, DATA), encoding="utf-8") as fh:
            data = json.load(fh)
        mutants = load_mutants(ROOT, data, files)
        if args.check:
            tables = find_tables(ROOT, files)
            problems = names_not_in_code(ROOT, data.get("mutants", []))
            if problems:
                raise CheckError("\n".join(problems))
            print(f"{len(mutants)} mutants, {len(tables)} tables: {', '.join(sorted(tables)) or 'none'}")
            return 0

        since = args.changed_since
        if args.plan and not args.full:
            since = comparison_base(args.before) or ""
        if since:
            mutants = select_changed(mutants, git("diff", "--name-only", since, "HEAD").splitlines())
        mutants = [mutant for mutant in mutants if args.only in mutant.id]
        if args.plan:
            count = -(-len(mutants) // args.per_shard)
            print(f"since={since}")
            print(f"shards={json.dumps([f'{index}/{count}' for index in range(count)])}")
            print(f"{len(mutants)} mutants in {count} shards, since {since or 'ever (the full list)'}", file=sys.stderr)
            return 0
        mutants = take_shard(mutants, args.shard)
        if args.list:
            for mutant in mutants:
                print(f"{mutant.id}\n    {mutant.file}: {mutant.reason}\n    {', '.join(mutant.tests)}")
            return 0
        if not mutants:
            print("no mutant is selected")
            return 0

        changed = set(path for item in mutants for path in (item.file,) + (item.tests if item.in_test else ()))
        dirty = git("status", "--porcelain", "--untracked-files=no", "--", *sorted(changed))
        if dirty:
            raise CheckError("these files have a change that is not committed:\n" + dirty)
        for number in (signal.SIGTERM, signal.SIGINT):
            signal.signal(number, stop_signal)
        runner = WafRunner(ROOT, args.build_dir)
        if args.configure:
            runner.configure()
        if args.build_only:
            good, output = runner.build(sorted(set(test for mutant in mutants for test in mutant.tests)))
            print(output[-3000:])
            if not good:
                raise CheckError("the build without a mutant failed")
            return 0
        limit = args.time_limit * 60 if args.time_limit is not None else None
        results, problems = check_mutants(ROOT, mutants, runner, limit)
    except (CheckError, OSError, ValueError) as error:
        print(f"::error::vortex_mutation_check: {error}".replace("\n", "\n  "))
        return 2
    except KeyboardInterrupt as error:
        print(f"::error::vortex_mutation_check: stopped ({error}). The file is restored")
        return 2

    killed = sum(1 for result in results if result[1] == "killed")
    seconds = sum(result[3] for result in results) / max(1, len(results))
    add_to_summary(f"### Mutants, shard {args.shard}: {killed} of {len(results)} killed, {seconds:.0f} s for each\n")
    for problem in problems:
        add_to_summary(f"- {problem}")
    if problems:
        print(f"::error::{len(problems)} mutant(s) with a problem")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
