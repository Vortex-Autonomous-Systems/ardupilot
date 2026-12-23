#!/usr/bin/env python3
# AP_FLAKE8_CLEAN
"""Write the FC part descriptor (firmware-part.json) of a release image.

OTA decisions U-1 and U-4 (2026-12-21): each part of a Vortex release has a
descriptor. The release pipeline puts the SHA-256 of the descriptor into the
signed update manifest. The companion and the GCS read the descriptor to
find the files of the part and to check the aircraft after the flash.

The workflow "vortex release image" (.github/workflows/vortex_release_image.yml)
runs this tool after each build, in the directory of the released files:

    Tools/scripts/vortex_fc_part.py --root . --board CubeOrangePlus \\
        --vehicle copter --build-dir build/CubeOrangePlus \\
        --files-dir /tmp/vortex_release --source-sha "$GITHUB_SHA" \\
        --out /tmp/vortex_release/firmware-part.json
    Tools/scripts/vortex_fc_part.py --self-test

The tool reads:

- the board id: APJ_BOARD_ID of the board hwdef.dat (with its include
  files), as a number from Tools/AP_Bootloader/board_types.txt. It must be
  the same as the "board_id" of the .apj file;
- the version: FW_MAJOR, FW_MINOR and FW_PATCH of <Vehicle>/version.h (the
  "version" of the .apj file is always "0.1" and is not used);
- the commit and the dirty flag: GIT_VERSION_FULL and GIT_VERSION_DIRTY of
  <build dir>/ap_version.h. The commit must be --source-sha and the build
  must not be dirty;
- the companion interface version: AP_DDS_COMPANION_INTERFACE_VERSION of
  libraries/AP_DDS/AP_DDS_config.h, or 0 if it is not there;
- the embedded scripts: each "ROMFS scripts/<name>.lua <source>" line of
  the hwdef, with the CRC32 of the source file (AP_Filesystem::crc32: start
  value 0, no final XOR). SCR_LD_CHECKSUM includes these CRC32 values
  (S-60), thus the managed parameters of drone-setup need them.

The output has no date and no path. Thus two builds of one commit give the
same descriptor, byte for byte.

Exit status 0: the descriptor is written; 1: a check failed (nothing is
written); 2: bad arguments.
"""

import argparse
import hashlib
import json
import os
import re
import sys
import tempfile

SCHEMA = "vortex.fc-part/1"
PART = "fc-firmware"

# vehicle name of the descriptor -> (source directory, file name prefix)
VEHICLES = {
    "copter": ("ArduCopter", "arducopter"),
}

FILE_SUFFIXES = (".apj", ".bin", ".abin")

VERIFY = ("Read @SYS/build.json with MAVLink FTP after the flash. Wait for "
          "image_hash_state \"done\". Then dirty must be false, source_sha must "
          "be source_sha of this part and image_sha256 must be image_sha256 of "
          "this part.")


class PartError(Exception):
    pass


def read_text(path):
    try:
        with open(path, encoding="utf-8") as f:
            return f.read()
    except OSError as e:
        raise PartError("cannot read %s: %s" % (path, e))


def hwdef_lines(hwdef_path, seen=None):
    """The words of each line of a hwdef file, with each include file read at
    the place of its include line, as chibios_hwdef.py does."""
    if seen is None:
        seen = []
    hwdef_path = os.path.normpath(hwdef_path)
    if hwdef_path in seen:
        raise PartError("include loop at %s" % hwdef_path)
    seen = seen + [hwdef_path]
    result = []
    for line in read_text(hwdef_path).splitlines():
        words = line.split("#", 1)[0].split()
        if not words:
            continue
        if words[0] == "include" and len(words) == 2:
            result.extend(hwdef_lines(os.path.join(os.path.dirname(hwdef_path), words[1]), seen))
        else:
            result.append(words)
    return result


def hwdef_board_id_name(lines):
    """The last APJ_BOARD_ID. An "undef APJ_BOARD_ID" clears the value."""
    value = None
    for words in lines:
        if words[0] == "undef" and "APJ_BOARD_ID" in words[1:]:
            value = None
        elif words[0] == "APJ_BOARD_ID" and len(words) == 2:
            value = words[1]
    return value


def crc32_ardupilot(data):
    """CRC32 as AP_Filesystem::crc32 and Tools/scripts/crc32.py calculate it
    (the MAVLink FTP CRC): start value 0, no final XOR"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xEDB88320 if crc & 1 else crc >> 1
    return crc


def hwdef_embedded_scripts(lines, root):
    """{name: "0x<crc32>"} of each Lua script that the hwdef puts into
    ROMFS scripts/. SCR_LD_CHECKSUM includes them (S-60). A module in a
    subdirectory (scripts/modules/...) is not a loaded script: lua_scripts
    loads only the .lua files of the directory itself."""
    scripts = {}
    for words in lines:
        if (words[0] == "ROMFS" and len(words) == 3 and re.match(r"^scripts/[^/]+\.lua$", words[1])):
            path = os.path.join(root, words[2])
            try:
                with open(path, "rb") as f:
                    data = f.read()
            except OSError as e:
                raise PartError("cannot read the ROMFS script %s: %s" % (path, e))
            scripts[words[1][len("scripts/"):]] = "0x%08x" % crc32_ardupilot(data)
    return dict(sorted(scripts.items()))


def board_id_from_name(name, board_types_path):
    if re.match(r"^\d+$", name):
        return int(name)
    for line in read_text(board_types_path).splitlines():
        words = line.split()
        if len(words) >= 2 and words[0] == name and re.match(r"^\d+$", words[1]):
            return int(words[1])
    raise PartError("%s is not in %s" % (name, board_types_path))


def header_define(text, name):
    m = re.search(r"^\s*#define\s+%s\s+(.+?)\s*$" % re.escape(name), text, re.M)
    return m.group(1) if m else None


def file_entry(path):
    h = hashlib.sha256()
    size = 0
    try:
        with open(path, "rb") as f:
            for block in iter(lambda: f.read(65536), b""):
                h.update(block)
                size += len(block)
    except OSError as e:
        raise PartError("cannot read %s: %s" % (path, e))
    return {"sha256": h.hexdigest(), "size": size}


def make_part(root, board, vehicle, build_dir, files_dir, source_sha):
    if vehicle not in VEHICLES:
        raise PartError("unknown vehicle %s (known: %s)" % (vehicle, ", ".join(sorted(VEHICLES))))
    source_sha = source_sha.lower()
    if not re.match(r"^[0-9a-f]{40}$", source_sha):
        raise PartError("--source-sha must be 40 hex characters, not %s" % source_sha)
    vehicle_dir, prefix = VEHICLES[vehicle]

    # board id from the hwdef, checked against the .apj
    hwdef = os.path.join(root, "libraries", "AP_HAL_ChibiOS", "hwdef", board, "hwdef.dat")
    lines = hwdef_lines(hwdef)
    name = hwdef_board_id_name(lines)
    if name is None:
        raise PartError("%s has no APJ_BOARD_ID" % hwdef)
    board_id = board_id_from_name(name, os.path.join(root, "Tools", "AP_Bootloader", "board_types.txt"))
    apj_path = os.path.join(files_dir, prefix + ".apj")
    try:
        apj = json.loads(read_text(apj_path))
    except ValueError as e:
        raise PartError("%s is not JSON: %s" % (apj_path, e))
    if apj.get("board_id") != board_id:
        raise PartError("board id of %s is %s, the hwdef gives %u" % (apj_path, apj.get("board_id"), board_id))

    # version from the vehicle version.h
    version_h = read_text(os.path.join(root, vehicle_dir, "version.h"))
    numbers = [header_define(version_h, n) for n in ("FW_MAJOR", "FW_MINOR", "FW_PATCH")]
    if not all(n is not None and re.match(r"^\d+$", n) for n in numbers):
        raise PartError("%s/version.h has no numeric FW_MAJOR, FW_MINOR, FW_PATCH" % vehicle_dir)
    version = ".".join(numbers)

    # commit and dirty flag of the build
    ap_version_path = os.path.join(build_dir, "ap_version.h")
    ap_version = read_text(ap_version_path)
    full = header_define(ap_version, "GIT_VERSION_FULL")
    if full is None or full.strip('"').lower() != source_sha:
        raise PartError("GIT_VERSION_FULL of %s is %s, not %s" % (ap_version_path, full, source_sha))
    dirty = header_define(ap_version, "GIT_VERSION_DIRTY")
    if dirty != "0":
        raise PartError("GIT_VERSION_DIRTY of %s is %s: a release image must not be dirty" % (ap_version_path, dirty))

    # companion interface version (DDS_IF_VER)
    dds_config = os.path.join(root, "libraries", "AP_DDS", "AP_DDS_config.h")
    dds_if_ver = 0
    if os.path.exists(dds_config):
        value = header_define(read_text(dds_config), "AP_DDS_COMPANION_INTERFACE_VERSION")
        if value is not None:
            if not re.match(r"^\d+$", value):
                raise PartError("AP_DDS_COMPANION_INTERFACE_VERSION is not a number: %s" % value)
            dds_if_ver = int(value)

    files = {}
    for suffix in FILE_SUFFIXES:
        files[prefix + suffix] = file_entry(os.path.join(files_dir, prefix + suffix))

    return {
        "schema": SCHEMA,
        "part": PART,
        "board": board,
        "board_id": board_id,
        "vehicle": vehicle,
        "version": version,
        "source_sha": source_sha,
        "flight_custom_version": source_sha[:8],
        "dirty": False,
        "dds_if_ver": dds_if_ver,
        "embedded_scripts": hwdef_embedded_scripts(lines, root),
        "files": files,
        "image_sha256": files[prefix + ".bin"]["sha256"],
        "verify": VERIFY,
    }


def dump(part):
    return json.dumps(part, indent=2) + "\n"


def self_test():
    sha = "0123456789abcdef0123456789abcdef01234567"
    problems = []

    def check(what, ok):
        if not ok:
            problems.append(what)

    with tempfile.TemporaryDirectory() as root:
        def put(rel, data):
            path = os.path.join(root, rel)
            os.makedirs(os.path.dirname(path), exist_ok=True)
            mode = "wb" if isinstance(data, bytes) else "w"
            with open(path, mode) as f:
                f.write(data)
            return path

        put("libraries/AP_HAL_ChibiOS/hwdef/Base/hwdef.inc",
            "APJ_BOARD_ID AP_HW_BASE\nROMFS scripts/base.lua libraries/AP_Scripting/applets/base.lua\n")
        put("libraries/AP_HAL_ChibiOS/hwdef/Fake/hwdef.dat",
            "# fake board\ninclude ../Base/hwdef.inc\nundef APJ_BOARD_ID\nAPJ_BOARD_ID AP_HW_FAKE  # the board\n"
            "ROMFS io_firmware.bin Tools/IO_Firmware/iofirmware.bin\n"
            "ROMFS scripts/modules/mod.lua libraries/AP_Scripting/modules/mod.lua\n")
        put("libraries/AP_Scripting/applets/base.lua", b"123456789")
        put("Tools/AP_Bootloader/board_types.txt", "AP_HW_BASE 9\nAP_HW_FAKE                1063\n")
        put("ArduCopter/version.h", '#define THISFIRMWARE "ArduCopter V4.7.3"\n'
            "#define FW_MAJOR 4\n#define FW_MINOR 7\n#define FW_PATCH 3\n")
        build = os.path.join(root, "build", "Fake")
        ap_version = '#define GIT_VERSION_FULL "%s"\n#define GIT_VERSION_DIRTY 0\n' % sha
        put("build/Fake/ap_version.h", ap_version)
        dds = put("libraries/AP_DDS/AP_DDS_config.h",
                  "#ifndef AP_DDS_COMPANION_INTERFACE_VERSION\n#define AP_DDS_COMPANION_INTERFACE_VERSION 3\n#endif\n")
        out = os.path.join(root, "out")
        put("out/arducopter.bin", b"\x00\x01binary image")
        put("out/arducopter.abin", b"abin")
        put("out/arducopter.apj", json.dumps({"board_id": 1063, "version": "0.1"}))

        part = make_part(root, "Fake", "copter", build, out, sha.upper())
        bin_sha = hashlib.sha256(b"\x00\x01binary image").hexdigest()
        check("schema", part["schema"] == SCHEMA)
        check("board_id from hwdef", part["board_id"] == 1063)
        check("version", part["version"] == "4.7.3")
        check("source_sha lower case", part["source_sha"] == sha)
        check("flight_custom_version", part["flight_custom_version"] == "01234567")
        check("dirty", part["dirty"] is False)
        check("dds_if_ver", part["dds_if_ver"] == 3)
        # CRC32 of "123456789" with start value 0 and no final XOR
        check("embedded_scripts", part["embedded_scripts"] == {"base.lua": "0x2dfd2d88"})
        check("bin size", part["files"]["arducopter.bin"]["size"] == 14)
        check("image_sha256", part["image_sha256"] == bin_sha == part["files"]["arducopter.bin"]["sha256"])
        check("files", sorted(part["files"]) == ["arducopter.abin", "arducopter.apj", "arducopter.bin"])
        check("same bytes", dump(part) == dump(make_part(root, "Fake", "copter", build, out, sha)))
        check("no path in output", root not in dump(part))

        os.remove(dds)
        check("dds_if_ver 0 when absent", make_part(root, "Fake", "copter", build, out, sha)["dds_if_ver"] == 0)

        def fails(what, args):
            try:
                make_part(*args)
            except PartError:
                return
            problems.append(what + ": no error")

        fails("other commit", (root, "Fake", "copter", build, out, "f" * 40))
        fails("short commit", (root, "Fake", "copter", build, out, sha[:8]))
        fails("unknown vehicle", (root, "Fake", "plane", build, out, sha))
        put("build/Fake/ap_version.h", ap_version.replace("DIRTY 0", "DIRTY 1"))
        fails("dirty build", (root, "Fake", "copter", build, out, sha))
        put("build/Fake/ap_version.h", ap_version)
        put("out/arducopter.apj", json.dumps({"board_id": 9}))
        fails("apj board id", (root, "Fake", "copter", build, out, sha))
        put("out/arducopter.apj", json.dumps({"board_id": 1063}))
        os.remove(os.path.join(out, "arducopter.abin"))
        fails("missing abin", (root, "Fake", "copter", build, out, sha))

    for p in problems:
        print("self-test FAIL: %s" % p)
    if problems:
        return 1
    print("self-test OK")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--self-test", action="store_true", help="run the self test and stop")
    parser.add_argument("--root", default=".", help="the top of the ArduPilot tree")
    parser.add_argument("--board", default="CubeOrangePlus")
    parser.add_argument("--vehicle", default="copter", choices=sorted(VEHICLES))
    parser.add_argument("--build-dir", help="the waf board build directory (has ap_version.h)")
    parser.add_argument("--files-dir", help="the directory of the released .apj, .bin and .abin files")
    parser.add_argument("--source-sha", help="the 40 hex commit of the build (GITHUB_SHA)")
    parser.add_argument("--out", help="the descriptor file to write")
    args = parser.parse_args(argv)

    if args.self_test:
        return self_test()
    if not (args.build_dir and args.files_dir and args.source_sha and args.out):
        parser.print_usage(sys.stderr)
        print("--build-dir, --files-dir, --source-sha and --out are necessary", file=sys.stderr)
        return 2
    try:
        part = make_part(args.root, args.board, args.vehicle, args.build_dir, args.files_dir, args.source_sha)
    except PartError as e:
        print("vortex_fc_part: %s" % e, file=sys.stderr)
        return 1
    with open(args.out, "w", encoding="utf-8", newline="\n") as f:
        f.write(dump(part))
    sys.stdout.write(dump(part))
    return 0


if __name__ == "__main__":
    sys.exit(main())
