#!/usr/bin/env python3
"""Copy this adapter into a micro-manager/mmCoreAndDevices checkout (DeviceAdapters/OpenUC2).

Usage:
    python tools/sync_to_mmcoreanddevices.py PATH_TO_mmCoreAndDevices [--check] [--stage]

Without options the script checks the adapter, replaces the files in DeviceAdapters/OpenUC2 with the
adapter's files (files that are no longer part of the adapter are deleted) and lists what changed.

    --check   only run the checks and compare; exit code 1 if the upstream copy differs
    --stage   also stage the folder in git (git rm --cached + git add), so that case-only renames such
              as openuc2.cpp -> openUC2.cpp are recorded correctly on Windows and macOS

Checks:
  - every .cpp/.h of the adapter is listed in Makefile.am, openUC2.vcxproj and openUC2.vcxproj.filters,
    and every file listed there exists
  - every #include "..." of a local file matches the file name exactly (Linux is case-sensitive)
  - the project GUID is the one micromanager.sln uses for openUC2
  - DeviceAdapters/Makefile.am, DeviceAdapters/configure.ac and micromanager.sln know the adapter

Text files are written with LF line endings, as upstream stores them.
The tests, the example configurations and the CI files of this repository are not copied.
"""
import argparse
import re
import subprocess
import sys
from pathlib import Path

ADAPTER = Path(__file__).resolve().parent.parent
UPSTREAM_DIR = Path("DeviceAdapters") / "OpenUC2"
PROJECT_GUID = "{377D16E3-4C99-4068-BE24-EC765BE5A71F}"
EXTRA_FILES = ["Makefile.am", "openUC2.vcxproj", "openUC2.vcxproj.filters", "LICENSE", "Readme.md"]


def adapter_files():
    sources = sorted(p.name for p in ADAPTER.iterdir() if p.suffix in (".cpp", ".h"))
    return sources, sources + EXTRA_FILES


def check(mmcad: Path):
    errors = []
    sources, files = adapter_files()
    for f in files:
        if not (ADAPTER / f).is_file():
            errors.append(f"missing in the adapter: {f}")

    makefile = (ADAPTER / "Makefile.am").read_text(encoding="utf-8")
    listed_mk = set(re.findall(r"(?<![\w/.])([\w]+\.(?:cpp|h))\b", makefile))
    vcx = (ADAPTER / "openUC2.vcxproj").read_text(encoding="utf-8")
    listed_vcx = set(re.findall(r'<Cl(?:Compile|Include) Include="([^"]+)"', vcx))
    flt = (ADAPTER / "openUC2.vcxproj.filters").read_text(encoding="utf-8")
    listed_flt = set(re.findall(r'<Cl(?:Compile|Include) Include="([^"]+)"', flt))
    for name, listed in (("Makefile.am", listed_mk), ("openUC2.vcxproj", listed_vcx),
                         ("openUC2.vcxproj.filters", listed_flt)):
        for s in sources:
            if s not in listed:
                errors.append(f"{s} is not listed in {name}")
        for s in listed:
            if s not in sources:
                errors.append(f"{name} lists {s}, which does not exist (check the case)")

    if PROJECT_GUID not in vcx:
        errors.append(f"openUC2.vcxproj must keep the project GUID {PROJECT_GUID} (micromanager.sln uses it)")

    local = set(sources)
    lower = {s.lower(): s for s in sources}
    for s in sources:
        text = (ADAPTER / s).read_text(encoding="utf-8")
        for inc in re.findall(r'#include\s+"([^"]+)"', text):
            if inc in local or "/" in inc:
                continue
            if inc.lower() in lower:
                errors.append(f'{s}: #include "{inc}" must be "{lower[inc.lower()]}" (case-sensitive file systems)')

    da = mmcad / "DeviceAdapters"
    if not re.search(r"^\s*OpenUC2\b", (da / "Makefile.am").read_text(encoding="utf-8"), re.M):
        errors.append("DeviceAdapters/Makefile.am does not list OpenUC2 in SUBDIRS")
    if not re.search(r"^\s*OpenUC2\b", (da / "configure.ac").read_text(encoding="utf-8"), re.M):
        errors.append("DeviceAdapters/configure.ac does not list OpenUC2")
    sln = (mmcad / "micromanager.sln").read_text(encoding="utf-8", errors="replace")
    if "DeviceAdapters\\OpenUC2\\openUC2.vcxproj" not in sln or PROJECT_GUID not in sln:
        errors.append("micromanager.sln has no openUC2 project entry with the expected path and GUID")
    return errors


def to_lf(data: bytes) -> bytes:
    return data.replace(b"\r\n", b"\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mmcad", type=Path, help="path to the mmCoreAndDevices checkout")
    ap.add_argument("--check", action="store_true", help="only check and compare, do not copy")
    ap.add_argument("--stage", action="store_true", help="stage DeviceAdapters/OpenUC2 in git afterwards")
    args = ap.parse_args()

    mmcad = args.mmcad.resolve()
    if not (mmcad / "MMDevice" / "MMDevice.h").is_file():
        sys.exit(f"{mmcad} is not an mmCoreAndDevices checkout (MMDevice/MMDevice.h not found)")

    errors = check(mmcad)
    for e in errors:
        print("ERROR:", e)
    if errors:
        sys.exit(1)
    print("checks passed")

    dest = mmcad / UPSTREAM_DIR
    _, files = adapter_files()
    wanted = {f: to_lf((ADAPTER / f).read_bytes()) for f in files}
    existing = {p.name: p for p in dest.iterdir() if p.is_file()} if dest.is_dir() else {}

    removed = [n for n in existing if n not in wanted]
    changed = [f for f in files if f not in existing or existing[f].read_bytes() != wanted[f]]

    if args.check:
        for n in removed:
            print("only upstream:", n)
        for f in changed:
            print("differs:", f)
        if removed or changed:
            sys.exit(1)
        print(f"{UPSTREAM_DIR.as_posix()} is up to date")
        return

    dest.mkdir(parents=True, exist_ok=True)
    for n in removed:            # delete first, so that case-only renames work on Windows/macOS
        existing[n].unlink()
    for f in files:
        (dest / f).write_bytes(wanted[f])
    for n in removed:
        print("removed:", n)
    for f in changed:
        print("written:", f)
    if not removed and not changed:
        print("nothing to do, already up to date")

    if args.stage:
        rel = UPSTREAM_DIR.as_posix()
        subprocess.run(["git", "-C", str(mmcad), "rm", "-r", "-q", "--cached", "--ignore-unmatch", rel], check=True)
        subprocess.run(["git", "-C", str(mmcad), "add", rel], check=True)
        subprocess.run(["git", "-C", str(mmcad), "status", "--short", rel], check=True)


if __name__ == "__main__":
    main()
