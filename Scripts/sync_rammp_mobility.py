#!/usr/bin/env python3
"""The copy of rammp-mobility (https://github.com/rammp-org/rammp-mobility) that RammsCore is built with.

The self-levelling law is that repository's: it is changed and tested there, and taken over here by commit. What is copied,
into Source/RammsCore/Private/ThirdParty/rammp-mobility, is the law's sources and the three headers of espp it computes with;
VERSIONS.txt beside them has the commits. Nothing in there is edited by hand.

    python Scripts/sync_rammp_mobility.py                      copy the commits VERSIONS.txt names again
    python Scripts/sync_rammp_mobility.py --rammp-mobility X   go over to its commit (or branch, or tag) X
    python Scripts/sync_rammp_mobility.py --check              only say whether the copy is what it should be (exit code 1: not)
"""
import argparse, pathlib, shutil, subprocess, sys, tempfile

URLS = {"rammp-mobility": "https://github.com/rammp-org/rammp-mobility.git", "espp": "https://github.com/esp-cpp/espp.git"}
COPY = pathlib.Path(__file__).resolve().parent.parent / "Source/RammsCore/Private/ThirdParty/rammp-mobility"
# What is taken: from, under the checkout; to, under the copy.
FILES = {
    "rammp-mobility": [("LICENSE", "LICENSE"), ("components/rammp_math/include/rammp_math", "include/rammp_math"),
                       ("components/rammp_level/include/rammp_level", "include/rammp_level"), ("components/rammp_level/src", "src")],
    "espp": [("LICENSE", "espp/LICENSE")] + [(f"components/math/include/{name}.hpp", f"espp/{name}.hpp") for name in ("fast_math", "vector2d", "vector3d")],
}
# espp's vectors include how fmt prints them. Nothing here prints one, and Unreal has no fmt: these stand in for it.
NO_FORMATTERS = "#pragma once\n// How fmt prints this type is left out here: see Scripts/sync_rammp_mobility.py.\n"
README = """A copy, not to be edited here: the self-levelling law of https://github.com/rammp-org/rammp-mobility and the headers of
https://github.com/esp-cpp/espp it needs. Scripts/sync_rammp_mobility.py makes it, from the commits in VERSIONS.txt.
RammsCore names what it uses of it in Private/Level/RammsLevelLaw.h.
"""


def git(*arguments, cwd):
    return subprocess.run(["git", *arguments], cwd=cwd, check=True, stdout=subprocess.PIPE, text=True).stdout.strip()


def fetch(url, revision, into):
    into.mkdir(parents=True)
    git("init", "-q", cwd=into)
    git("-c", "core.autocrlf=false", "fetch", "-q", "--depth", "1", url, revision, cwd=into)
    git("-c", "core.autocrlf=false", "checkout", "-q", "FETCH_HEAD", cwd=into)
    return git("rev-parse", "HEAD", cwd=into)


def make(revisions, work, into):
    """The copy as it should be, in the directory into."""
    into.mkdir(parents=True)
    versions = ""
    for name, revision in revisions.items():
        checkout = work / name
        versions += f"{name} {fetch(URLS[name], revision, checkout)}\n"
        for source, target in FILES[name]:
            source, target = checkout / source, into / target
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copytree(source, target) if source.is_dir() else shutil.copyfile(source, target)
    for name in ("vector2d", "vector3d"):
        (into / f"espp/{name}_formatters.hpp").write_text(NO_FORMATTERS, newline="\n")
    (into / "README.md").write_text(README, newline="\n")
    (into / "VERSIONS.txt").write_text(versions, newline="\n")


def contents(root):
    # (A checkout on Windows may have the lines' ends changed.)
    return {path.relative_to(root).as_posix(): path.read_bytes().replace(b"\r\n", b"\n") for path in root.rglob("*") if path.is_file()}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in URLS:
        parser.add_argument(f"--{name}", metavar="REVISION", help=f"the commit, branch or tag of {name} (default: as in VERSIONS.txt)")
    parser.add_argument("--check", action="store_true", help="change nothing: is the copy what these commits have?")
    arguments = vars(parser.parse_args())
    versions = COPY / "VERSIONS.txt"
    revisions = dict(line.split() for line in versions.read_text().splitlines()) if versions.exists() else {}
    for name in URLS:
        revisions[name] = arguments[name.replace("-", "_")] or revisions.get(name) or sys.exit(f"which {name}? --{name} REVISION")
    with tempfile.TemporaryDirectory(ignore_cleanup_errors=True) as work:
        work = pathlib.Path(work)
        make({name: revisions[name] for name in URLS}, work, work / "copy")
        want, have = contents(work / "copy"), contents(COPY) if COPY.exists() else {}
        changed = sorted(path for path in want.keys() | have.keys() if want.get(path) != have.get(path))
        if arguments["check"]:
            print("\n".join(["not as it should be:"] + changed) if changed else f"as it should be: {len(want)} files")
            return 1 if changed else 0
        if COPY.exists():
            shutil.rmtree(COPY)
        shutil.copytree(work / "copy", COPY)
        print((COPY / "VERSIONS.txt").read_text() + f"{len(changed)} of {len(want)} files changed")
    return 0


if __name__ == "__main__":
    sys.exit(main())
