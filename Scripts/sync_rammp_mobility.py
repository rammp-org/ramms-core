#!/usr/bin/env python3
"""The copy of rammp-mobility (https://github.com/rammp-org/rammp-mobility) that RammsCore is built with.

The self-levelling law, and a curb crossing's planner and executor, are that repository's: they are changed and tested there,
and taken over here by commit. What is copied, into Source/RammsCore/Private/ThirdParty/rammp-mobility, is the sources of the
components RammsCore uses and the headers of espp they compute with; VERSIONS.txt beside them has the commits. Nothing in
there is edited by hand.

    python Scripts/sync_rammp_mobility.py                      copy the commits VERSIONS.txt names again
    python Scripts/sync_rammp_mobility.py --rammp-mobility X   go over to its commit (all 40 digits), branch or tag X
    python Scripts/sync_rammp_mobility.py --check              only say whether the copy is what it should be, of commits that
                                                               are on both repositories' main (exit code 1: it is not)
    python Scripts/sync_rammp_mobility.py --local PATH         what the checkout at PATH has committed, to try a change to
                                                               it here before it is on its main

Needs git, the network and Python 3.8 or later. Exit code 2: it could not be done, and nothing was changed.
"""
from __future__ import annotations

import argparse
import os
import pathlib
import shutil
import subprocess
import sys
import tempfile

URLS = {"rammp-mobility": "https://github.com/rammp-org/rammp-mobility.git", "espp": "https://github.com/esp-cpp/espp.git"}
COPY = pathlib.Path(__file__).resolve().parent.parent / "Source/RammsCore/Private/ThirdParty/rammp-mobility"
# What is taken: from, under the checkout; to, under the copy.
COMPONENTS = ("rammp_math", "rammp_motion", "rammp_level", "rammp_support", "rammp_linkage", "rammp_terrain", "rammp_stability",
              "rammp_monitor", "rammp_curb", "rammp_curb_sim")
HEADERS_ALONE = ("rammp_math", "rammp_terrain")
SOURCES = [(f"components/{name}/include/{name}", f"include/{name}") for name in COMPONENTS] \
    + [(f"components/{name}/src", f"src/{name}") for name in COMPONENTS if name not in HEADERS_ALONE]
FILES = {
    "rammp-mobility": [("LICENSE", "LICENSE")] + SOURCES,
    "espp": [("LICENSE", "espp/LICENSE")] + [(f"components/math/include/{name}.hpp", f"espp/{name}.hpp")
                                             for name in ("fast_math", "vector2d", "vector3d", "quaternion")],
}
# espp's vectors include how fmt prints them. Nothing here prints one, and Unreal has no fmt: these stand in for it.
NO_FORMATTERS = "#pragma once\n// How fmt prints this type is left out here: see Scripts/sync_rammp_mobility.py.\n"
README = """A copy, not to be edited here: the self-levelling law and the curb planner and executor of
https://github.com/rammp-org/rammp-mobility, and the headers of https://github.com/esp-cpp/espp they need.
Scripts/sync_rammp_mobility.py makes it, from the commits in VERSIONS.txt. The way between it and Unreal's types is
Private/Level/RammsLevelLaw.h for the levelling and Private/Curb/RammsCurbLibrary.h for the curb.
"""


class Failed(Exception):
    pass


# (Inside a git hook these name the repository it is of: git would work on that one, not on the one asked for.)
ENVIRONMENT = {name: value for name, value in os.environ.items() if name not in ("GIT_DIR", "GIT_WORK_TREE", "GIT_INDEX_FILE", "GIT_PREFIX")}


def git(*arguments, cwd):
    done = subprocess.run(["git", *arguments], cwd=cwd, env=ENVIRONMENT, stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    if done.returncode:
        raise Failed("git %s: %s" % (" ".join(arguments), done.stderr.strip()))
    return done.stdout.strip()


def fetch(url, revision, into):
    into.mkdir(parents=True)
    git("init", "-q", cwd=into)
    git("config", "core.autocrlf", "false", cwd=into)
    git("fetch", "-q", "--depth", "1", url, revision, cwd=into)
    git("checkout", "-q", "FETCH_HEAD", cwd=into)
    return git("rev-parse", "HEAD", cwd=into)


def on_main(url, commit, work):
    """A commit of the repository's main: one of a branch or a fork can be fetched too, and be gone tomorrow."""
    work.mkdir(parents=True)
    git("init", "-q", "--bare", cwd=work)
    git("fetch", "-q", "--filter=tree:0", url, "refs/heads/main:refs/heads/main", cwd=work)      # the commits alone
    return commit in git("rev-list", "main", cwd=work).splitlines()


def make(revisions, work, into):
    """The copy as it should be, in the directory into; and the commits it is of."""
    into.mkdir(parents=True)
    commits = {}
    for name, revision in revisions.items():
        checkout = work / name
        commits[name] = fetch(URLS[name], revision, checkout)
        for source, target in FILES[name]:
            source, target = checkout / source, into / target
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copytree(source, target) if source.is_dir() else shutil.copyfile(source, target)
    for name in ("vector2d", "vector3d", "quaternion"):
        write(into / f"espp/{name}_formatters.hpp", NO_FORMATTERS)
    write(into / "README.md", README)
    write(into / "VERSIONS.txt", "".join(f"{name} {commit}\n" for name, commit in commits.items()))
    return commits


def write(path, text):
    path.write_bytes(text.encode("utf-8"))


def contents(root):
    # (A checkout on Windows may have the lines' ends changed.)
    return {path.relative_to(root).as_posix(): path.read_bytes().replace(b"\r\n", b"\n") for path in root.rglob("*") if path.is_file()}


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for name in URLS:
        parser.add_argument(f"--{name}", metavar="REVISION", help=f"the commit, branch or tag of {name} (default: as in VERSIONS.txt)")
    parser.add_argument("--check", action="store_true", help="change nothing: is the copy what these commits have?")
    parser.add_argument("--force", action="store_true", help="also over changes in the copy that are not committed")
    parser.add_argument("--local", metavar="PATH", help="rammp-mobility from this checkout, as it is committed there")
    arguments = vars(parser.parse_args())
    if arguments["local"]:
        URLS["rammp-mobility"] = str(pathlib.Path(arguments["local"]).resolve())
        arguments["rammp_mobility"] = arguments["rammp_mobility"] or "HEAD"
    versions = COPY / "VERSIONS.txt"
    revisions = dict(line.split() for line in versions.read_text().splitlines() if line.strip()) if versions.exists() else {}
    for name in URLS:
        revisions[name] = arguments[name.replace("-", "_")] or revisions.get(name)
        if not revisions[name]:
            raise Failed(f"which {name}? {versions} does not say: --{name} REVISION")
    revisions = {name: revisions[name] for name in URLS}
    work = pathlib.Path(tempfile.mkdtemp())
    beside = COPY.with_name(COPY.name + ".new")
    try:
        commits = make(revisions, work, work / "copy")
        want, have = contents(work / "copy"), contents(COPY) if COPY.exists() else {}
        changed = sorted(path for path in want.keys() | have.keys() if want.get(path) != have.get(path))
        if arguments["check"]:
            off = [f"{name} {commit} is not on its main" for name, commit in commits.items() if not on_main(URLS[name], commit, work / (name + ".git"))]
            if changed:
                off += ["not as it should be:"] + changed
            print("\n".join(off) if off else f"as it should be: {len(want)} files")
            return 1 if off else 0
        lost = git("status", "--porcelain", "--", str(COPY), cwd=COPY.parent) if COPY.exists() and changed and not arguments["force"] else ""
        if lost:
            raise Failed("the copy has changes that are not committed, and they would be lost (--force):\n" + lost)
        # All of it beside the old one first: a full disk or a file held open leaves that as it was.
        shutil.rmtree(beside, ignore_errors=True)
        shutil.copytree(work / "copy", beside)
        old = COPY.with_name(COPY.name + ".old")
        shutil.rmtree(old, ignore_errors=True)
        if COPY.exists():
            os.replace(COPY, old)
        try:
            os.replace(beside, COPY)
        except OSError:
            if old.exists():
                os.replace(old, COPY)
            raise
        shutil.rmtree(old, ignore_errors=True)
        print((COPY / "VERSIONS.txt").read_text() + f"{len(changed)} of {len(want)} files changed")
        return 0
    finally:
        shutil.rmtree(work, ignore_errors=True)
        shutil.rmtree(beside, ignore_errors=True)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (Failed, OSError) as error:
        print(f"nothing was changed: {error}", file=sys.stderr)
        sys.exit(2)
