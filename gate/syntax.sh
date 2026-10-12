#!/usr/bin/env bash
# Syntax-check ONE translation unit against the real headers, without linking
# and without touching the shared build directory.
#
#   gate/syntax.sh src/kernel/features/Solid.cpp
#
# Looks the file up in build/compile_commands.json and re-runs its exact
# compile command with -fsyntax-only, so OCCT and Qt API names are checked for
# real. Several of these can run at once; a full `ninja` cannot.
set -uo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
f="$1"
case "$f" in /*) abs="$f";; *) abs="$here/$f";; esac
cmd=$(python3 - "$abs" "$here/build/compile_commands.json" <<'PY'
import json, sys, shlex, os
want, db = sys.argv[1], sys.argv[2]
cc = json.load(open(db))
hit = None
for e in cc:
    if os.path.normpath(e["file"]) == os.path.normpath(want):
        hit = e; break
if hit is None:
    # a new file not yet known to cmake: borrow the flags of a sibling in the
    # same directory
    d = os.path.dirname(want)
    for e in cc:
        if os.path.dirname(os.path.normpath(e["file"])) == d:
            hit = e; break
if hit is None:
    sys.exit("no compile command for " + want + " (run cmake in build/ first)")
args = shlex.split(hit["command"])
out = []
skip = False
for a in args:
    if skip: skip = False; continue
    if a == "-o": skip = True; continue
    if a == "-c": continue
    out.append(a)
# replace the source with the one asked for
out = [want if os.path.normpath(a) == os.path.normpath(hit["file"]) else a for a in out]
if want not in out: out.append(want)
out.append("-fsyntax-only")
print(" ".join(shlex.quote(a) for a in out))
PY
) || { echo "$cmd"; exit 2; }
cd "$here/build" && eval "$cmd"
