"""Python API conformance.

Covers the scripting surface end to end, and pins the behaviours that were
wrong once: undo after a direct (non-transacted) edit, and a face reference
surviving its own push.
"""
import math
import sys

import facecad as fc

failures = []


def check(ok, what):
    print(f"  {what:<58} {'ok' if ok else 'FAIL'}")
    if not ok:
        failures.append(what)


def close(a, b, tol=1e-6):
    return abs(a - b) < tol


print("python api")

# --- solids ---------------------------------------------------------------
d = fc.Document()
d.add_box(40, 30, 20)
check(bool(d.recompute()), "document recomputes")
check(d.body.face_count == 6, "box has 6 faces")
check(close(d.body.volume, 24000), "box volume is correct")

faces = d.body.faces()
check(len(faces) == 6, "all six faces are named")
check(all(k.kind == fc.Kind.Face for k in faces), "face keys report Kind.Face")

key = faces[0]
v0 = d.body.volume
check(bool(d.transact("push", lambda: d.push_face(key, 5.0))), "push/pull commits")
check(d.body.volume > v0, "push added material")
check(d.body.face_count == 6, "face count invariant under push")
check(d.body.resolve(key).confidence != fc.Confidence.Lost,
      "face reference survives its own push")

# undo after a DIRECT edit, not a transacted one: the baseline must follow
d.undo()
check(close(d.body.volume, v0), "undo returns to the pre-push volume")
d.redo()
check(d.body.volume > v0, "redo re-applies the push")

# a failed transaction must change nothing
before = d.body.volume


def break_it():
    d.feature(1).set("dx", 0.0)


r = d.transact("degenerate", break_it)
check(not r.ok, "a degenerate edit is rejected")
check(close(d.body.volume, before), "model unchanged after a rejected edit")

# --- sketching ------------------------------------------------------------
s = fc.Sketch()
L = [s.add_line(0, 0, 40, 0), s.add_line(40, 0, 40, 25),
     s.add_line(40, 25, 0, 25), s.add_line(0, 25, 0, 0)]
for i in range(4):
    s.constrain(fc.Constraint.Coincident, [L[i], L[(i + 1) % 4]], [1, 0])
s.constrain(fc.Constraint.Horizontal, [L[0]])
s.constrain(fc.Constraint.Horizontal, [L[2]])
s.constrain(fc.Constraint.Vertical, [L[1]])
s.constrain(fc.Constraint.Vertical, [L[3]])
s.constrain(fc.Constraint.CoordinateX, [L[0]], [0], 0.0)
s.constrain(fc.Constraint.CoordinateY, [L[0]], [0], 0.0)
w = s.constrain(fc.Constraint.DistanceX, [L[0], L[0]], [0, 1], 40.0)
s.constrain(fc.Constraint.DistanceY, [L[1], L[1]], [0, 1], 25.0)

check(s.solve().fully_constrained, "rectangle is fully constrained")
check(s.constraint(w).name.startswith("d"), "dimensions are auto-named")

# C7 through the scripting layer: a 10x jump in ONE edit, no stepping
s.set_value(w, 400.0)
diag = s.solve()
x1, y1, x2, y2 = s.line_of(L[0])
check(diag.status == fc.SolveStatus.Ok and close(abs(x2 - x1), 400.0),
      "C7: a 10x dimension jump solves in one edit")

# and back down again, which is the direction that tends to collapse.
# set_value records the target; solve() walks the parameter there.
s.set_value(w, 2.0)
d2 = s.solve()
x1, y1, x2, y2 = s.line_of(L[0])
check(d2.status == fc.SolveStatus.Ok and close(abs(x2 - x1), 2.0),
      "C7: a 200x reduction also solves in one edit")

# 0.05 -> 1000 is a 20000x ratio, which is well past anything a user will do
s.set_value(w, 0.05)
s.solve()
s.set_value(w, 1000.0)
d3 = s.solve()
x1, y1, x2, y2 = s.line_of(L[0])
check(d3.status == fc.SolveStatus.Ok and close(abs(x2 - x1), 1000.0),
      "C7: a 20000x ratio swing still lands exactly")

s.set_value(w, 40.0)
s.solve()

# --- sketch -> solid ------------------------------------------------------
profs = fc.profiles_of(s)
check(len(profs) == 1, "one closed profile recovered")
body = fc.pad(10, profs[0], 12.0)
check(not body.is_null, "profile pads to a solid")
check(close(body.volume, 40 * 25 * 12), "padded volume matches the sketch")

# a wall named by the sketch entity that swept it
walls = [k for k in body.faces() if k.provenance == fc.Provenance.Generated]
check(len(walls) >= 4, "side walls are Generated from sketch entities")

# --- the full parametric chain -------------------------------------------
#
# Sketch feature -> Pad feature -> solid, then edit a SKETCH dimension and
# recompute the whole document. The face reference taken on the solid must
# still resolve. This is the end-to-end form of the topological-naming
# problem and the case FreeCAD is known for breaking.
print()
doc = fc.Document()
sk = doc.add_sketch()
sp = doc.sketch(sk)
SL = [sp.add_line(0, 0, 40, 0), sp.add_line(40, 0, 40, 25),
      sp.add_line(40, 25, 0, 25), sp.add_line(0, 25, 0, 0)]
for i in range(4):
    sp.constrain(fc.Constraint.Coincident, [SL[i], SL[(i + 1) % 4]], [1, 0])
sp.constrain(fc.Constraint.Horizontal, [SL[0]])
sp.constrain(fc.Constraint.Horizontal, [SL[2]])
sp.constrain(fc.Constraint.Vertical, [SL[1]])
sp.constrain(fc.Constraint.Vertical, [SL[3]])
sp.constrain(fc.Constraint.CoordinateX, [SL[0]], [0], 0.0)
sp.constrain(fc.Constraint.CoordinateY, [SL[0]], [0], 0.0)
sw = sp.constrain(fc.Constraint.DistanceX, [SL[0], SL[0]], [0, 1], 40.0)
sp.constrain(fc.Constraint.DistanceY, [SL[1], SL[1]], [0, 1], 25.0)
doc.add_pad(sk, 12.0, 0)

check(bool(doc.recompute()), "sketch + pad feature chain recomputes")
check(close(doc.body.volume, 40 * 25 * 12), "padded volume follows the sketch")

walls = [f for f in doc.body.faces() if f.provenance == fc.Provenance.Generated]
check(len(walls) >= 4, "pad walls are named from sketch entities")
wall = walls[0]


def widen():
    sp.set_value(sw, 90.0)


check(bool(doc.transact("widen sketch", widen)), "editing a sketch dimension recomputes the document")
check(close(doc.body.volume, 90 * 25 * 12), "solid follows the edited sketch dimension")
check(doc.body.resolve(wall).confidence != fc.Confidence.Lost,
      "face reference on the SOLID survives a SKETCH edit")

print()
if failures:
    print(f"FAILED ({len(failures)} failure{'' if len(failures) == 1 else 's'})")
    sys.exit(1)
print("PASSED (0 failures)")
