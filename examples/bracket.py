#!/usr/bin/env python3
"""Build a bracket from a sketch, then push a face, then edit the sketch.

Run:  PYTHONPATH=build/src/python python3 examples/bracket.py

The point of this example is the last step. A face reference is taken on the
solid, then a dimension is changed in the sketch that produced it. In most
parametric CAD that is where references break; here it resolves.
"""
import facecad as fc


def rectangle(s, w, h):
    """A fully-constrained rectangle anchored at the origin."""
    L = [s.add_line(0, 0, w, 0), s.add_line(w, 0, w, h),
         s.add_line(w, h, 0, h), s.add_line(0, h, 0, 0)]
    for i in range(4):
        s.constrain(fc.Constraint.Coincident, [L[i], L[(i + 1) % 4]], [1, 0])
    s.constrain(fc.Constraint.Horizontal, [L[0]])
    s.constrain(fc.Constraint.Horizontal, [L[2]])
    s.constrain(fc.Constraint.Vertical, [L[1]])
    s.constrain(fc.Constraint.Vertical, [L[3]])
    s.constrain(fc.Constraint.CoordinateX, [L[0]], [0], 0.0)
    s.constrain(fc.Constraint.CoordinateY, [L[0]], [0], 0.0)
    dw = s.constrain(fc.Constraint.DistanceX, [L[0], L[0]], [0, 1], w)
    dh = s.constrain(fc.Constraint.DistanceY, [L[1], L[1]], [0, 1], h)
    return L, dw, dh


doc = fc.Document()

sk = doc.add_sketch()
s = doc.sketch(sk)
lines, width, height = rectangle(s, 80, 50)

d = s.solve()
print(f"sketch: dof={d.dof}  fully constrained={d.fully_constrained}")
print(f"        width is named {s.constraint(width).name!r}, "
      f"height {s.constraint(height).name!r}")

doc.add_pad(sk, 15.0, 0)
print("pad:   ", doc.recompute())
print(f"        volume={doc.body.volume:.0f}  faces={doc.body.face_count}")

# Pick the top cap and push it outward.
caps = [k for k in doc.body.faces() if k.provenance == fc.Provenance.Primitive]
walls = [k for k in doc.body.faces() if k.provenance == fc.Provenance.Generated]
print(f"        {len(caps)} caps, {len(walls)} walls, all individually named")

target = walls[0]
doc.transact("push a wall", lambda: doc.push_face(target, 6.0))
print(f"push:   volume={doc.body.volume:.0f}  "
      f"faces={doc.body.face_count} (unchanged)")

# The part that usually breaks: change the sketch under a solid reference.
def widen():
    s.set_value(width, 200.0)


print("edit:  ", doc.transact("widen the sketch", widen))
print(f"        volume={doc.body.volume:.0f}")
r = doc.body.resolve(target)
print(f"        the wall reference after the sketch edit: {r}")

# A 25x dimension swing in one edit -- no incremental stepping.
def shrink():
    s.set_value(width, 8.0)


doc.transact("shrink 25x in one edit", shrink)
print(f"shrink: volume={doc.body.volume:.0f}   (200 -> 8 in a single edit)")

fc.export_step("/tmp/bracket.step", doc.body)
print("wrote /tmp/bracket.step")
