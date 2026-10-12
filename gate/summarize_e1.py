#!/usr/bin/env python3
"""Summarize the E1 census against the gate thresholds from the plan."""
import csv, sys, collections

# Faces whose offset is the hard case: curved faces that in practice are
# fillets/blends and tangent-continuous with their neighbours.
CURVED = {"Cylinder", "Torus", "Cone", "Sphere", "BSpline", "Bezier",
          "Revolution", "Extrusion", "OffsetSurf"}

def bucket(r):
    st, tang = r["surftype"], r.get("tangent") == "1"
    if st == "Plane":
        return "planar (tangent)" if tang else "planar"
    if st in CURVED:
        return "curved (tangent)" if tang else "curved"
    return "other"

def main(path):
    rows = list(csv.DictReader(open(path)))
    attempts = [r for r in rows if r["outcome"] not in
                ("loadfail", "crashed", "skipped-scale")]
    infra = collections.Counter(r["outcome"] for r in rows
                                if r["outcome"] in ("loadfail", "crashed", "skipped-scale"))

    by = collections.defaultdict(collections.Counter)
    for r in attempts:
        by[bucket(r)][r["outcome"]] += 1

    print(f"\n{'='*66}\nE1 — OCCT local face-offset census\n{'='*66}")
    print(f"shapes: {len(set(r['shape'] for r in rows))}   "
          f"attempts: {len(attempts)}   "
          f"infra: {dict(infra) or '{}'}\n")

    print(f"{'bucket':<16}{'n':>7}{'success':>10}{'rate':>9}   failure modes")
    print("-"*66)
    rates = {}
    for b in ("planar", "planar (tangent)", "curved", "curved (tangent)", "other"):
        c = by.get(b)
        if not c:
            continue
        n = sum(c.values()); ok = c["success"]
        rate = 100.0*ok/n if n else 0.0
        rates[b] = rate
        modes = ", ".join(f"{k}={v}" for k, v in c.most_common() if k != "success")
        print(f"{b:<16}{n:>7}{ok:>10}{rate:>8.1f}%   {modes or '-'}")

    print(f"\n{'-'*66}\nGATE (from the plan)")
    def blend(*ks):
        ns = [(by[k], sum(by[k].values())) for k in ks if k in by]
        tot = sum(n for _, n in ns)
        return (100.0*sum(c["success"] for c, _ in ns)/tot) if tot else None
    p = blend("planar", "planar (tangent)")
    c = blend("curved", "curved (tangent)")
    if p is None:
        print("  inconclusive: no planar attempts recorded"); return
    print(f"  planar         {p:5.1f}%  threshold >=90%   "
          f"{'PASS' if p>=90 else ('MARGINAL' if p>=85 else 'FAIL')}")
    if c is not None:
        print(f"  curved/tangent {c:5.1f}%  threshold >=75%   "
              f"{'PASS' if c>=75 else ('MARGINAL' if c>=60 else 'FAIL')}")
    print()
    if p < 85:
        print("  VERDICT: NO-GO. OCCT cannot reliably move a planar face.")
        print("           The honest move is to upstream the pick-priority fix and stop.")
    elif c is not None and c < 60:
        print("  VERDICT: GO, planar-first. Scope v1 to planar push-pull;")
        print("           curved/fillet faces are not dependable on this kernel.")
    else:
        print("  VERDICT: GO.")
    print()

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else "out/e1.csv")
