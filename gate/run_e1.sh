#!/usr/bin/env bash
# E1 driver — local face-offset census over a corpus.
# Each shape runs in its own process under a timeout, so an OCCT hang or
# crash costs one shape rather than the whole run.
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
CORPUS="${1:-$HERE/corpus}"
OUT="${2:-$HERE/out/e1.csv}"
T="${E1_TIMEOUT:-300}"
mkdir -p "$(dirname "$OUT")"
echo "shape,solid,face,surftype,tangent,dist,outcome,detail" > "$OUT"
mapfile -t FILES < <(find -L "$CORPUS" -type f \
  \( -iname '*.brep' -o -iname '*.step' -o -iname '*.stp' -o -iname '*.igs' -o -iname '*.iges' \) | sort)
echo "corpus: ${#FILES[@]} files -> $OUT"
i=0
for f in "${FILES[@]}"; do
  i=$((i+1)); n=$(basename "$f")
  printf '[%3d/%3d] %-42s ' "$i" "${#FILES[@]}" "${n:0:42}"
  before=$(wc -l < "$OUT")
  if timeout "$T" "$HERE/out/e1_offset_census" "$f" "$OUT" 2>/dev/null; then
    echo "$(( $(wc -l < "$OUT") - before )) rows"
  else
    rc=$?; echo "TIMEOUT/CRASH rc=$rc"
    printf '%s,-,-,-,-,-,crashed,"rc=%s"\n' "${n%.*}" "$rc" >> "$OUT"
  fi
done
echo; "$HERE/summarize_e1.py" "$OUT"
