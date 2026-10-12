#!/usr/bin/env bash
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
OUT="${1:-$HERE/out/ladder.csv}"
T="${LADDER_TIMEOUT:-420}"
echo "shape,solid,face,surftype,frac,sign,outcome,rung,why" > "$OUT"
mapfile -t FILES < <(find -L "$HERE/corpus" -type f \( -iname '*.brep' -o -iname '*.iges' \) | sort)
i=0
for f in "${FILES[@]}"; do
  i=$((i+1)); n=$(basename "$f")
  before=$(wc -l < "$OUT")
  if timeout "$T" "$HERE/out/e1_ladder" "$f" "$OUT" 2>/dev/null; then
    printf '[%2d/%2d] %-34s %d rows\n' "$i" "${#FILES[@]}" "${n:0:34}" "$(( $(wc -l < "$OUT") - before ))"
  else
    printf '[%2d/%2d] %-34s TIMEOUT\n' "$i" "${#FILES[@]}" "${n:0:34}"
  fi
done
echo DONE
