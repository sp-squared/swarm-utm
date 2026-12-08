#!/usr/bin/env bash
# Fail if any Lean source contains `sorry`, or if a headline theorem depends on an axiom beyond Lean's three
# standard ones. Run from anywhere; needs `lake build` to have succeeded (the proofs container does this).
set -euo pipefail
cd "$(dirname "$0")/../proofs"

if grep -rnE '(^|[^A-Za-z_.])sorry([^A-Za-z_]|$)' --include=*.lean UtmChecker.lean UtmProofs.lean UtmProofs/ \
     | grep -v 'Axioms.lean' | grep -vE '^[^:]+:[0-9]+:\s*(--|/-)'; then
  echo "FAIL: 'sorry' found in the Lean sources" >&2
  exit 1
fi

out=$(lake env lean UtmProofs/Axioms.lean)
echo "$out"
n=$(grep -c "^'" <<<"$out" || true)
if [[ "$n" -eq 0 ]]; then
  echo "FAIL: no '#print axioms' output (did Axioms.lean build?)" >&2
  exit 1
fi
bad=$(grep -E "^'" <<<"$out" | grep -E "depends on axioms" \
      | sed -E 's/.*\[(.*)\].*/\1/' | tr ',' '\n' | sed 's/^ *//;s/ *$//' \
      | grep -vxE 'propext|Classical.choice|Quot.sound' || true)
if [[ -n "$bad" ]]; then
  echo "FAIL: non-standard axioms (sorryAx counts): $bad" >&2
  exit 1
fi
echo "OK: $n theorems checked, only propext / Classical.choice / Quot.sound"
