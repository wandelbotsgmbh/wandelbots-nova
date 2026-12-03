#!/usr/bin/env bash
# TEMPORARY (A/B for #579, not for merge): run the novapolicy tracking test under the
# strict and the robust execution policy, alternating the order each round, on one instance.
# Round 2: the whole test_pipeline_live module (shared ur10e fixture), as in the full suite.
set -u
T="novapolicy/tests/integration/test_pipeline_live.py"
ROUNDS="${AB_ROUNDS:-4}"
for i in $(seq 1 "$ROUNDS"); do
  if [ $((i % 2)) -eq 1 ]; then order="strict robust"; else order="robust strict"; fi
  for p in $order; do
    out=$(NOVA_EXECUTION_POLICY=$p python -m pytest -q -rA -p no:cacheprovider \
      --log-level=INFO -m integration "$T" 2>&1)
    verdict=$(echo "$out" | grep -E "^=+ .* in [0-9.]+s" | tail -1 | sed -E 's/=+//g; s/ in [0-9.]+s.*//')
    err=$(echo "$out" | grep -E "^FAILED " | sed -E 's/.*:://; s/ - AssertionError: / /' | tr '\n' ';')
    sync=$(echo "$out" | grep -oE "jogger_session_timestamp_ms=[0-9-]+" | head -1)
    echo "RESULT round=$i policy=$p verdict='$verdict' $err $sync"
  done
done
exit 0
