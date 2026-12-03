#!/usr/bin/env bash
# TEMPORARY (A/B for #579, not for merge): run the novapolicy tracking test under the
# strict and the robust execution policy, alternating the order each round, on one instance.
# Prints one RESULT line per run with the tracking error and the clock-sync value.
set -u
T="novapolicy/tests/integration/test_pipeline_live.py::test_one_step_targets_run_continuously"
ROUNDS="${AB_ROUNDS:-5}"
for i in $(seq 1 "$ROUNDS"); do
  if [ $((i % 2)) -eq 1 ]; then order="strict robust"; else order="robust strict"; fi
  for p in $order; do
    out=$(NOVA_EXECUTION_POLICY=$p python -m pytest -q -rA -p no:cacheprovider \
      --log-level=INFO -m integration "$T" 2>&1)
    verdict=$(echo "$out" | grep -oE "[0-9]+ (passed|failed)" | tail -1)
    err=$(echo "$out" | grep -oE "AssertionError: \([0-9.]+, [0-9.]+\)" | head -1)
    sync=$(echo "$out" | grep -oE "jogger_session_timestamp_ms=[0-9-]+" | head -1)
    echo "RESULT round=$i policy=$p verdict='$verdict' $err $sync"
  done
done
exit 0
