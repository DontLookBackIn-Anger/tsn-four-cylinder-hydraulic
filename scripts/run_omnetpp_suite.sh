#!/bin/bash
set -eo pipefail

PROJ_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OMNETPP_ROOT="${OMNETPP_ROOT:-$HOME/omnetpp-6.5.0}"
INET_PROJ="${INET_PROJ:-$HOME/inet-4.7.0}"

source "$OMNETPP_ROOT/setenv" -q

CONFIGS=(
  "ExpA_IdealBaseline"
  "ExpC_NormalEthCongested"
  "ExpD_Tsn8021Qbv"
  "ExpF_TsnGptpQbv"
  "ExpG_DualChamber3Dof"
  "ExpH_AlgoIndependentPid"
  "ExpH_AlgoCrossCoupled"
  "ExpH_AlgoSlidingMode"
  "ExpI_FaultComposite"
)

if [ "$#" -gt 0 ]; then
  CONFIGS=("$@")
fi

cd "$PROJ_DIR/simulations"
for cfg in "${CONFIGS[@]}"; do
  echo ">>> Running OMNeT++/INET config: $cfg ..."
  ok=0
  for attempt in 1 2 3; do
    if opp_run -u Cmdenv -c "$cfg" \
      -n ".:../src:$INET_PROJ/src" \
      -l "$INET_PROJ/src/INET" \
      -l "../src/libtsn-four-cylinder-hydraulic.so" \
      --result-dir=results >/dev/null 2>&1; then
      ok=1
      break
    fi
    echo "    [retry $attempt] $cfg"
  done
  if [ "$ok" -ne 1 ]; then
    echo "!!! FAILED: $cfg"
    exit 1
  fi
done

echo ">>> All OMNeT++/INET simulations finished. Summary:"
python3 "$PROJ_DIR/scripts/parse_omnetpp.py" "$PROJ_DIR/simulations/results"
