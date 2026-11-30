#!/usr/bin/env bash
# Finite elements on every re-made part, one process per joint (a crash in the native solver loses one joint, not
# the queue), one at a time (the machine cuts power under long full-core loads). Log: .tmp/fea_all.log
#   bash tools/fea_all.sh [joint ...]
cd "$(dirname "$0")/.." || exit 1
PY=${PYTHON:-python}
JOINTS="$*"
if [ -z "$JOINTS" ]; then
  JOINTS=$($PY -c "import json; print(' '.join(s['joint'] for s in json.load(open('out/cad/redesign.json'))['slots']))")
fi
mkdir -p .tmp && : > .tmp/fea_all.log
for j in $JOINTS; do
  for attempt in 1 2; do
    $PY tools/fea_parts.py "$j" 2>&1 | grep -v C_CONTIGUOUS >> .tmp/fea_all.log
    code=${PIPESTATUS[0]}
    if [ "$code" = "0" ]; then break; fi
    echo "[$j] exit $code (attempt $attempt)" >> .tmp/fea_all.log
  done
  sleep 20   # let the CPU cool between joints
done
echo "fea_all done" >> .tmp/fea_all.log
