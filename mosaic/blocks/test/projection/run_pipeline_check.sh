#!/bin/bash
# Projection blocks in the laptop MOSAIC (Windows .NET), fed by send_fake_inputs.py over UDP; outputs compared with
# numpy (make_pipeline_check.py). Needs the pipeline runner built against a MOSAIC clone that has the blocks
# (see ../replay and ../../README.md).
#   run_pipeline_check.sh <runner dll, Windows path> <work dir, Windows path>
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
RUNNER=$1; WORK=$2; work=$(wslpath "$WORK")
rm -rf "$work"; mkdir -p "$work"
python3 "$here/make_pipeline_check.py" write "$work" "$WORK" "$here/../../../../projection/body_model_mobl_arms.json"
cp "$here/send_fake_inputs.py" "$work/"
(sleep 4; python.exe "$WORK\\send_fake_inputs.py") &
cmd.exe /c "dotnet $RUNNER $WORK\\pipeline.json 14" 2>&1 | tr -d '\r' | grep -v '^\s*$'
wait
python3 "$here/make_pipeline_check.py" check "$work"
