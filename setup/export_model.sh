#!/usr/bin/env bash
# Reproduce the deployment-selected COCO ONNX with the detector's own exporter.
set -euo pipefail
sim=$(cd "$(dirname "$0")/.." && pwd)
workspace=$(dirname "$sim")
models=$sim/.local/models
tools=$sim/.local/export-tools
mkdir -p "$models" "$tools"
"$sim/setup/verify_sources.py"
readarray -t model < <(git -C "$workspace/robot_deployment" show "$(cat "$sim/deployment.commit")":sources.json |
    python3 -c 'import json, sys; m=json.load(sys.stdin)["models"]["coco"]; print(m["checkpoint_url"], m["checkpoint_sha256"], m["onnx_sha256"], m["exporter"], m["requirements"], sep="\n")')
if [[ -f $models/coco.onnx ]]; then
    echo "${model[2]}  $models/coco.onnx" | sha256sum --check
    exit 0
fi
checkpoint=$models/yolov8n.pt
if ! echo "${model[1]}  $checkpoint" | sha256sum --check --status 2>/dev/null; then
    wget --no-verbose --continue "${model[0]}" -O "$checkpoint.part"
    echo "${model[1]}  $checkpoint.part" | sha256sum --check
    mv "$checkpoint.part" "$checkpoint"
fi
if [[ ! -x $tools/venv/bin/python ]]; then
    python3.12 -m venv --without-pip "$tools/venv"
fi
if [[ ! -x $tools/uv ]]; then
    wget --no-verbose -O "$tools/uv.tar.gz" \
        https://github.com/astral-sh/uv/releases/download/0.13.10/uv-x86_64-unknown-linux-gnu.tar.gz
    echo "bf65ac1a0af10f92c522d91ac096c7c0a39657647b155577e7836c2cbbb4526c  $tools/uv.tar.gz" | sha256sum --check
    tar -xzf "$tools/uv.tar.gz" -C "$tools" --strip-components=1 uv-x86_64-unknown-linux-gnu/uv
fi
"$tools/uv" pip install --cache-dir "$tools/cache" --python "$tools/venv/bin/python" \
    --index-url https://pypi.org/simple -r "$workspace/${model[4]}" pip
export MPLCONFIGDIR="$tools/matplotlib"
out=$(mktemp -d "$models/export.XXXXXXXX")
"$tools/venv/bin/python" "$workspace/${model[3]}" --weights "$checkpoint" --output "$out/artifacts"
echo "${model[2]}  $out/artifacts/yolov8n.onnx" | sha256sum --check
cmp "$out/artifacts/yolov8n-coco80.json" "$workspace/rgbd_object_detector/models/yolov8n-coco80.json"
ln -s "$out/artifacts/yolov8n.onnx" "$models/coco.onnx"
