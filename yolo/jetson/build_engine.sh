#!/usr/bin/env bash
# Build a TensorRT engine ON the Jetson Orin Nano from weights trained on the laptop.
# Engines are specific to the GPU + TensorRT version, so never copy a .engine between machines.
#
#   ./build_engine.sh best.pt   [imgsz]   # preferred: Ultralytics export (keeps class names in the engine)
#   ./build_engine.sh best.onnx [imgsz]   # fallback: trtexec, no PyTorch needed on the Jetson
#
# Run `sudo nvpmodel -m 0 && sudo jetson_clocks` first for full-speed builds and benchmarks.
set -euo pipefail

in="${1:?usage: $0 best.pt|best.onnx [imgsz]}"
imgsz="${2:-640}"
TRTEXEC=/usr/src/tensorrt/bin/trtexec

[ -f /etc/nv_tegra_release ] && echo "L4T: $(head -1 /etc/nv_tegra_release)"
dpkg -l 2>/dev/null | awk '/^ii +(tensorrt|nvidia-jetpack) /{print $2, $3}'

case "$in" in
  *.pt)
    command -v yolo >/dev/null || { echo "ultralytics not installed here; use the .onnx path or the Docker image (see yolo/README.md)"; exit 1; }
    # FP16 is the right default on Orin: ~2x faster than FP32 with negligible mAP loss.
    yolo export model="$in" format=engine half=True imgsz="$imgsz" device=0 workspace=4
    engine="${in%.pt}.engine"
    yolo val model="$engine" imgsz="$imgsz" device=0 2>/dev/null || true  # needs the dataset on the Jetson; skipped otherwise
    ;;
  *.onnx)
    engine="${in%.onnx}.engine"
    "$TRTEXEC" --onnx="$in" --saveEngine="$engine" --fp16 --memPoolSize=workspace:4096
    ;;
  *) echo "expected .pt or .onnx"; exit 1 ;;
esac

echo; echo "latency benchmark (look at 'GPU Compute Time: mean'):"
"$TRTEXEC" --loadEngine="$engine" --warmUp=500 --duration=10 2>&1 | grep -E "Throughput|GPU Compute Time" || true
echo; echo "engine: $engine"
