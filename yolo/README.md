# YOLO detector for the URC dataset → Jetson Orin Nano

Train on the laptop (RTX 4070 mobile, 8 GB). Export ONNX. Build a TensorRT FP16 engine on the Orin.

```
laptop:  prepare_dataset.py → train.py → runs/<name>/weights/best.pt + best.onnx
                                                    │  scp
Orin:    jetson/build_engine.sh best.pt   →  best.engine (TensorRT FP16) + latency benchmark
```

## Laptop setup (done once)

- Python venv: `~/.venvs/yolo` (torch with CUDA, ultralytics, onnx, onnxruntime). Lives outside the repo.
- NVIDIA driver: needs a kernel module that matches the running kernel. If `nvidia-smi` fails after a
  kernel update: `sudo apt install linux-modules-nvidia-595-open-generic && sudo reboot`.
  This is the 24.04 meta-package. The old `...-generic-hwe-22.04` one stopped following kernel updates.

## 1. Check the dataset and write the data yaml

```bash
yolo/py yolo/prepare_dataset.py        # default root: ~/Pictures/URC_dataset/dataset
```

The script checks image/label pairing, class ids and box coordinates, and prints boxes per class.
It writes `data/urc.yaml` plus file lists. If the dataset has no `valid/` split, it holds out 15% of
`train`. Augmented copies of one photo (`*.rf.<hash>.jpg`) stay on the same side of that split.
A nonzero exit means the labels need fixing first.

## 1b. (Optional) Add targeted training images

```bash
yolo/py yolo/augment_dataset.py     # writes ~/Pictures/URC_dataset/augmented/train + data/urc_aug.yaml
```

Adds about 4,700 training-only images aimed at the first model's weak spots. Valid/test are
untouched, so scores stay comparable:
- 90°-rotated copies of upright-bottle and hammer photos (sideways bottles were missed)
- far-away hammers and bottles, cut along their outline and blended onto real field photos
  (small hammers were missed)

Examples with boxes drawn: `~/Pictures/URC_dataset/augmented/examples/`. Train on it with
`--data yolo/data/urc_aug.yaml --name yolo11s_640_aug`.

## 2. Train

```bash
yolo/py yolo/train.py                     # yolo11s @ 640, up to 150 epochs, early stop
yolo/py yolo/train.py --model yolo11n.pt  # smaller/faster variant
yolo/py yolo/train.py --resume            # after an interruption
```

Results land in `yolo/runs/<model>_<imgsz>/`: `results.png`, the confusion matrix and val predictions.
Weights are in `weights/best.pt`. The script finishes by validating and exporting `best.onnx`.
Monitor live with `nvidia-smi -l 2` (GPU) and `results.csv`.

### Choosing the model for the Orin Nano

| model   | params | when to use |
|---------|--------|-------------|
| yolo11n | 2.6 M  | many cameras, or another heavy workload on the GPU (mapping/nav) |
| yolo11s | 9.4 M  | **default**: real-time at 640 with TensorRT FP16 and clearly better mAP than n |
| yolo11m | 20 M   | only if s misses small/far objects and you can accept a lower frame rate |

Measure on the actual Orin with `build_engine.sh`: it prints TensorRT latency. `imgsz` must match
between training and the engine. The camera streams 640×480, so 640 is the natural size. Train at
960 only if objects are tiny at range.

## 3. Deploy on the Orin

```bash
scp yolo/runs/yolo11s_640/weights/best.{pt,onnx} <orin>:~/yolo/
# on the Orin:
sudo nvpmodel -m 0 && sudo jetson_clocks     # max performance mode
./build_engine.sh ~/yolo/best.pt             # or best.onnx if ultralytics isn't installed there
```

Ways to run Ultralytics on the Orin:

- **Docker (easiest)**: `sudo docker run -it --ipc=host --runtime=nvidia -v ~/yolo:/yolo ultralytics/ultralytics:latest-jetson-jetpack6`
  ships with CUDA PyTorch already matched to JetPack 6.
- **Native**: `pip install ultralytics`. Do **not** keep the CPU-only PyTorch pip pulls in: install
  NVIDIA's Jetson PyTorch wheel for your JetPack version (see the Ultralytics "NVIDIA Jetson" guide).
- **No PyTorch**: build from `best.onnx` with `trtexec` (ships with JetPack) and run the engine
  directly from a TensorRT ROS 2 node.

Inference with the engine: `YOLO("best.engine").predict(frame, imgsz=640, half=True)`.
