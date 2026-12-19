#!/usr/bin/env python3
"""Train a YOLO detector on the URC dataset, then export ONNX for the Jetson Orin Nano.

Run prepare_dataset.py first. Defaults suit an 8 GB laptop GPU (RTX 4070 mobile) and a
model that runs in real time on an Orin Nano with TensorRT FP16.

    yolo/py yolo/train.py                    # yolo11s, 640, 150 epochs
    yolo/py yolo/train.py --model yolo11n.pt # faster on the Jetson, less accurate
    yolo/py yolo/train.py --resume           # continue an interrupted run
"""
import argparse
from pathlib import Path

from ultralytics import YOLO

HERE = Path(__file__).resolve().parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--model', default='yolo11s.pt', help='pretrained weights (n/s/m) or a .yaml to train from scratch')
    ap.add_argument('--data', default=str(HERE / 'data/urc.yaml'))
    ap.add_argument('--imgsz', type=int, default=640, help='must match the size the engine is built at on the Jetson')
    ap.add_argument('--epochs', type=int, default=150)
    ap.add_argument('--batch', type=float, default=-1, help='-1 = auto-fit to ~60%% of GPU memory; or e.g. 16')
    ap.add_argument('--workers', type=int, default=8)
    ap.add_argument('--patience', type=int, default=30, help='stop after this many epochs with no val improvement')
    ap.add_argument('--name', default=None, help='run name (default: <model>_<imgsz>)')
    ap.add_argument('--device', default='0', help="'0' for the GPU, 'cpu' to force CPU (very slow)")
    ap.add_argument('--resume', action='store_true', help='resume the last.pt of --name')
    args = ap.parse_args()

    name = args.name or f'{Path(args.model).stem}_{args.imgsz}'
    project = HERE / 'runs'

    if args.resume:
        model = YOLO(project / name / 'weights/last.pt')
        model.train(resume=True)
    else:
        model = YOLO(args.model)
        model.train(
            data=args.data,
            imgsz=args.imgsz,
            epochs=args.epochs,
            batch=int(args.batch) if args.batch >= 1 or args.batch == -1 else args.batch,
            workers=args.workers,
            patience=args.patience,
            device=args.device,
            cache='ram',  # ~10 GB for 8k images at 640; this laptop has 62 GB
            project=str(project),
            name=name,
            exist_ok=False,
            seed=0,
            plots=True,
        )

    best = project / name / 'weights/best.pt'
    print(f'\nbest weights: {best}')

    # Final metrics on val (and test, if the dataset has one).
    m = YOLO(best)
    m.val(data=args.data, imgsz=args.imgsz, split='val', project=str(project), name=f'{name}_val')

    # ONNX is the portable hand-off. The TensorRT .engine must be built ON the Jetson:
    # engines are tied to the GPU architecture and TensorRT version they were built with.
    onnx = m.export(format='onnx', imgsz=args.imgsz, opset=17, simplify=True, dynamic=False)
    print(f'\nONNX for the Jetson: {onnx}')
    print('copy best.pt and best.onnx to the Orin, then run yolo/jetson/build_engine.sh there')


if __name__ == '__main__':
    main()
