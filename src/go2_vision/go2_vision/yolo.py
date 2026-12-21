"""
YOLO object detection (YOLOv8/YOLO11 output layout) with one of three backends:

    tensorrt     a .engine built on the Jetson (build_engine.sh). Needs the tensorrt Python
                 package (JetPack) and cuda-bindings. No PyTorch.
    onnxruntime  a .onnx; uses CUDA/TensorRT if onnxruntime has them, else the CPU (slow).
    ultralytics  anything Ultralytics loads (.pt, .engine, .onnx). Needs ultralytics and torch.

tensorrt and onnxruntime share the pre- and post-processing below, so testing one with
onnxruntime on the laptop tests all of it except the TensorRT call itself.
"""
import ast
import json
import os
import struct

import cv2
import numpy as np


class Detection:
    __slots__ = ('cls', 'name', 'conf', 'box')

    def __init__(self, cls, name, conf, box):
        self.cls, self.name, self.conf = int(cls), name, float(conf)
        self.box = tuple(float(v) for v in box)     # x1, y1, x2, y2 in image pixels

    def __repr__(self):
        return f'{self.name} {self.conf:.2f} {[round(v) for v in self.box]}'


def letterbox(image, size):
    """Scaled to fit size x size, padded grey in the middle, as Ultralytics does."""
    h, w = image.shape[:2]
    scale = min(size / h, size / w)
    nh, nw = round(h * scale), round(w * scale)
    top, left = (size - nh) // 2, (size - nw) // 2
    out = np.full((size, size, 3), 114, np.uint8)
    out[top:top + nh, left:left + nw] = cv2.resize(image, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out, scale, left, top


def to_blob(boxed_bgr):
    """HWC BGR uint8 → NCHW RGB float32 0..1."""
    return np.ascontiguousarray(boxed_bgr[None, :, :, ::-1].transpose(0, 3, 1, 2), np.float32) / 255.0


def decode(out, names, conf, iou, scale, left, top, width, height):
    """
    Raw output (1, 4 + classes, anchors), boxes as centre x, y, w, h on the letterboxed
    image → detections on the original image, after per-class non-maximum suppression.
    """
    out = np.asarray(out, np.float32).reshape(out.shape[-2], out.shape[-1])
    if out.shape[0] > out.shape[1]:       # some exports are (anchors, 4 + classes)
        out = out.T
    scores = out[4:]
    cls = scores.argmax(0)
    best = scores[cls, np.arange(scores.shape[1])]
    keep = best >= conf
    if not keep.any():
        return []
    cx, cy, w, h = out[:4, keep]
    cls, best = cls[keep], best[keep]
    x1 = np.clip((cx - w / 2 - left) / scale, 0, width)
    y1 = np.clip((cy - h / 2 - top) / scale, 0, height)
    x2 = np.clip((cx + w / 2 - left) / scale, 0, width)
    y2 = np.clip((cy + h / 2 - top) / scale, 0, height)
    # Shifted apart by class, so boxes of different classes never suppress each other
    shift = cls * 10000.0
    rects = np.stack([x1 + shift, y1, x2 - x1, y2 - y1], 1).tolist()
    picked = cv2.dnn.NMSBoxes(rects, best.tolist(), conf, iou)
    return [Detection(cls[i], names.get(int(cls[i]), str(cls[i])), best[i], (x1[i], y1[i], x2[i], y2[i]))
            for i in np.array(picked).reshape(-1)]


def parse_names(value):
    """{0: 'water bottle', ...} from a dict, its text, or 'water bottle, orange mallet'."""
    if isinstance(value, dict):
        return {int(k): str(v) for k, v in value.items()}
    text = str(value).strip()
    if text.startswith('{'):
        return {int(k): str(v) for k, v in ast.literal_eval(text).items()}
    return {i: n.strip() for i, n in enumerate(text.split(',')) if n.strip()}


class TensorRTBackend:
    def __init__(self, path):
        import tensorrt as trt
        try:
            from cuda.bindings import runtime as cudart       # cuda-bindings (12.6 and later)
        except ImportError:
            from cuda import cudart                           # older cuda-python
        self._cudart = cudart
        with open(path, 'rb') as f:
            data = f.read()
        self.meta = {}
        # Ultralytics puts its metadata in front of the engine: length, then JSON
        n = struct.unpack('<i', data[:4])[0] if len(data) > 4 else 0
        if 0 < n < 100000:
            try:
                self.meta = json.loads(data[4:4 + n].decode())
                data = data[4 + n:]
            except (UnicodeDecodeError, ValueError):
                pass
        self._logger = trt.Logger(trt.Logger.WARNING)
        self._engine = trt.Runtime(self._logger).deserialize_cuda_engine(data)
        if self._engine is None:
            raise RuntimeError(f'{path} is not an engine for this GPU and TensorRT version; '
                               'build it on this Jetson with build_engine.sh')
        self._context = self._engine.create_execution_context()
        self._stream = self._check(cudart.cudaStreamCreate())
        self._buffers = {}
        for i in range(self._engine.num_io_tensors):
            name = self._engine.get_tensor_name(i)
            shape = tuple(self._engine.get_tensor_shape(name))
            dtype = np.dtype(trt.nptype(self._engine.get_tensor_dtype(name)))
            host = np.empty(shape, dtype)
            device = self._check(cudart.cudaMalloc(host.nbytes))
            self._context.set_tensor_address(name, device)
            is_input = self._engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT
            self._buffers[name] = (host, device, is_input)
        self._input = next(n for n, b in self._buffers.items() if b[2])
        self._output = next(n for n, b in self._buffers.items() if not b[2])
        self.size = self._buffers[self._input][0].shape[-1]

    def _check(self, result):
        err, *value = result if isinstance(result, tuple) else (result,)
        if int(err) != 0:
            raise RuntimeError(f'CUDA error {err}')
        return value[0] if value else None

    def __call__(self, blob):
        cudart, kind = self._cudart, self._cudart.cudaMemcpyKind
        host, device, _ = self._buffers[self._input]
        host[...] = blob.astype(host.dtype)
        self._check(cudart.cudaMemcpyAsync(device, host.ctypes.data, host.nbytes,
                                           kind.cudaMemcpyHostToDevice, self._stream))
        if not self._context.execute_async_v3(self._stream):     # else the last result would come back
            raise RuntimeError('TensorRT could not run the model')
        out, out_device, _ = self._buffers[self._output]
        self._check(cudart.cudaMemcpyAsync(out.ctypes.data, out_device, out.nbytes,
                                           kind.cudaMemcpyDeviceToHost, self._stream))
        self._check(cudart.cudaStreamSynchronize(self._stream))
        return out.astype(np.float32)


class OnnxBackend:
    def __init__(self, path):
        import onnxruntime as ort
        wanted = ['TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider']
        have = ort.get_available_providers()
        self._session = ort.InferenceSession(path, providers=[p for p in wanted if p in have])
        self.provider = self._session.get_providers()[0]
        self.meta = self._session.get_modelmeta().custom_metadata_map
        inp = self._session.get_inputs()[0]
        self._input, self.size = inp.name, int(inp.shape[-1])
        self._half = 'float16' in inp.type

    def __call__(self, blob):
        return self._session.run(None, {self._input: blob.astype(np.float16) if self._half else blob})[0]


class Yolo:
    """detect(bgr image) → [Detection]."""

    def __init__(self, path, backend='auto', names=None, conf=0.4, iou=0.5):
        path = os.path.expanduser(path)
        if not os.path.exists(path):
            raise FileNotFoundError(f'No model at {path}')
        ext = os.path.splitext(path)[1]
        if backend == 'auto':
            backend = {'.engine': 'tensorrt', '.onnx': 'onnxruntime'}.get(ext, 'ultralytics')
        self.backend, self.conf, self.iou = backend, conf, iou
        if backend == 'ultralytics':
            from ultralytics import YOLO
            self._model = YOLO(path, task='detect')
            meta_names = self._model.names
            self.size = 640
        else:
            self._run = TensorRTBackend(path) if backend == 'tensorrt' else OnnxBackend(path)
            meta_names = self._run.meta.get('names')
            self.size = self._run.size
            if backend == 'onnxruntime':
                self.backend += f' ({self._run.provider})'
        # The model's own names win; trtexec engines have none
        self.names = parse_names(meta_names) if meta_names else parse_names(names or '')

    def detect(self, bgr):
        h, w = bgr.shape[:2]
        if self.backend == 'ultralytics':
            r = self._model.predict(bgr, imgsz=self.size, conf=self.conf, iou=self.iou, verbose=False)[0]
            b = r.boxes
            return [Detection(c, self.names.get(int(c), str(int(c))), s, box) for c, s, box in
                    zip(b.cls.cpu().numpy(), b.conf.cpu().numpy(), b.xyxy.cpu().numpy())]
        boxed, scale, left, top = letterbox(bgr, self.size)
        return decode(self._run(to_blob(boxed)), self.names, self.conf, self.iou, scale, left, top, w, h)
