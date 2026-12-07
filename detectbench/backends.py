"""Backends: one interface over TensorRT engines (headline numbers) and PyTorch reference rows.

TrtBackend runs engines with explicit pre/post-processing, so the pipeline times resize, normalize,
inference and decode separately. TensorRT execution is synchronized before infer() returns, so the
pipeline's wall-clock stage times include the GPU work.

Torch backends are references: ultralytics/rfdetr fold pre- and post-processing into predict(), so
those rows are timed as one unit (integrated=True) and the report marks their decode as in-model.

Heavy imports (tensorrt, torch, ultralytics, rfdetr, onnxruntime) are lazy: this module imports
cleanly on machines that have none of them.
"""
from __future__ import annotations

import json
import shutil
import time
from pathlib import Path

import numpy as np

from .config import BenchConfig, ModelSpec
from .decode import _finish  # zero-shot filter + coord map-back, shared with the decoders
from .models import COCO_91_CLASSES, COCO_CLASSES, artifact_path, onnx_path


class Backend:
    """infer(blob) -> raw outputs (dict name -> np.ndarray), or infer_frame(frame) for integrated."""
    integrated = False

    def infer(self, blob: np.ndarray) -> dict:
        raise NotImplementedError

    def infer_frame(self, frame_bgr: np.ndarray) -> np.ndarray:
        raise NotImplementedError

    def describe(self) -> dict:
        return {}

    def close(self) -> None:
        pass


def _read_engine_bytes(path: Path) -> tuple[bytes, dict]:
    """Ultralytics .engine files carry a 4-byte length + JSON metadata header before the engine."""
    data = path.read_bytes()
    if len(data) > 8:
        n = int.from_bytes(data[:4], "little")
        if 0 < n < 1_000_000:
            try:
                meta = json.loads(data[4:4 + n])
                return data[4 + n:], meta
            except (ValueError, UnicodeDecodeError):
                pass
    return data, {}


class TrtBackend(Backend):
    """TensorRT engine via the TRT 10 Python API, with a TRT 8/9 execute_v2 fallback."""

    def __init__(self, artifact: Path):
        import tensorrt as trt
        import torch
        self.artifact = Path(artifact)
        self._torch = torch
        engine_bytes, self.metadata = _read_engine_bytes(self.artifact)
        logger = trt.Logger(trt.Logger.WARNING)
        self.engine = trt.Runtime(logger).deserialize_cuda_engine(engine_bytes)
        if self.engine is None:
            raise RuntimeError(f"could not deserialize {self.artifact} "
                               f"(engine is built for one GPU + TensorRT version; rebuild it here)")
        self.ctx = self.engine.create_execution_context()
        self.names = [self.engine.get_tensor_name(i) for i in range(self.engine.num_io_tensors)]
        self.inputs = [n for n in self.names
                       if self.engine.get_tensor_mode(n) == trt.TensorIOMode.INPUT]
        self.outputs = [n for n in self.names if n not in self.inputs]
        self.in_name = self.inputs[0]
        self.in_shape = tuple(self.engine.get_tensor_shape(self.in_name))
        shapes = {n: tuple(self.engine.get_tensor_shape(n)) for n in self.names}
        if any(d < 0 for s in shapes.values() for d in s):
            raise RuntimeError(f"{self.artifact.name} is a dynamic-shape engine; rebuild it with "
                               f"dynamic=False (the benchmark runs fixed shapes, batch 1)")
        self._dev = {n: torch.empty(s, dtype=torch.float32, device="cuda")
                     for n, s in shapes.items()}
        for n, t in self._dev.items():
            self.ctx.set_tensor_address(n, t.data_ptr())

    def infer(self, blob: np.ndarray) -> dict:
        torch = self._torch
        x = torch.from_numpy(np.ascontiguousarray(blob, dtype=np.float32)).cuda()
        if tuple(x.shape) != tuple(self._dev[self.in_name].shape):
            raise ValueError(f"engine {self.artifact.name} expects input "
                             f"{tuple(self._dev[self.in_name].shape)}, got {tuple(x.shape)}")
        self._dev[self.in_name].copy_(x)
        stream = torch.cuda.current_stream().cuda_stream
        if hasattr(self.ctx, "execute_v3"):
            ok = self.ctx.execute_v3(stream)
        else:  # TRT < 10
            ok = self.ctx.execute_v2([self._dev[n].data_ptr() for n in self.names])
        if not ok:
            raise RuntimeError("TensorRT execution failed")
        torch.cuda.synchronize()
        return {n: self._dev[n].cpu().numpy() for n in self.outputs}

    def describe(self) -> dict:
        return {"runtime": "tensorrt", "artifact": str(self.artifact),
                "artifact_mb": round(self.artifact.stat().st_size / 1e6, 1),
                "input_shape": list(self.in_shape),
                "output_shapes": {n: list(self.engine.get_tensor_shape(n)) for n in self.outputs},
                "engine_metadata": self.metadata}

    def close(self) -> None:
        self.ctx = self.engine = None


class OnnxBackend(Backend):
    """ONNX Runtime: the fallback where TensorRT is unavailable (dev machines, CPU-only)."""

    def __init__(self, onnx_file: Path):
        import onnxruntime as ort
        self.artifact = Path(onnx_file)
        providers = [p for p in ("TensorrtExecutionProvider", "CUDAExecutionProvider",
                                 "CPUExecutionProvider")
                     if p in ort.get_available_providers()]
        self.sess = ort.InferenceSession(str(onnx_file), providers=providers)
        self.in_name = self.sess.get_inputs()[0].name

    def infer(self, blob: np.ndarray) -> dict:
        outs = self.sess.run(None, {self.in_name: np.ascontiguousarray(blob, dtype=np.float32)})
        return {o.name: v for o, v in zip(self.sess.get_outputs(), outs)}

    @staticmethod
    def _shape(t) -> list:
        return [d if isinstance(d, int) else -1 for d in t.shape]

    def describe(self) -> dict:
        return {"runtime": "onnxruntime", "artifact": str(self.artifact),
                "artifact_mb": round(self.artifact.stat().st_size / 1e6, 1),
                "providers": self.sess.get_providers(),
                "input_shape": self._shape(self.sess.get_inputs()[0]),
                "output_shapes": {o.name: self._shape(o) for o in self.sess.get_outputs()}}


class TorchYoloBackend(Backend):
    """Reference row: ultralytics PyTorch predict() (pre/post-processing inside the library)."""
    integrated = True

    def __init__(self, spec: ModelSpec, score_thr: float):
        from ultralytics import YOLO
        self.model = YOLO(spec.weights)
        self.spec = spec
        self.score_thr = score_thr

    def infer_frame(self, frame_bgr: np.ndarray) -> np.ndarray:
        r = self.model.predict(frame_bgr, imgsz=self.spec.imgsz, conf=self.score_thr,
                               verbose=False)[0]
        names = list((r.names or COCO_CLASSES).values()) if isinstance(r.names, dict) \
            else list(r.names or COCO_CLASSES)
        if r.boxes is None or len(r.boxes) == 0:
            return np.zeros((0, 6), dtype=np.float32)
        b = r.boxes
        xyxy = b.xyxy.cpu().numpy()
        conf = b.conf.cpu().numpy()
        cls = b.cls.cpu().numpy().astype(int)
        meta = _identity_meta(frame_bgr)
        return _finish(xyxy, conf, cls, meta, 0.0, names, self._keep)

    _keep: set = frozenset()

    def set_keep(self, keep_names: set[str]) -> None:
        self._keep = set(keep_names)

    def describe(self) -> dict:
        return {"runtime": "pytorch", "weights": self.spec.weights, "integrated_prepost": True}


class TorchRfdetrBackend(Backend):
    """Reference row: rfdetr PyTorch predict() (pre/post-processing inside the library)."""
    integrated = True

    def __init__(self, spec: ModelSpec, score_thr: float):
        from rfdetr import RFDETRNano
        self.model = RFDETRNano()
        self.score_thr = score_thr

    def infer_frame(self, frame_bgr: np.ndarray) -> np.ndarray:
        import cv2
        det = self.model.predict(cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB),
                                 threshold=self.score_thr)
        if det is None or len(det) == 0:
            return np.zeros((0, 6), dtype=np.float32)
        meta = _identity_meta(frame_bgr)
        return _finish(det.xyxy, det.confidence, det.class_id, meta, 0.0,
                       COCO_91_CLASSES, self._keep)  # rfdetr class ids are the COCO 91-id space

    _keep: set = frozenset()

    def set_keep(self, keep_names: set[str]) -> None:
        self._keep = set(keep_names)

    def describe(self) -> dict:
        return {"runtime": "pytorch", "weights": "rfdetr nano (auto)", "integrated_prepost": True}


def _identity_meta(frame_bgr: np.ndarray):
    from .decode import PreMeta
    h, w = frame_bgr.shape[:2]
    return PreMeta(orig_w=w, orig_h=h, in_w=w, in_h=h, scale_x=1.0, scale_y=1.0)


def load_backend(cfg: BenchConfig, spec: ModelSpec, precision: str,
                 runtime: str = "auto") -> Backend:
    """fp32/int8 -> the exported artifact; 'torch' -> PyTorch reference row.

    runtime: "trt" (TensorRT engine), "onnx" (ONNX Runtime), or "auto" (trt if the engine
    exists, else onnx).
    """
    if precision == "torch":
        backend = (TorchYoloBackend if spec.family == "yolo" else TorchRfdetrBackend)(
            spec, cfg.score_threshold)
        backend.set_keep(set(cfg.zero_shot_map))
        return backend
    if runtime == "auto":
        if artifact_path(cfg.out_root, spec, precision, "trt").exists():
            runtime = "trt"
        else:
            runtime = "onnx"
    artifact = artifact_path(cfg.out_root, spec, precision, runtime)
    if not artifact.exists():
        raise FileNotFoundError(
            f"no {runtime} artifact at {artifact}; run scripts/detect_export.py "
            f"--model {spec.name} --precision {precision} --runtime {runtime} first")
    return TrtBackend(artifact) if runtime == "trt" else OnnxBackend(artifact)


def native_imgsz(spec: ModelSpec) -> int:
    """The model's native input size: config value, or read from the framework at export time."""
    if spec.imgsz:
        return int(spec.imgsz)
    if spec.family == "rfdetr":
        from rfdetr import RFDETRNano
        model = RFDETRNano()
        for attr in ("resolution", "imgsz", "img_size"):
            v = getattr(getattr(model, "config", None), attr, None) or getattr(model, attr, None)
            if v:
                return int(v)
        return 384  # RF-DETR Nano's published default
    return 640


def export_model(cfg: BenchConfig, spec: ModelSpec, precision: str,
                 runtime: str = "trt") -> Path:
    """Build the artifact for one config. INT8 calibrates on the dataset's calib dir."""
    from .dataset import calibration_dir, calibration_yaml
    out = artifact_path(cfg.out_root, spec, precision, runtime)
    out.parent.mkdir(parents=True, exist_ok=True)
    imgsz = native_imgsz(spec)
    if runtime == "onnx":
        _export_onnx(cfg, spec, precision, imgsz, calibration_dir(cfg), out)
    elif spec.family == "yolo":
        _export_yolo(cfg, spec, precision, imgsz, calibration_yaml(cfg), out)
    else:
        _export_rfdetr(cfg, spec, precision, calibration_dir(cfg), out)
    sidecar = out.with_suffix(out.suffix + ".json")
    sidecar.write_text(json.dumps({
        "model": spec.name, "family": spec.family, "precision": precision,
        "runtime": runtime, "imgsz": imgsz,
        "exported_at": time.strftime("%Y-%m-%d %H:%M:%S"),
        "calibration_images": cfg.calibration_images if precision == "int8" else 0,
    }, indent=1))
    return out


def _export_onnx(cfg: BenchConfig, spec: ModelSpec, precision: str, imgsz: int,
                 calib_dir: Path, out: Path) -> None:
    """FP32: the framework's ONNX export. INT8: static QDQ quantization (entropy calibration)
    of that graph — the TensorRT-free INT8 path for dev machines and CPU."""
    fp32_onnx = out.parent / f"{spec.name}_fp32.onnx"
    if precision == "fp32" or not fp32_onnx.exists():
        search_dirs = (out.parent, Path.cwd(), Path.cwd() / "output")  # rfdetr writes ./output/
        before = {p for d in search_dirs for p in d.glob("*.onnx")}
        if spec.family == "yolo":
            from ultralytics import YOLO
            produced = Path(YOLO(spec.weights).export(format="onnx", imgsz=imgsz, batch=1))
        else:
            from rfdetr import RFDETRNano
            RFDETRNano().export(format="onnx")
            candidates = [p for d in search_dirs for p in d.glob("*.onnx") if p not in before]
            if not candidates:  # a previous run already exported it: reuse the rfdetr file
                candidates = [p for d in search_dirs for p in d.glob("*.onnx")
                              if "rfdetr" in p.name]
            produced = max(candidates, key=lambda p: p.stat().st_mtime)
        if produced.resolve() != fp32_onnx.resolve():
            shutil.move(str(produced), fp32_onnx)
    if precision == "fp32":
        if out.resolve() != fp32_onnx.resolve():
            shutil.copy2(fp32_onnx, out)
        return
    _quantize_int8(fp32_onnx, out, calib_dir, spec, imgsz, cfg.onnx_calibration_images)


def _quantize_int8(fp32_onnx: Path, out: Path, calib_dir: Path, spec: ModelSpec,
                   imgsz: int, n_calib: int) -> None:
    import onnxruntime as ort
    from onnxruntime.quantization import (CalibrationDataReader, CalibrationMethod,
                                          QuantFormat, QuantType, quantize_static)
    from .preprocess import PREPROCESS
    pre_fn = PREPROCESS[spec.family]

    class Reader(CalibrationDataReader):
        """Feeds preprocessed calibration blobs lazily (one image in memory at a time)."""
        def __init__(self, images, input_name):
            self.input_name = input_name
            self.images = images
            self.i = 0

        def get_next(self):
            if self.i >= len(self.images):
                return None
            blob, _ = pre_fn(_read_bgr(self.images[self.i]), imgsz)
            self.i += 1
            return {self.input_name: blob}

    images = sorted(p for p in calib_dir.iterdir()
                    if p.suffix.lower() in (".jpg", ".jpeg", ".png"))[:n_calib]
    input_name = ort.InferenceSession(str(fp32_onnx),
                                      providers=["CPUExecutionProvider"]).get_inputs()[0].name
    # MinMax, not Entropy: ORT's Entropy calibrator buffers intermediate tensors for every
    # calibration image (tens of GB at 640px); MinMax keeps running min/max only and matches
    # TensorRT's own GPU default. The Jetson/TensorRT path uses entropy natively.
    quantize_static(str(fp32_onnx), str(out), Reader(images, input_name),
                    quant_format=QuantFormat.QDQ,
                    activation_type=QuantType.QUInt8, weight_type=QuantType.QInt8,
                    calibrate_method=CalibrationMethod.MinMax,
                    nodes_to_exclude=_head_nodes(fp32_onnx))


def _head_nodes(fp32_onnx: Path) -> list[str]:
    """Nodes that produce the graph outputs (and the head convs behind a final Concat/Reshape).

    Detection heads mix box coordinates (0..1000+) and class scores (0..1) in one tensor;
    per-tensor INT8 scales tuned to the coordinates crush the scores to zero. Keeping the head
    in FP32 is the standard fix (TensorRT does the equivalent per-layer fallback itself).
    """
    import onnx
    graph = onnx.load(str(fp32_onnx)).graph
    producer = {o: n for n in graph.node for o in n.output}
    exclude = set()
    for out in graph.output:
        node = producer.get(out.name)
        if node is None:
            continue
        exclude.add(node.name)
        if node.op_type in ("Concat", "Split", "Slice", "Transpose", "Reshape", "Gather"):
            for inp in node.input:
                parent = producer.get(inp)
                if parent is not None:
                    exclude.add(parent.name)
    return sorted(n for n in exclude if n)


def _read_bgr(path: Path) -> np.ndarray:
    import cv2
    img = cv2.imread(str(path))
    if img is None:
        raise ValueError(f"could not read {path}")
    return img


def _export_yolo(cfg: BenchConfig, spec: ModelSpec, precision: str, imgsz: int,
                 calib_yaml: Path, out: Path) -> None:
    from ultralytics import YOLO
    model = YOLO(spec.weights)
    kwargs: dict = {"format": "engine", "imgsz": imgsz, "batch": 1, "nms": False}
    if precision == "int8":
        # nms=False: the NMS-free head cannot be built in INT8 on JetPack 6's TensorRT 10.3
        # (ultralytics issue #23841); the export falls back to raw predictions, which
        # detectbench.decode.decode_yolo_raw handles.
        kwargs.update(quantize=8, data=str(calib_yaml))
    try:
        model.export(**kwargs)
    except TypeError:  # ultralytics < 8.4: quantize= did not exist yet
        kwargs.pop("quantize", None)
        kwargs.update({"int8": True, "data": str(calib_yaml)} if precision == "int8"
                      else {"half": False})
        model.export(**kwargs)
    produced = Path(spec.weights).with_suffix(".engine")
    if not produced.exists():
        produced = next(Path.cwd().glob("*.engine"))
    shutil.move(str(produced), out)
    onnx = produced.with_suffix(".onnx")
    if onnx.exists():
        shutil.move(str(onnx), onnx_path(cfg.out_root, spec))


def _export_rfdetr(cfg: BenchConfig, spec: ModelSpec, precision: str,
                   calib_dir: Path, out: Path) -> None:
    from rfdetr import RFDETRNano
    model = RFDETRNano()
    before = set(Path.cwd().glob("*.trt"))
    if precision == "int8":
        model.export(format="tensorrt", quantization="int8", calibration_data=str(calib_dir))
    else:
        model.export(format="tensorrt")
    produced = next((p for p in set(Path.cwd().glob("*.trt")) - before), None)
    if produced is None:
        produced = max(Path.cwd().glob("*.trt"), key=lambda p: p.stat().st_mtime)
    shutil.move(str(produced), out)
