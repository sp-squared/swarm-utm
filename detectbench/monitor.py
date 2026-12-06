"""Resource monitor: tegrastats (Jetson), NVML (discrete GPUs) or psutil (fallback).

Jetsons have no NVML/nvidia-smi and unified memory (the GPU allocates from system RAM), so on the
benchmark target the monitor runs `tegrastats` and reports system RAM, GR3D utilization,
temperatures and power alongside the process RSS. "GPU memory" on a Jetson is therefore reported as
the system-RAM delta plus the TensorRT engine's device allocations, and the report says so.

The sampler thread appends one JSON object per sample to `<run>/monitor.jsonl`; summary() returns
the peaks the report tables use.
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path

_RE_RAM = re.compile(r"RAM (\d+)/(\d+)MB")
_RE_GR3D = re.compile(r"GR3D_FREQ (\d+)%")
_RE_TEMP = re.compile(r"(CPU|GPU|thermal)@([\d.]+)C")
_RE_POWER = re.compile(r"POM_5V_IN (\d+)mW")


def parse_tegrastats(line: str) -> dict:
    """One tegrastats line -> dict (missing fields absent). Tolerant of format drift."""
    out = {}
    m = _RE_RAM.search(line)
    if m:
        out["ram_used_mb"], out["ram_total_mb"] = int(m.group(1)), int(m.group(2))
    m = _RE_GR3D.search(line)
    if m:
        out["gpu_util_pct"] = int(m.group(1))
    for name, val in _RE_TEMP.findall(line):
        out[f"{name.lower()}_temp_c"] = float(val)
    m = _RE_POWER.search(line)
    if m:
        out["power_mw"] = int(m.group(1))
    return out


def _rss_mb() -> float | None:
    try:
        import psutil
        return psutil.Process().memory_info().rss / 1e6
    except Exception:
        return None


class Monitor:
    def __init__(self, hz: float = 1.0, backend: str = "auto", out_jsonl: Path | None = None):
        self.hz = hz
        self.backend = self._pick(backend)
        self.out_jsonl = out_jsonl
        self.records: list[dict] = []
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._proc: subprocess.Popen | None = None

    @staticmethod
    def _pick(backend: str) -> str:
        if backend != "auto":
            return backend
        if shutil.which("tegrastats"):
            return "tegrastats"
        try:
            import pynvml  # noqa: F401
            return "nvml"
        except Exception:
            return "psutil"

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> dict:
        self._stop.set()
        if self._proc is not None:
            self._proc.terminate()
        if self._thread is not None:
            self._thread.join(timeout=5)
        return self.summary()

    def _sample(self) -> dict:
        rec = {"t": time.time()}
        rss = _rss_mb()
        if rss is not None:
            rec["rss_mb"] = round(rss, 1)
        if self.backend == "nvml":
            try:
                import pynvml
                pynvml.nvmlInit()
                h = pynvml.nvmlDeviceGetHandleByIndex(0)
                rec["gpu_util_pct"] = pynvml.nvmlDeviceGetUtilizationRates(h).gpu
                rec["gpu_mem_used_mb"] = pynvml.nvmlDeviceGetMemoryInfo(h).used // 2**20
                rec["gpu_temp_c"] = pynvml.nvmlDeviceGetTemperature(h, 0)
            except Exception:
                pass
        return rec

    def _run(self) -> None:
        if self.backend == "tegrastats":
            self._proc = subprocess.Popen(["tegrastats", "--interval", str(int(1000 / self.hz))],
                                          stdout=subprocess.PIPE, text=True)
            assert self._proc.stdout is not None
            for line in self._proc.stdout:
                if self._stop.is_set():
                    break
                self._emit(parse_tegrastats(line) | self._sample())
        else:
            while not self._stop.is_set():
                self._emit(self._sample())
                self._stop.wait(1.0 / self.hz)

    def _emit(self, rec: dict) -> None:
        self.records.append(rec)
        if self.out_jsonl is not None:
            with self.out_jsonl.open("a") as f:
                f.write(json.dumps(rec) + "\n")

    def summary(self) -> dict:
        def peak(key):
            vals = [r[key] for r in self.records if key in r]
            return max(vals) if vals else None

        return {
            "backend": self.backend,
            "samples": len(self.records),
            "rss_peak_mb": peak("rss_mb"),
            "ram_used_peak_mb": peak("ram_used_mb"),
            "ram_total_mb": peak("ram_total_mb"),
            "gpu_util_max_pct": peak("gpu_util_pct"),
            "gpu_temp_max_c": peak("gpu_temp_c"),
            "power_max_mw": peak("power_mw"),
        }
