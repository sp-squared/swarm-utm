"""Detection benchmark: YOLO26n/s and RF-DETR Nano at FP32 and INT8 on a Jetson Orin Nano.

Latency (p50/p95/p99, per stage and end to end), mAP@50 with size-binned recall, INT8
quantization cost, 10-minute sustained runs (thermal throttling) and peak memory.
See docs/detect_bench.md.
"""

__version__ = "0.1.0"
