#!/usr/bin/env bash
# Preflight on the Jetson: everything the benchmark needs, before any run.
#   bash scripts/jetson_preflight.sh
set -uo pipefail
echo "== L4T / JetPack =="
cat /etc/nv_tegra_release 2>/dev/null || echo "no /etc/nv_tegra_release (not an L4T system?)"
echo "== TensorRT =="
python3 -c "import tensorrt; print('tensorrt', tensorrt.__version__)" 2>/dev/null \
  || dpkg -l 2>/dev/null | grep -i tensorrt | head -3 \
  || echo "tensorrt not found"
echo "== python =="
python3 --version
echo "== torch =="
python3 -c "import torch; print('torch', torch.__version__, 'cuda', torch.version.cuda,
 'available', torch.cuda.is_available())" 2>/dev/null || echo "torch not installed"
echo "== disk (need ~10 GB for weights, engines, dataset) =="
df -h / | tail -1
echo "== memory =="
free -h | head -2
echo "== docker runtimes =="
docker info --format '{{json .Runtimes}}' 2>/dev/null || echo "docker not available"
echo "== tegrastats (2 s sample) =="
timeout 2 tegrastats --interval 1000 2>/dev/null || echo "tegrastats not found"
echo "== power mode =="
nvpmodel -q 2>/dev/null | head -4 || true
echo "== done =="
