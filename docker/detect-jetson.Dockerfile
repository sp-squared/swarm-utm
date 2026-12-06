# Detection benchmark image, built ON the Jetson (JetPack 6.x, L4T r36, aarch64).
#   docker build -f docker/detect-jetson.Dockerfile -t civilian-swarm/detect .
# or via compose (profile jetson): docker compose -f docker/compose.yaml --profile jetson build detect
#
# TensorRT comes from JetPack itself (do not pip-install it on L4T). Torch comes from the
# jetson-ai-lab wheel index for JP6/CUDA 12.6; if your JetPack differs, adjust the index tag
# (scripts/jetson_preflight.sh prints the L4T version).
ARG L4T_TAG=r36.4.0
FROM nvcr.io/nvidia/l4t-jetpack:${L4T_TAG}

ENV PYTHONDONTWRITEBYTECODE=1 PIP_NO_CACHE_DIR=1 PIP_DISABLE_PIP_VERSION_CHECK=1 MPLBACKEND=Agg
RUN apt-get update && apt-get install -y --no-install-recommends \
      python3-pip python3-venv git rsync libgl1 libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

# Torch first, from the Jetson index, so the requirements install below sees it satisfied.
RUN pip3 install --extra-index-url https://pypi.jetson-ai-lab.dev/jp6/cu126 torch torchvision

WORKDIR /work
COPY requirements-detect.txt /tmp/req/
RUN pip3 install -r /tmp/req/requirements-detect.txt \
      --extra-index-url https://pypi.jetson-ai-lab.dev/jp6/cu126

ENV PYTHONPATH=/work
CMD ["bash"]
