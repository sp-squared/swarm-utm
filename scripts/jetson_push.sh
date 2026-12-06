#!/usr/bin/env bash
# Push the repo to the Jetson over SSH and optionally run a command there.
#
#   JETSON_HOST=jetson.local JETSON_USER=jetson bash scripts/jetson_push.sh
#   JETSON_HOST=jetson.local bash scripts/jetson_push.sh -- bash scripts/detect_demo.sh
#
# Uses rsync when available, else tar-over-ssh (Git Bash on Windows has no rsync; the tar path
# does not delete files removed locally). Weights, datasets and runs are built/downloaded on the
# Jetson, not pushed. JETSON_DIR defaults to ~/swarm-utm.
set -euo pipefail
HOST="${JETSON_HOST:?set JETSON_HOST (e.g. jetson.local)}"
USER="${JETSON_USER:-jetson}"
DIR="${JETSON_DIR:-swarm-utm}"
cd "$(dirname "$0")/.."
EXCLUDES=(--exclude=.git --exclude=runs --exclude=runs_twin --exclude=runs_detect
          --exclude=data/detect --exclude=weights --exclude=__pycache__ --exclude=proofs/.lake)
if command -v rsync > /dev/null; then
  rsync -az --delete "${EXCLUDES[@]}" -e ssh ./ "$USER@$HOST:$DIR/"
else
  ssh "$USER@$HOST" "mkdir -p $DIR"
  tar czf - "${EXCLUDES[@]}" . | ssh "$USER@$HOST" "tar xzf - -C $DIR"
fi
echo "-> pushed to $USER@$HOST:$DIR"
if [ "${1:-}" = "--" ]; then
  shift
  ssh "$USER@$HOST" "cd $DIR && $*"
fi
