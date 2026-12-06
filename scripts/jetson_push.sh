#!/usr/bin/env bash
# Push the repo to the Jetson over SSH and optionally run a command there.
#
#   JETSON_HOST=jetson.local JETSON_USER=jetson bash scripts/jetson_push.sh
#   JETSON_HOST=jetson.local bash scripts/jetson_push.sh -- bash scripts/detect_demo.sh
#
# Rsyncs the working tree (no .git, no runs, no weights/datasets — those are built or downloaded
# on the Jetson). JETSON_DIR defaults to ~/swarm-utm.
set -euo pipefail
HOST="${JETSON_HOST:?set JETSON_HOST (e.g. jetson.local)}"
USER="${JETSON_USER:-jetson}"
DIR="${JETSON_DIR:-swarm-utm}"
cd "$(dirname "$0")/.."
rsync -az --delete \
  --exclude .git --exclude 'runs*/' --exclude 'data/detect/' --exclude 'weights/' \
  --exclude '__pycache__/' --exclude 'proofs/.lake/' \
  -e ssh ./ "$USER@$HOST:$DIR/"
echo "-> pushed to $USER@$HOST:$DIR"
if [ "${1:-}" = "--" ]; then
  shift
  ssh "$USER@$HOST" "cd $DIR && $*"
fi
