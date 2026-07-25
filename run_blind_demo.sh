#!/usr/bin/env bash

set -u

cd "$(dirname "$0")"

if [[ ! -x ".venv/bin/python" || ! -f ".env" ]]; then
  echo "Missing .venv or .env setup."
  exit 1
fi

set -a
source .env
set +a

echo "Starting camera-free unstack/restack loop."
echo "Press Ctrl+C to stop."
VIAM_REPLAY_CYCLES=0 .venv/bin/python blind_replay.py
