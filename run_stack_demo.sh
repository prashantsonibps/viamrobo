#!/usr/bin/env bash

set -u

cd "$(dirname "$0")"

if [[ ! -x ".venv/bin/python" ]]; then
  echo "Missing .venv. Run: python3.12 -m venv .venv && .venv/bin/pip install -r requirements.txt"
  exit 1
fi

if [[ ! -f ".env" ]]; then
  echo "Missing .env with Viam connection credentials."
  exit 1
fi

set -a
source .env
set +a

round=1
while true; do
  echo
  echo "Round ${round}: place two 30 mm cubes in view and clear the stack destination."
  read -r -p "Press Enter to detect and stack, or type q then Enter to quit: " answer
  if [[ "${answer}" == "q" || "${answer}" == "Q" ]]; then
    break
  fi

  if VIAM_EXECUTE=1 .venv/bin/python stack_two_cubes.py; then
    echo "Round ${round} complete."
    round=$((round + 1))
  else
    echo "Round failed or aborted. Check the robot and cube positions before retrying."
  fi
done
