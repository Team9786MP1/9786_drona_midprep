#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
python3 -m pytest -q tests
python3 scripts/preflight.py config/hardware.yaml --structural
