#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
export GPIOZERO_PIN_FACTORY=lgpio
exec python3 app.py
