#!/usr/bin/env bash
# ==============================================================================
# 2. Start Jetson + RPi + Resync All Files (transfers raspberry_pi/ via rsync)
# ==============================================================================
exec "$(cd "$(dirname "$0")" && pwd)/start_amr.sh" --resync "$@"
