#!/usr/bin/env bash
# Wrapper kept for backwards compatibility — delegates to start_jetson.sh
exec "$(cd "$(dirname "$0")" && pwd)/start_jetson.sh" "$@"
