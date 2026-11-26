#!/usr/bin/env bash
set -u
PIPE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RUN_DIR="$("${RL_PYTHON:-python3}" "$PIPE/artifact_paths.py")" || exit 1
mkdir -p -- "$RUN_DIR" || exit 1
touch -- "$RUN_DIR/STOP" || exit 1
pkill -f "RL/learn.py" 2>/dev/null || true
pkill -f "power_guard.sh" 2>/dev/null || true
pkill -f "python pipeline.py" 2>/dev/null || true
pkill -f "loop_supervisor.py" 2>/dev/null || true
echo "stopped"
