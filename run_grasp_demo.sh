#!/usr/bin/env bash
# Copyright (c) 2024-2026 Tian Zijiao
# SPDX-License-Identifier: Apache-2.0
#
# Run the default, currently-working BiStanceNet grasp demo (GUI, full grasp + whole-body lift).
# Extra args are forwarded to the launcher, e.g.:
#     bash scripts/run_grasp_demo.sh --headless
#     bash scripts/run_grasp_demo.sh --dry-run        # Isaac-free smoke test
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_ROOT="$(dirname "$SCRIPT_DIR")"
PYTHON="${PYTHON:-python}"
CONFIG="${CONFIG:-$PKG_ROOT/configs/grasp_default.yaml}"

echo "[run_grasp_demo] config=$CONFIG python=$PYTHON"
cd "$PKG_ROOT"
exec "$PYTHON" experiments/run_object_grasp.py --config "$CONFIG" "$@"
