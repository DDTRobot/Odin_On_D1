#!/bin/bash
# Copyright 2026 Manifold Tech Ltd.(www.manifoldtech.com.co)
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#   http://www.apache.org/licenses/LICENSE-2.0
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
NEUPAN_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
export PYTHONPATH="${NEUPAN_ROOT}:${PYTHONPATH:-}"

cd "${SCRIPT_DIR}"
# Respect an explicit interpreter and activated environments before falling
# back to the original example's Conda path or the system Python.
if [[ -n "${NEUPAN_PYTHON:-}" ]]; then
    TRAIN_PYTHON="${NEUPAN_PYTHON}"
elif [[ -n "${VIRTUAL_ENV:-}" && -x "${VIRTUAL_ENV}/bin/python" ]]; then
    TRAIN_PYTHON="${VIRTUAL_ENV}/bin/python"
elif [[ -n "${CONDA_PREFIX:-}" && -x "${CONDA_PREFIX}/bin/python" ]]; then
    TRAIN_PYTHON="${CONDA_PREFIX}/bin/python"
elif [[ -x "${HOME}/miniconda3/envs/neupan/bin/python" ]]; then
    TRAIN_PYTHON="${HOME}/miniconda3/envs/neupan/bin/python"
elif command -v python3 >/dev/null 2>&1; then
    TRAIN_PYTHON="$(command -v python3)"
elif command -v python >/dev/null 2>&1; then
    TRAIN_PYTHON="$(command -v python)"
else
    echo "Error: Python not found. Activate a Python >= 3.10 environment or set NEUPAN_PYTHON." >&2
    exit 1
fi

if ! command -v "${TRAIN_PYTHON}" >/dev/null 2>&1; then
    echo "Error: Python interpreter not found or not executable: ${TRAIN_PYTHON}" >&2
    echo "Set NEUPAN_PYTHON to an installed Python >= 3.10 interpreter." >&2
    exit 1
fi

printf 'D1 training Python: %s\n' "${TRAIN_PYTHON}"
exec "${TRAIN_PYTHON}" dune_train_d1.py
