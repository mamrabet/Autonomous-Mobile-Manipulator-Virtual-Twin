#!/usr/bin/env bash
# Run the C++20 multi-scenario KPI benchmark suite (optimized -c opt) and launch the Streamlit dashboard.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_JSON="${REPO_ROOT}/src/apex_benchmarks/results/kpi_results.json"

echo "[1/2] Running C++20 multi-scenario benchmark suite (//core/benchmarks:kpi_suite_runner)..."
cd "${REPO_ROOT}"
bazel run -c opt //core/benchmarks:kpi_suite_runner -- "${OUT_JSON}"

echo "[2/2] Launching Streamlit + Plotly KPI Dashboard..."
if [[ -x "${HOME}/apex_tools_venv/bin/streamlit" ]]; then
  exec "${HOME}/apex_tools_venv/bin/streamlit" run "${REPO_ROOT}/src/apex_benchmarks/dashboard.py"
else
  exec streamlit run "${REPO_ROOT}/src/apex_benchmarks/dashboard.py"
fi
