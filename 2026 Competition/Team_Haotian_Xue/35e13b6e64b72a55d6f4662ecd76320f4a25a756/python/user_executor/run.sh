#!/usr/bin/env bash
# run_lorr26_python_planner_executor.sh
#
# Purpose:
#   Run League of Robot Runners / lifelong with BOTH Python planner and
#   Python executor enabled.
#
# Key fixes compared with the previous script:
#   1. --plannerPython true and --executorPython true
#   2. no repeated overwriting of output_train_log.json / cpp_engine.log
#   3. configurable episodes, agents, sim length, and communication time
#   4. per-episode logs saved under one timestamped directory
#   5. continues to the next episode if one map run fails
#
# Example:
#   chmod +x run_lorr26_python_planner_executor.sh
#   ./run_lorr26_python_planner_executor.sh
#
# Override defaults:
#   MAX_EPISODES=20 AGENTS=100 SIM_MIN=3000 SIM_MAX=20000 ./run_lorr26_python_planner_executor.sh

set -Eeuo pipefail

# ---------------------------------------------------------------------------
# Configurable paths
# ---------------------------------------------------------------------------
ROOT_DIR="${ROOT_DIR:-/home/public/xht/LORR26_xht252}"
ENV_DIR="${ENV_DIR:-${ROOT_DIR}/training_envs}"
LIFELONG_BIN="${LIFELONG_BIN:-${ROOT_DIR}/build/lifelong}"

# These are checked only to catch copy/path mistakes early.
PY_PLANNER="${PY_PLANNER:-${ROOT_DIR}/python/user_planner/pyMAPFPlanner.py}"
PY_EXECUTOR="${PY_EXECUTOR:-${ROOT_DIR}/python/user_executor/pyExecutor.py}"

# ---------------------------------------------------------------------------
# Runtime parameters
# ---------------------------------------------------------------------------
MAX_EPISODES="${MAX_EPISODES:-1}"
AGENTS="${AGENTS:-100}"

SIM_MIN="${SIM_MIN:-3000}"
SIM_MAX="${SIM_MAX:-10000}"
COMM_MIN="${COMM_MIN:-250}"
COMM_MAX="${COMM_MAX:-5000}"

# Use Python planner/executor.
PLANNER_PYTHON="${PLANNER_PYTHON:-true}"
SCHEDULER_PYTHON="${SCHEDULER_PYTHON:-true}"
EXECUTOR_PYTHON="${EXECUTOR_PYTHON:-true}"

# Screen/log controls.
OUTPUT_SCREEN="${OUTPUT_SCREEN:-1}"
DEBUG_LEVEL="${DEBUG_LEVEL:-1}"
PRETTY_JSON="${PRETTY_JSON:-true}"

# If VERBOSE=1, also print simulator stdout to terminal through tee.
VERBOSE="${VERBOSE:-0}"

# Optional hard timeout per episode. 0 means no timeout wrapper.
RUN_TIMEOUT_SEC="${RUN_TIMEOUT_SEC:-0}"

# Output directory.
RUN_TAG="${RUN_TAG:-$(date +%Y%m%d_%H%M%S)}"
OUTPUT_ROOT="${OUTPUT_ROOT:-${ROOT_DIR}/run_logs/python_planner_executor}"
RUN_DIR="${RUN_DIR:-${OUTPUT_ROOT}/${RUN_TAG}}"

# ---------------------------------------------------------------------------
# CUDA / conda shared library paths
# ---------------------------------------------------------------------------
export LD_LIBRARY_PATH="/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/nvjitlink/lib:${LD_LIBRARY_PATH:-}"
export LD_LIBRARY_PATH="/home/public/xht/miniconda3/envs/lorr26/lib/python3.11/site-packages/nvidia/cusparse/lib:${LD_LIBRARY_PATH:-}"

# Help Python imports find your planner/executor modules if the binary embeds
# Python and imports from the project python directory.
export PYTHONPATH="${ROOT_DIR}/python:${PYTHONPATH:-}"

# ---------------------------------------------------------------------------
# Sanity checks
# ---------------------------------------------------------------------------
if [[ ! -d "${ROOT_DIR}" ]]; then
    echo "❌ ROOT_DIR 不存在: ${ROOT_DIR}" >&2
    exit 1
fi

if [[ ! -x "${LIFELONG_BIN}" ]]; then
    echo "❌ 找不到可执行文件或没有执行权限: ${LIFELONG_BIN}" >&2
    echo "   请先确认 build/lifelong 已编译，或者设置 LIFELONG_BIN=/path/to/lifelong" >&2
    exit 1
fi

if [[ ! -d "${ENV_DIR}" ]]; then
    echo "❌ ENV_DIR 不存在: ${ENV_DIR}" >&2
    exit 1
fi

mapfile -t JSON_FILES < <(find "${ENV_DIR}" -maxdepth 1 -type f -name 'env_*.json' | sort)
if [[ "${#JSON_FILES[@]}" -eq 0 ]]; then
    echo "⚠️ 找不到 JSON 环境: ${ENV_DIR}/env_*.json" >&2
    exit 1
fi

if [[ "${PLANNER_PYTHON}" == "true" && ! -f "${PY_PLANNER}" ]]; then
    echo "⚠️ 启用了 --plannerPython true，但未找到 planner 文件: ${PY_PLANNER}" >&2
    echo "   请把 pyMAPFPlanner_parking.py 复制为 ${PY_PLANNER}" >&2
fi

if [[ "${EXECUTOR_PYTHON}" == "true" && ! -f "${PY_EXECUTOR}" ]]; then
    echo "⚠️ 启用了 --executorPython true，但未找到 executor 文件: ${PY_EXECUTOR}" >&2
    echo "   请把 pyExecutor_parking.py 复制为 ${PY_EXECUTOR}" >&2
fi

if [[ "${SIM_MIN}" -gt "${SIM_MAX}" ]]; then
    echo "❌ SIM_MIN 不能大于 SIM_MAX: ${SIM_MIN} > ${SIM_MAX}" >&2
    exit 1
fi

if [[ "${COMM_MIN}" -gt "${COMM_MAX}" ]]; then
    echo "❌ COMM_MIN 不能大于 COMM_MAX: ${COMM_MIN} > ${COMM_MAX}" >&2
    exit 1
fi

mkdir -p "${RUN_DIR}"

# Save the exact run configuration for reproducibility.
cat > "${RUN_DIR}/run_config.env" <<EOF
ROOT_DIR=${ROOT_DIR}
ENV_DIR=${ENV_DIR}
LIFELONG_BIN=${LIFELONG_BIN}
PY_PLANNER=${PY_PLANNER}
PY_EXECUTOR=${PY_EXECUTOR}
MAX_EPISODES=${MAX_EPISODES}
AGENTS=${AGENTS}
SIM_MIN=${SIM_MIN}
SIM_MAX=${SIM_MAX}
COMM_MIN=${COMM_MIN}
COMM_MAX=${COMM_MAX}
PLANNER_PYTHON=${PLANNER_PYTHON}
SCHEDULER_PYTHON=${SCHEDULER_PYTHON}
EXECUTOR_PYTHON=${EXECUTOR_PYTHON}
OUTPUT_SCREEN=${OUTPUT_SCREEN}
DEBUG_LEVEL=${DEBUG_LEVEL}
PRETTY_JSON=${PRETTY_JSON}
VERBOSE=${VERBOSE}
RUN_TIMEOUT_SEC=${RUN_TIMEOUT_SEC}
EOF

echo "========================================================="
echo "🚀 LoRR26 Python planner + Python executor run"
echo "📁 ROOT_DIR: ${ROOT_DIR}"
echo "🌍 ENV_DIR : ${ENV_DIR}"
echo "🧠 Planner : ${PLANNER_PYTHON} (${PY_PLANNER})"
echo "🤖 Executor: ${EXECUTOR_PYTHON} (${PY_EXECUTOR})"
echo "🧾 Logs    : ${RUN_DIR}"
echo "🎮 Episodes: ${MAX_EPISODES}"
echo "========================================================="

cd "${ROOT_DIR}"

success_count=0
fail_count=0

rand_int() {
    local low="$1"
    local high="$2"
    shuf -i "${low}-${high}" -n 1
}

for EPISODE in $(seq 1 "${MAX_EPISODES}"); do
    RANDOM_INDEX=$(( RANDOM % ${#JSON_FILES[@]} ))
    RANDOM_JSON="${JSON_FILES[${RANDOM_INDEX}]}"

    SIM_LENGTH="$(rand_int "${SIM_MIN}" "${SIM_MAX}")"
    COMM_TIME="$(rand_int "${COMM_MIN}" "${COMM_MAX}")"

    MAP_NAME="$(basename "${RANDOM_JSON}" .json)"
    SAFE_MAP_NAME="$(echo "${MAP_NAME}" | tr -cd '[:alnum:]_.-')"
    EP_TAG="ep$(printf '%03d' "${EPISODE}")_${SAFE_MAP_NAME}_s${SIM_LENGTH}_t${COMM_TIME}"

    OUTPUT_JSON="${RUN_DIR}/${EP_TAG}.output.json"
    ENGINE_LOG="${RUN_DIR}/${EP_TAG}.cpp_engine.log"
    STDOUT_LOG="${RUN_DIR}/${EP_TAG}.stdout.log"

    echo
    echo "========================================================="
    echo "🎮 Episode: ${EPISODE} / ${MAX_EPISODES}"
    echo "🌍 Map    : ${RANDOM_JSON}"
    echo "⏱️  Sim    : ${SIM_LENGTH}"
    echo "📡 Comm   : ${COMM_TIME}"
    echo "🧾 Output : ${OUTPUT_JSON}"
    echo "========================================================="

    CMD=(
        "${LIFELONG_BIN}"
        --prettyPrintJson "${PRETTY_JSON}"
        -i "${RANDOM_JSON}"
        -o "${OUTPUT_JSON}"
        --plannerPython "${PLANNER_PYTHON}"
        --schedulerPython "${SCHEDULER_PYTHON}"
        --executorPython "${EXECUTOR_PYTHON}"
        -s "${SIM_LENGTH}"
        -t "${COMM_TIME}"
        -a "${AGENTS}"
        --outputScreen "${OUTPUT_SCREEN}"
        --logFile "${ENGINE_LOG}"
        -d "${DEBUG_LEVEL}"
    )

    set +e
    if [[ "${RUN_TIMEOUT_SEC}" -gt 0 ]]; then
        if [[ "${VERBOSE}" == "1" ]]; then
            timeout "${RUN_TIMEOUT_SEC}s" "${CMD[@]}" 2>&1 | tee "${STDOUT_LOG}"
            status=${PIPESTATUS[0]}
        else
            timeout "${RUN_TIMEOUT_SEC}s" "${CMD[@]}" > "${STDOUT_LOG}" 2>&1
            status=$?
        fi
    else
        if [[ "${VERBOSE}" == "1" ]]; then
            "${CMD[@]}" 2>&1 | tee "${STDOUT_LOG}"
            status=${PIPESTATUS[0]}
        else
            "${CMD[@]}" > "${STDOUT_LOG}" 2>&1
            status=$?
        fi
    fi
    set -e

    if [[ "${status}" -eq 0 ]]; then
        success_count=$((success_count + 1))
        echo "✅ Episode ${EPISODE} finished successfully."
    else
        fail_count=$((fail_count + 1))
        echo "❌ Episode ${EPISODE} failed with exit code ${status}."
        echo "   查看日志: ${STDOUT_LOG}"
    fi
done

echo
echo "========================================================="
echo "🏁 Run finished"
echo "✅ Success: ${success_count}"
echo "❌ Failed : ${fail_count}"
echo "📁 Logs   : ${RUN_DIR}"
echo "========================================================="

# Non-zero exit if every episode failed.
if [[ "${success_count}" -eq 0 ]]; then
    exit 1
fi
