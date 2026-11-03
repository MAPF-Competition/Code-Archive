#!/usr/bin/env bash
set -euo pipefail

# ==========================================================
# run_train_dual_gpu.sh — LORR26 Execution Track training runner
# 用法：bash run_train_dual_gpu.sh <worker_id>
# 说明：
#   - train_dual_gpu.py 会传入 worker_id
#   - 本脚本随机选择训练地图、随机仿真长度、随机通信时间
#   - 输出 output_train_log_${WORKER_ID}.json，供训练脚本读取 throughput
#   - 通过环境变量 LORR_DETERMINISTIC 控制 executor 探索/确定性执行
#   - 训练
# export LORR_DETERMINISTIC=0
# python train_dual_gpu.py
# -测试
# export LORR_DETERMINISTIC=1
# bash /home/public/xht/LORR26_xht252/python/user_executor/run_train_dual_gpu.sh 0
# ==========================================================

WORKER_ID="${1:-0}"

ROOT_DIR="${LORR_ROOT_DIR:-/home/public/xht/LORR26_xht252}"
ENV_DIR="${LORR_ENV_DIR:-${ROOT_DIR}/training_envs}"
BUILD_BIN="${LORR_BIN:-${ROOT_DIR}/build/lifelong}"
LOG_DIR="${LORR_LOG_DIR:-${ROOT_DIR}}"

mkdir -p "${LOG_DIR}"
cd "${ROOT_DIR}"

# CUDA / PyTorch 运行库路径。保留你原来的 nvjitlink / cusparse 路径。
CONDA_ENV_DIR="${LORR_CONDA_ENV_DIR:-/home/public/xht/miniconda3/envs/lorr26}"
export LD_LIBRARY_PATH="${CONDA_ENV_DIR}/lib/python3.11/site-packages/nvidia/nvjitlink/lib:${LD_LIBRARY_PATH:-}"
export LD_LIBRARY_PATH="${CONDA_ENV_DIR}/lib/python3.11/site-packages/nvidia/cusparse/lib:${LD_LIBRARY_PATH:-}"

# 传给 pyExecutor.py 的训练控制变量。
# 训练时建议 LORR_DETERMINISTIC=0；正式测试时建议设为 1。
export LORR_WORKER_ID="${WORKER_ID}"
export LORR_DETERMINISTIC="${LORR_DETERMINISTIC:-0}"
export PYTHONUNBUFFERED=1

# 可通过环境变量覆盖随机范围，方便课程化训练。
SIM_MIN="${LORR_SIM_MIN:-3000}"
SIM_MAX="${LORR_SIM_MAX:-10000}"
COMM_MIN="${LORR_COMM_MIN:-250}"
COMM_MAX="${LORR_COMM_MAX:-5000}"
ACTION_TIME="${LORR_ACTION_TIME:-100}"
OUTPUT_SCREEN="${LORR_OUTPUT_SCREEN:-0}"
DEBUG_LEVEL="${LORR_DEBUG_LEVEL:-1}"

if [[ ! -x "${BUILD_BIN}" ]]; then
    echo "[worker ${WORKER_ID}] ERROR: lifelong binary not found or not executable: ${BUILD_BIN}" >&2
    exit 2
fi

if [[ ! -d "${ENV_DIR}" ]]; then
    echo "[worker ${WORKER_ID}] ERROR: ENV_DIR not found: ${ENV_DIR}" >&2
    exit 3
fi

mapfile -t ENV_FILES < <(find "${ENV_DIR}" -maxdepth 1 -type f -name 'env_*.json' | sort)
if [[ "${#ENV_FILES[@]}" -eq 0 ]]; then
    echo "[worker ${WORKER_ID}] ERROR: no env_*.json found in ${ENV_DIR}" >&2
    exit 4
fi

RANDOM_JSON="${ENV_FILES[$(( RANDOM % ${#ENV_FILES[@]} ))]}"
LOG_FILE="${LOG_DIR}/output_train_log_${WORKER_ID}.json"
CPP_LOG_FILE="${LOG_DIR}/cpp_engine_${WORKER_ID}.log"
STDOUT_LOG_FILE="${LOG_DIR}/cpp_engine_${WORKER_ID}.stdout.log"

# 避免上一轮残留污染 train_dual_gpu.py 的统计。
rm -f "${LOG_FILE}" "${CPP_LOG_FILE}" "${STDOUT_LOG_FILE}"

rand_between() {
    local lo="$1"
    local hi="$2"
    if (( hi <= lo )); then
        echo "${lo}"
    else
        shuf -i "${lo}-${hi}" -n 1
    fi
}

SIM_LENGTH="$(rand_between "${SIM_MIN}" "${SIM_MAX}")"
COMM_TIME="$(rand_between "${COMM_MIN}" "${COMM_MAX}")"

START_TS="$(date '+%Y-%m-%d %H:%M:%S')"
echo "[worker ${WORKER_ID}] ${START_TS} env=$(basename "${RANDOM_JSON}") sim=${SIM_LENGTH} comm=${COMM_TIME} deterministic=${LORR_DETERMINISTIC}" > "${STDOUT_LOG_FILE}"

# 重要：这里保持 plannerPython=false / schedulerPython=false / executorPython=true，符合 Execution Track 训练方式。
"${BUILD_BIN}" \
    --prettyPrintJson true \
    -i "${RANDOM_JSON}" \
    -o "${LOG_FILE}" \
    --plannerPython true \
    --schedulerPython false \
    --executorPython true \
    -s "${SIM_LENGTH}" \
    -t "${COMM_TIME}" \
    -a "${ACTION_TIME}" \
    --outputScreen "${OUTPUT_SCREEN}" \
    --logFile "${CPP_LOG_FILE}" \
    -d "${DEBUG_LEVEL}" >> "${STDOUT_LOG_FILE}" 2>&1

EXIT_CODE=$?
END_TS="$(date '+%Y-%m-%d %H:%M:%S')"
echo "[worker ${WORKER_ID}] ${END_TS} exit_code=${EXIT_CODE}" >> "${STDOUT_LOG_FILE}"

if [[ ! -s "${LOG_FILE}" ]]; then
    echo "[worker ${WORKER_ID}] ERROR: simulator finished but output log is missing or empty: ${LOG_FILE}" >&2
    exit 5
fi

exit "${EXIT_CODE}"
