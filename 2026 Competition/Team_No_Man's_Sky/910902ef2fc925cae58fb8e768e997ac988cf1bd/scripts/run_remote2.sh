#!/usr/bin/env bash
#
# ВТОРОЙ независимый раннер бенчмарков на удалённом сервере.
# Полностью идентичен scripts/run_remote.sh по поведению, но изолирован:
#   * REMOTE_DIR        = LORR26_Straple_run2  (другая папка на сервере)
#   * локальный pull    -> logs_run2/          (не перетирает logs/ от первого)
#   * log prefix        = [run_remote2]
#
# Зачем: можно запускать ОДНОВРЕМЕННО с scripts/run_remote.sh, не мешая
# друг другу. Каждый раннер держит свой checkout кода, свой bench_build/,
# свои logs/ на сервере. CPU делится между ними — учитывай это в --parallel.
#
# Пример (TICK_DIJKSTRA simple-1..6, 10000 ticks, 8 одновременных сценариев,
# по 1 потоку каждый):
#   ./scripts/run_remote2.sh \
#       --scenarios simple-1 simple-2 simple-3 simple-4 simple-5 simple-6 \
#       --planners "TICK_DIJKSTRA(3)" \
#       --schedulers GREEDY --guidances ENABLE \
#       --executors PRIORITY_TPG --micro-planners ENABLE --combined-mode \
#       --steps 10000 --plan-budget-ms 1000 \
#       --parallel 8 --threads 1 \
#       --env-sweep LORR_TICK_DIJKSTRA_LOG=3 \
#       --env-sweep LORR_MICRO_SOLVER_STATS=1 --delay disable
#
# Подкоманды и поведение — те же, что в run_remote.sh:
#   bench (default) — push + run + pull
#   push            — только синк кода на сервер
#   pull            — тянуть logs/ с сервера в logs_run2/ (mirror, --delete)
#   ssh             — интерактивный shell на сервере в REMOTE_DIR
#   bootstrap       — установить apt.txt + pip.txt на сервере (нужен sudo)
#   clean           — снести bench_build/ на сервере
#
# Переменные окружения (с дефолтами):
#   REMOTE_USER=evyukhnevich
#   REMOTE_HOST                       # IP/host сервера; если пусто — читается из
#                                     # .remote_host в корне проекта (gitignored)
#   REMOTE_HOST_FILE=<repo>/.remote_host  # путь к файлу с IP/host сервера
#   REMOTE_DIR=LORR26_Straple_run2      # относительно $HOME на сервере
#   LOCAL_LOGS_DIR=logs_run2            # куда тянуть logs/ обратно
#   SSH_OPTS=""                         # доп. опции ssh
#   PULL_LOGS=1
#   REMOTE_POLL_INTERVAL=10
#
# Всё остальное — push/poll/interrupt logic — копирует run_remote.sh
# слово в слово (setsid+PGID, keepalive, sentinel-poll, kill -- -PID).

set -euo pipefail

REMOTE_USER="${REMOTE_USER:-evyukhnevich}"
# IP/host сервера не хранится в репозитории: берётся из env REMOTE_HOST либо из
# файла .remote_host в корне проекта (gitignored). Резолв из файла — ниже, после
# вычисления REPO_ROOT.
REMOTE_HOST="${REMOTE_HOST:-}"
REMOTE_DIR="${REMOTE_DIR:-LORR26_Straple_run2}"
LOCAL_LOGS_DIR="${LOCAL_LOGS_DIR:-logs_run2}"
SSH_KEEPALIVE_OPTS="-o ServerAliveInterval=10 -o ServerAliveCountMax=6 -o TCPKeepAlive=yes"
SSH_OPTS="${SSH_KEEPALIVE_OPTS} ${SSH_OPTS:-}"
PULL_LOGS="${PULL_LOGS:-1}"
REMOTE_POLL_INTERVAL="${REMOTE_POLL_INTERVAL:-10}"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REMOTE_HOST_FILE="${REMOTE_HOST_FILE:-${REPO_ROOT}/.remote_host}"
if [[ -z "${REMOTE_HOST}" && -f "${REMOTE_HOST_FILE}" ]]; then
  REMOTE_HOST="$(grep -vE '^[[:space:]]*(#|$)' "${REMOTE_HOST_FILE}" | head -n1 | tr -d '[:space:]' || true)"
fi
if [[ -z "${REMOTE_HOST}" ]]; then
  echo "$(basename "$0"): REMOTE_HOST не задан — впиши IP/host сервера в ${REMOTE_HOST_FILE} (одна строка) либо экспортни REMOTE_HOST=..." >&2
  exit 1
fi
SSH_TARGET="${REMOTE_USER}@${REMOTE_HOST}"

RSYNC_EXCLUDES=(
  ".git/"
  ".claude/"
  ".vscode/"
  ".DS_Store"
  ".bench_runs/"
  "build/"
  "build*/"
  "bench_build/"
  "bench_build*/"
  "cmake-build-*/"
  "*-build/"
  "logs/"
  "logs_run2/"
  "results/"
  "proposal/"
  "PlanViz/"
  "python/tmp/"
  "python/__pycache__/"
  "__pycache__/"
  "*.pyc"
  "*.o"
  "*.a"
  "*.so"
  "Dockerfile"
  "local/"
  "output.json"
  "viz_ticks.ndjson"
)

usage() {
  sed -n '2,/^set -euo/p' "$0" | sed 's/^# \?//; /^set -euo/d'
}

log() {
  printf '\033[1;35m[run_remote2]\033[0m %s\n' "$*" >&2
}

rsync_excludes_args() {
  local e
  for e in "${RSYNC_EXCLUDES[@]}"; do
    printf -- '--exclude=%s\n' "$e"
  done
}

push_code() {
  log "push ${REPO_ROOT} -> ${SSH_TARGET}:${REMOTE_DIR}"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "mkdir -p ${REMOTE_DIR}"
  # shellcheck disable=SC2046
  rsync -az --delete --info=stats1,progress2 \
    $(rsync_excludes_args) \
    -e "ssh ${SSH_OPTS}" \
    "${REPO_ROOT}/" "${SSH_TARGET}:${REMOTE_DIR}/"
}

pull_results() {
  # shellcheck disable=SC2086
  if ssh ${SSH_OPTS} "${SSH_TARGET}" "test -d ${REMOTE_DIR}/logs" 2>/dev/null; then
    log "pull ${SSH_TARGET}:${REMOTE_DIR}/logs/ -> ${REPO_ROOT}/${LOCAL_LOGS_DIR}/ (mirror)"
    mkdir -p "${REPO_ROOT}/${LOCAL_LOGS_DIR}"
    rsync -az --delete --info=stats1,progress2 \
      -e "ssh ${SSH_OPTS}" \
      "${SSH_TARGET}:${REMOTE_DIR}/logs/" "${REPO_ROOT}/${LOCAL_LOGS_DIR}/"
  else
    log "на сервере нет logs/ — нечего тянуть"
  fi
}

quote_args() {
  local out=""
  local a
  for a in "$@"; do
    out+=" $(printf '%q' "$a")"
  done
  printf '%s' "$out"
}

start_remote_bench() {
  local remote_args="$1"
  local log_rel="$2"
  local exit_rel="$3"
  local pid_rel="$4"

  local wrapper
  wrapper="echo \$\$ > ${pid_rel}; python3 scripts/benchmark.py${remote_args}; echo \$? > ${exit_rel}"
  local wrapper_q
  wrapper_q="$(printf '%q' "${wrapper}")"

  local launch
  launch=$(cat <<EOSH
cd ${REMOTE_DIR}
mkdir -p .bench_runs
rm -f ${pid_rel}
export pybind11_DIR=\$HOME/.local/share/cmake/pybind11
setsid bash -c ${wrapper_q} > ${log_rel} 2>&1 < /dev/null &
disown || true
for _ in 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20; do
  if [ -s ${pid_rel} ]; then
    cat ${pid_rel}
    exit 0
  fi
  sleep 0.1
done
echo "ERR: pid file ${pid_rel} not written" >&2
exit 1
EOSH
)
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "${launch}"
}

interrupt_remote() {
  local pid="$1"
  log "interrupted — kill -TERM на process group ${pid} (grace 3s, затем KILL)"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "
kill -TERM -- -${pid} 2>/dev/null || true
for _ in 1 2 3 4 5 6; do
  kill -0 -- -${pid} 2>/dev/null || exit 0
  sleep 0.5
done
kill -KILL -- -${pid} 2>/dev/null || true
" >/dev/null 2>&1 || true
  exit 130
}

poll_remote_bench() {
  local pid="$1"
  local log_rel="$2"
  local interval="${REMOTE_POLL_INTERVAL}"
  local offset=1
  local fail_count=0
  local fail_max=30
  local prev_log_size=-1
  local poll_n=0
  local first=1

  while :; do
    if [[ "${first}" == "1" ]]; then
      first=0
    else
      sleep "${interval}"
    fi
    poll_n=$((poll_n + 1))

    local status_block
    # shellcheck disable=SC2086
    if ! status_block=$(ssh ${SSH_OPTS} "${SSH_TARGET}" "
if kill -0 ${pid} 2>/dev/null; then alive=1; else alive=0; fi
log_size=\$(stat -c %s ${REMOTE_DIR}/${log_rel} 2>/dev/null || echo 0)
printf '__STATUS__ alive=%s log_size=%s\\n' \"\$alive\" \"\$log_size\"
tail -c +${offset} ${REMOTE_DIR}/${log_rel} 2>/dev/null || true
printf '__POLL_END__'
" 2>/dev/null); then
      fail_count=$((fail_count + 1))
      log "poll #${poll_n}: ssh failed (${fail_count}/${fail_max}) — повторю через ${interval}s"
      if (( fail_count >= fail_max )); then
        log "слишком много неудачных poll'ов — выхожу из цикла."
        log "удалённый процесс pid=${pid} НЕ убит и продолжит работу."
        log "logs/results можно забрать позже: scripts/run_remote2.sh pull"
        return 1
      fi
      continue
    fi
    fail_count=0

    status_block="${status_block%__POLL_END__}"

    local header rest
    if [[ "${status_block}" == *$'\n'* ]]; then
      header="${status_block%%$'\n'*}"
      rest="${status_block#*$'\n'}"
    else
      header="${status_block}"
      rest=""
    fi
    header="${header%$'\r'}"
    if [[ "${header}" != __STATUS__* ]]; then
      log "неожиданный заголовок poll: ${header}"
      continue
    fi

    local alive log_size
    alive="${header#*alive=}"; alive="${alive%% *}"
    log_size="${header##*log_size=}"
    log_size="${log_size%$'\r'}"

    if [[ -n "${rest}" ]]; then
      printf '%s' "${rest}"
    fi

    if [[ "${log_size}" =~ ^[0-9]+$ ]]; then
      if (( poll_n == 1 )) || (( log_size == prev_log_size )); then
        log "poll #${poll_n}: alive=${alive} log_size=${log_size}"
      fi
      prev_log_size=${log_size}
      offset=$((log_size + 1))
    fi

    if [[ "${alive}" == "0" ]]; then
      local tail_final
      # shellcheck disable=SC2086
      tail_final=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
        "tail -c +${offset} ${REMOTE_DIR}/${log_rel} 2>/dev/null || true; printf '__POLL_END__'" \
        2>/dev/null) || tail_final=""
      tail_final="${tail_final%__POLL_END__}"
      if [[ -n "${tail_final}" ]]; then
        printf '%s' "${tail_final}"
      fi
      return 0
    fi
  done
}

read_remote_exit() {
  local exit_rel="$1"
  local exit_str=""
  # shellcheck disable=SC2086
  exit_str=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "cat ${REMOTE_DIR}/${exit_rel} 2>/dev/null" 2>/dev/null || true)
  exit_str="${exit_str//[$'\t\r\n ']}"
  if [[ "${exit_str}" =~ ^[0-9]+$ ]]; then
    printf '%s' "${exit_str}"
  else
    printf '%s' "1"
  fi
}

run_bench() {
  clean_remote_build
  push_code
  local remote_args
  remote_args="$(quote_args "$@")"

  local run_id
  run_id="$(date -u +%Y%m%dT%H%M%SZ)_$$"
  local log_rel=".bench_runs/${run_id}.log"
  local exit_rel=".bench_runs/${run_id}.exit"
  local pid_rel=".bench_runs/${run_id}.pid"

  log "remote run id=${run_id}"
  log "  remote_dir: ${REMOTE_DIR}"
  log "  log:        ${REMOTE_DIR}/${log_rel}"
  log "  exit:       ${REMOTE_DIR}/${exit_rel}"
  log "  local pull: ${LOCAL_LOGS_DIR}/"
  log "запуск: python3 scripts/benchmark.py${remote_args}"

  local pid
  pid=$(start_remote_bench "${remote_args}" "${log_rel}" "${exit_rel}" "${pid_rel}") || {
    log "не удалось запустить процесс на сервере"
    return 1
  }
  pid="${pid//[$'\t\r\n ']}"
  if [[ -z "${pid}" || ! "${pid}" =~ ^[0-9]+$ ]]; then
    log "не получили валидный PID удалённого процесса (got: '${pid}')"
    return 1
  fi
  log "remote pid=${pid} (poll каждые ${REMOTE_POLL_INTERVAL}s)"

  # shellcheck disable=SC2064
  trap "interrupt_remote ${pid}" INT TERM

  local poll_rc=0
  poll_remote_bench "${pid}" "${log_rel}" || poll_rc=$?

  trap - INT TERM

  local rc
  if [[ "${poll_rc}" != "0" ]]; then
    rc=1
  else
    rc=$(read_remote_exit "${exit_rel}")
  fi
  log "remote benchmark.py rc=${rc}"

  if [[ "${PULL_LOGS}" == "1" ]]; then
    pull_results || log "pull_results failed (продолжаю)"
  fi
  return "${rc}"
}

bootstrap() {
  log "bootstrap: apt-get + pip install на сервере (sudo требуется)"
  push_code
  # shellcheck disable=SC2086
  ssh -t ${SSH_OPTS} "${SSH_TARGET}" "bash -lc '
    set -euo pipefail
    cd ${REMOTE_DIR}
    sudo apt-get update
    xargs -a apt.txt sudo apt-get install -y
    python3 -m pip install --user --break-system-packages --upgrade pip
    python3 -m pip install --user --break-system-packages -r pip.txt
  '"
}

remote_shell() {
  # shellcheck disable=SC2086
  exec ssh -t ${SSH_OPTS} "${SSH_TARGET}" "cd ${REMOTE_DIR} && exec \$SHELL -l"
}

clean_remote_build() {
  log "clean: rm -rf ${REMOTE_DIR}/bench_build"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "rm -rf ${REMOTE_DIR}/bench_build"
}

cmd="bench"
if [[ $# -gt 0 ]]; then
  case "$1" in
    bench|push|pull|ssh|bootstrap|clean)
      cmd="$1"
      shift
      ;;
    -h|--help|help)
      usage
      exit 0
      ;;
  esac
fi

case "${cmd}" in
  bench)     run_bench "$@" ;;
  push)      push_code ;;
  pull)      pull_results ;;
  ssh)       remote_shell ;;
  bootstrap) bootstrap ;;
  clean)     clean_remote_build ;;
  *)
    echo "Неизвестная подкоманда: ${cmd}" >&2
    usage
    exit 2
    ;;
esac
