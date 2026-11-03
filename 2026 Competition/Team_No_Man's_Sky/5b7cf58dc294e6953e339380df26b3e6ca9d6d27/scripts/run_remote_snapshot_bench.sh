#!/usr/bin/env bash
#
# Гоняет scripts/epibtx_snapshot_bench.py на удалённом сервере: rsync кода туда,
# запуск (компиляция + генерация снимков + replay-тест + таблица), rsync логов
# обратно. Аналог scripts/run_remote.sh, но для снапшот-стенда EPIBTX
# (см. solution/readme/tooling/epibtx_replay.md). Без коммитов в git.
#
# ИЗОЛЯЦИЯ: на сервере собирается в ОТДЕЛЬНЫЙ каталог `snap_build`
# (EPIBTX_BENCH_BUILD), чтобы не трогать чужой build/ и bench_build/ на
# shared-хосте. Снимки агента генерируются на сервере в agents_snapshots/
# (локальные НЕ пушатся — исключены из rsync).
#
# По умолчанию скрипт ОТКАЗЫВАЕТСЯ стартовать, если на сервере уже идёт любой
# свой прогон (epibtx_snapshot_bench.py ЛИБО benchmark.py / lifelong) — чтобы
# не нагружать CPU поверх работающего вычисления. См. guard ниже.
#
# Пример (все группы; EPIBTX-replay; steps=10000 — дефолт скрипта):
#   ./scripts/run_remote_snapshot_bench.sh --scenario maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D
#   ./scripts/run_remote_snapshot_bench.sh --scenario simple tunnel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --planner EPIBTX_LNS --budget-ms 50
#
# Все доп. флаги после подкоманды пробрасываются в epibtx_snapshot_bench.py
# как есть (--scenario / --steps / --every / --planner / --budget-ms /
# --threads / --limit / --regen / --no-compile).
#
# Подкоманды:
#   bench (default) — push + run + pull
#   push            — только синк кода на сервер
#   pull            — тянуть logs/ с сервера (mirror, --delete)
#   pull-snapshots [группа] — тянуть agents_snapshots/[группа]/ (gz-снимки) в проект
#   push-snapshots [группа] — залить локальные agents_snapshots/[группа]/ на сервер (mirror)
#   ssh             — интерактивный shell на сервере в REMOTE_DIR
#   clean           — снести snap_build/ на сервере
#
# Флаги bench:
#   --kill-running  — остановить ТОЛЬКО свои snapshot-bench процессы
#                     (epibtx_snapshot_bench.py / snap_build/lifelong /
#                     snap_build/epibtx_replay) и продолжить. Чужой
#                     benchmark.py / bench_build НЕ трогается — если он
#                     работает, bench всё равно ОТКАЖЕТСЯ стартовать.
#
# Переменные окружения (с дефолтами):
#   REMOTE_USER=evyukhnevich
#   REMOTE_HOST                       # IP/host сервера; если пусто — читается из
#                                     # .remote_host в корне проекта (gitignored)
#   REMOTE_HOST_FILE=<repo>/.remote_host  # путь к файлу с IP/host сервера
#   REMOTE_DIR=LORR26_Straple         # относительно $HOME на сервере
#   SNAP_BUILD=snap_build             # build-каталог снапшот-стенда на сервере
#   SSH_OPTS=""                       # доп. опции ssh (keepalive добавляется сам)
#   PULL_LOGS=1                       # 0 — не тянуть logs/ назад
#   REMOTE_POLL_INTERVAL=10           # период опроса статуса (сек)

set -euo pipefail

REMOTE_USER="${REMOTE_USER:-evyukhnevich}"
# IP/host сервера не хранится в репозитории: берётся из env REMOTE_HOST либо из
# файла .remote_host в корне проекта (gitignored). Резолв из файла — ниже, после
# вычисления REPO_ROOT.
REMOTE_HOST="${REMOTE_HOST:-}"
REMOTE_DIR="${REMOTE_DIR:-LORR26_Straple}"
SNAP_BUILD="${SNAP_BUILD:-snap_build}"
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

# Локальные/генерируемые артефакты не пушим. agents_snapshots/ — генерируется на
# сервере, локальные снимки (могут быть ~80 МБ) на сервер не льём.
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
  "snap_build/"
  "snap_build*/"
  "cmake-build-*/"
  "*-build/"
  "logs*/"
  "bench_results/"
  "results/"
  "agents_snapshots/"
  ".snap_sim_out/"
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
  printf '\033[1;34m[run_remote_snap]\033[0m %s\n' "$*" >&2
}

rsync_excludes_args() {
  local e
  for e in "${RSYNC_EXCLUDES[@]}"; do
    printf -- '--exclude=%s\n' "$e"
  done
}

rsync_progress_args() {
  if rsync --version 2>/dev/null | head -n1 | grep -Eq 'openrsync|version 2\.'; then
    printf '%s\n' '--stats' '--progress'
  else
    printf '%s\n' '--info=stats1,progress2'
  fi
}

push_code() {
  log "push ${REPO_ROOT} -> ${SSH_TARGET}:${REMOTE_DIR}"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "mkdir -p ${REMOTE_DIR}"
  # shellcheck disable=SC2046
  rsync -az --compress-level=9 --delete $(rsync_progress_args) \
    $(rsync_excludes_args) \
    -e "ssh ${SSH_OPTS}" \
    "${REPO_ROOT}/" "${SSH_TARGET}:${REMOTE_DIR}/"
}

pull_results() {
  # logs/ — зеркало сервера (--delete). epibtx_snapshot_bench.py кладёт туда
  # logs/epibtx_replay_<ts>/ с summary.txt + per-snapshot CSV + gen-логами.
  # -z (в -az) уже жмёт трафик; --compress-level=9 дожимает текстовые логи.
  # sim_*_out.json (траектории) тут вообще не нужны — пишутся вне logs/, но на
  # случай старых прогонов исключаем их из pull явно (как PULL_JSON=0 в run_remote).
  # shellcheck disable=SC2086
  if ssh ${SSH_OPTS} "${SSH_TARGET}" "test -d ${REMOTE_DIR}/logs" 2>/dev/null; then
    log "pull ${SSH_TARGET}:${REMOTE_DIR}/logs/ -> ${REPO_ROOT}/logs/ (mirror)"
    mkdir -p "${REPO_ROOT}/logs"
    # Тянем только свои каталоги стенда (logs/epibtx_replay_*). Чужие тяжёлые
    # out/ и runs/ (от benchmark.py) и трассы sim_*_out.json — НЕ тянем.
    rsync -az --compress-level=9 $(rsync_progress_args) \
      --exclude='sim_*_out.json' --exclude='out_*.json' \
      --include='epibtx_replay_*/' --include='epibtx_replay_*/**' --exclude='*' \
      -e "ssh ${SSH_OPTS}" \
      "${SSH_TARGET}:${REMOTE_DIR}/logs/" "${REPO_ROOT}/logs/"
  else
    log "на сервере нет logs/ — нечего тянуть"
  fi
}

pull_snapshots() {
  # Тянет agents_snapshots/ (gz-снимки) с сервера в проект. Обычный pull (logs/)
  # их не трогает. Аргумент — группа (необязательно):
  #   pull-snapshots fulfill → только agents_snapshots/fulfill/.
  # БЕЗ --delete: локальные группы, которых нет на сервере, не удаляются.
  local sub="${1:-}"
  local remote_path="${REMOTE_DIR}/agents_snapshots/${sub}"
  local local_path="${REPO_ROOT}/agents_snapshots/${sub}"
  # shellcheck disable=SC2086
  if ! ssh ${SSH_OPTS} "${SSH_TARGET}" "test -d ${remote_path}" 2>/dev/null; then
    log "на сервере нет ${remote_path} — нечего тянуть"
    return 0
  fi
  log "pull ${SSH_TARGET}:${remote_path}/ -> ${local_path}/"
  mkdir -p "${local_path}"
  # shellcheck disable=SC2046
  rsync -az --compress-level=9 $(rsync_progress_args) \
    -e "ssh ${SSH_OPTS}" \
    "${SSH_TARGET}:${remote_path}/" "${local_path}/"
}

push_snapshots() {
  # Заливает локальные agents_snapshots/ (gz-снимки) на сервер с --delete
  # (mirror) — заменяет там старосхемные снимки на текущие. Аргумент — группа:
  #   push-snapshots fulfill → только agents_snapshots/fulfill/.
  local sub="${1:-}"
  local local_path="${REPO_ROOT}/agents_snapshots/${sub}"
  local remote_path="${REMOTE_DIR}/agents_snapshots/${sub}"
  if [[ ! -d "${local_path}" ]]; then
    log "локально нет ${local_path} — нечего пушить"
    return 0
  fi
  log "push ${local_path}/ -> ${SSH_TARGET}:${remote_path}/ (mirror)"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "mkdir -p ${remote_path}"
  # shellcheck disable=SC2046
  rsync -az --compress-level=9 --delete $(rsync_progress_args) \
    -e "ssh ${SSH_OPTS}" \
    "${local_path}/" "${SSH_TARGET}:${remote_path}/"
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
  # Запускает epibtx_snapshot_bench.py на сервере, отвязав от ssh-сессии (setsid).
  # Печатает на stdout PID process-group leader. Сборка идёт в SNAP_BUILD.
  local remote_args="$1"
  local log_rel="$2"
  local exit_rel="$3"
  local pid_rel="$4"

  local wrapper
  wrapper="echo \$\$ > ${pid_rel}; EPIBTX_BENCH_BUILD=${SNAP_BUILD} python3 scripts/epibtx_snapshot_bench.py${remote_args}; echo \$? > ${exit_rel}"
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
        log "logs можно забрать позже: scripts/run_remote_snapshot_bench.sh pull"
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

# Страж: НЕ стартуем, если на сервере идёт ЛЮБОЙ свой прогон — ни наш
# snapshot-bench, ни чужой benchmark.py / lifelong (чтобы не нагружать CPU
# поверх работающего вычисления). $1 = kill_running.
guard_no_concurrent_bench() {
  local kill_running="$1"
  local snap_running other_running
  # shellcheck disable=SC2086
  snap_running=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "pgrep -u \$(id -un) -af '[e]pibtx_snapshot_bench.py' 2>/dev/null || true; \
     pgrep -u \$(id -un) -af '${SNAP_BUILD}/[l]ifelong' 2>/dev/null || true; \
     pgrep -u \$(id -un) -af '${SNAP_BUILD}/[e]pibtx_replay' 2>/dev/null || true" 2>/dev/null) || true
  snap_running="$(printf '%s' "${snap_running}" | sed '/^[[:space:]]*$/d')"

  # Чужое вычисление (benchmark.py / bench_build lifelong) — НЕ трогаем, только
  # отказываемся стартовать, чтобы не делить CPU.
  # shellcheck disable=SC2086
  other_running=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "pgrep -u \$(id -un) -af '[s]cripts/benchmark.py' 2>/dev/null || true; \
     pgrep -u \$(id -un) -af 'bench_build/[l]ifelong' 2>/dev/null || true" 2>/dev/null) || true
  other_running="$(printf '%s' "${other_running}" | sed '/^[[:space:]]*$/d')"

  if [[ -n "${snap_running}" && "${kill_running}" == "1" ]]; then
    log "--kill-running: останавливаю свои snapshot-bench процессы…"
    # shellcheck disable=SC2086
    ssh ${SSH_OPTS} "${SSH_TARGET}" \
      "pkill -TERM -u \$(id -un) -f '[e]pibtx_snapshot_bench.py' 2>/dev/null || true; \
       pkill -TERM -u \$(id -un) -f '${SNAP_BUILD}/[l]ifelong' 2>/dev/null || true; \
       pkill -TERM -u \$(id -un) -f '${SNAP_BUILD}/[e]pibtx_replay' 2>/dev/null || true; \
       sleep 3; \
       pkill -KILL -u \$(id -un) -f '[e]pibtx_snapshot_bench.py' 2>/dev/null || true; \
       pkill -KILL -u \$(id -un) -f '${SNAP_BUILD}/[l]ifelong' 2>/dev/null || true; \
       pkill -KILL -u \$(id -un) -f '${SNAP_BUILD}/[e]pibtx_replay' 2>/dev/null || true; \
       sleep 1" 2>/dev/null || true
    snap_running=""
  fi

  if [[ -n "${snap_running}" ]]; then
    log "⚠ На сервере УЖЕ идёт свой snapshot-bench:"
    printf '%s\n' "${snap_running}" | sed 's/^/      /'
    log "ОТКАЗ. Дождись завершения или перезапусти с --kill-running."
    return 1
  fi
  if [[ -n "${other_running}" ]]; then
    log "⚠ На сервере идёт ДРУГОЕ вычисление (benchmark.py / bench_build lifelong):"
    printf '%s\n' "${other_running}" | sed 's/^/      /'
    log "ОТКАЗ: не стартую snapshot-bench поверх работающего прогона (CPU-contention)."
    log "  Это вычисление НЕ трогаю. Дождись его завершения."
    return 1
  fi
  return 0
}

clean_remote_build() {
  log "clean: rm -rf ${REMOTE_DIR}/${SNAP_BUILD}"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "rm -rf ${REMOTE_DIR}/${SNAP_BUILD}"
}

run_bench() {
  local kill_running=0
  local -a passthru=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --kill-running) kill_running=1; shift ;;
      *) passthru+=("$1"); shift ;;
    esac
  done
  set -- ${passthru[@]+"${passthru[@]}"}

  if ! guard_no_concurrent_bench "${kill_running}"; then
    return 1
  fi

  push_code
  local remote_args
  remote_args="$(quote_args "$@")"

  local run_id
  run_id="$(date -u +%Y%m%dT%H%M%SZ)_$$"
  local log_rel=".bench_runs/${run_id}.log"
  local exit_rel=".bench_runs/${run_id}.exit"
  local pid_rel=".bench_runs/${run_id}.pid"

  log "remote run id=${run_id} (build dir: ${SNAP_BUILD})"
  log "  log:  ${REMOTE_DIR}/${log_rel}"
  log "запуск: EPIBTX_BENCH_BUILD=${SNAP_BUILD} python3 scripts/epibtx_snapshot_bench.py${remote_args}"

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
  log "remote epibtx_snapshot_bench.py rc=${rc}"

  if [[ "${PULL_LOGS}" == "1" ]]; then
    pull_results || log "pull_results failed (продолжаю)"
  fi
  return "${rc}"
}

remote_shell() {
  # shellcheck disable=SC2086
  exec ssh -t ${SSH_OPTS} "${SSH_TARGET}" "cd ${REMOTE_DIR} && exec \$SHELL -l"
}

cmd="bench"
if [[ $# -gt 0 ]]; then
  case "$1" in
    bench|push|pull|pull-snapshots|push-snapshots|ssh|clean)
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
  bench)           run_bench "$@" ;;
  push)            push_code ;;
  pull)            pull_results ;;
  pull-snapshots)  pull_snapshots "$@" ;;
  push-snapshots)  push_snapshots "$@" ;;
  ssh)             remote_shell ;;
  clean)           clean_remote_build ;;
  *)
    echo "Неизвестная подкоманда: ${cmd}" >&2
    usage
    exit 2
    ;;
esac
