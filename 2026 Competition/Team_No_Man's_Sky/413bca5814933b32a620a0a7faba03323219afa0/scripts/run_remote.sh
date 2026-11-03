#!/usr/bin/env bash
#
# Гоняет scripts/benchmark.py на удалённом сервере: rsync кода туда,
# запуск, rsync логов/CSV обратно. Без коммитов в git.
#
# Конвенция: --steps дефолт 10000 и --threads 1 дефолт (оба можно не писать).
# Map-type группы: --scenario simple | tunnel | maze | room | rand | dense
#   (раскрываются в наборы карт; simple=simple-1..8, tunnel=tunnel-2..28,
#   maze=maze-*, room=room-*, rand=rand-A/B/C/D). dense = ВЕСЬ малый набор разом
#   (simple+tunnel+maze+room+rand) — не перечисляй его вместе с компонентами,
#   иначе они продублируются.
#
# Пример (флагман на dense-наборе; steps=10000/threads=1 — дефолты):
#   ./scripts/run_remote.sh --scenario dense \
#       --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE
#
# Все доп. флаги после имени подкоманды пробрасываются в benchmark.py
# как есть. Чтобы прогнать без симуляторных delays:
#   ./scripts/run_remote.sh --scenario dense \
#       --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
#       --delay disable --steps 10000
#
# Combined-трек: executor каждый тик переписывает staged_actions
# жадным 1-step lookahead (--micro-planners ENABLE). Требует --combined-mode
# (прокидывает --disableStagedActionValidation в lifelong):
#   ./scripts/run_remote.sh --scenario dense \
#       --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
#       --micro-planners DISABLE ENABLE --combined-mode --steps 10000
#
# Подкоманды:
#   bench (default) — push + run + pull
#   push            — только синк кода на сервер
#   pull            — тянуть logs/ и results/ с сервера (mirror, --delete)
#   ssh             — интерактивный shell на сервере в REMOTE_DIR
#   bootstrap       — установить apt.txt + pip.txt на сервере (нужен sudo)
#   clean           — снести bench_build/ на сервере (на случай побитого линка /
#                     пустого lifelong → Exec format error при запуске)
#
# Флаги bench:
#   --kill-running  — если на сервере уже идёт СВОЙ benchmark.py/lifelong, bench
#                     по умолчанию ОТКАЗЫВАЕТСЯ стартовать (иначе снёс бы общий
#                     bench_build под работающим → гонка/порча CSV) и печатает,
#                     что именно крутится. С --kill-running сначала останавливает
#                     запущенное (pkill своих процессов), потом стартует.
#                     Остальные флаги прокидываются в benchmark.py как есть.
#
# Переменные окружения (с дефолтами):
#   REMOTE_USER=evyukhnevich
#   REMOTE_HOST                       # IP/host сервера; если пусто — читается из
#                                     # .remote_host в корне проекта (gitignored)
#   REMOTE_HOST_FILE=<repo>/.remote_host  # путь к файлу с IP/host сервера
#   REMOTE_PORT=2222                  # порт SSH сервера (дефолт 2222)
#   REMOTE_DIR=LORR26_Straple         # относительно $HOME на сервере
#   SSH_OPTS=""                       # доп. опции ssh (напр. "-i ~/.ssh/id_ed25519")
#                                     # keepalive (ServerAliveInterval=10) добавляется автоматически
#   PULL_LOGS=1                       # 0 — не тянуть logs/ назад
#   PULL_JSON=1                       # 0 — не тянуть тяжёлые out_*.json (траектории);
#                                     #     CSV/png/runs тянутся. Ускоряет большие свипы.
#   REMOTE_POLL_INTERVAL=10           # как часто (в секундах) опрашивать статус
#                                     # удалённого процесса в bench-режиме
#   RESOURCE_SAMPLE_INTERVAL=5        # как часто (сек) сэмплить ресурсы сервера
#                                     # (CPU%/load/RAM/lifelong) в CSV; 0 — выкл.
#                                     # По итогу: logs/remote_resources_<id>.csv +
#                                     # сводка с пиками и флагом CPU-contention.
#
# bench-режим ВСЕГДА сносит bench_build/ перед push+rebuild — защита от
# ABI-mismatch incremental-сборки cmake (см. комментарий в run_bench()).
#
# bench-режим запускает benchmark.py через setsid: bash-обёртка становится
# session/group leader (PGID == PID), процесс отвязан от ssh-tty, разрыв
# соединения его НЕ убивает. Локальный цикл polling'а каждые
# REMOTE_POLL_INTERVAL секунд проверяет PID и тянет инкрементальный
# хвост логфайла (logs/remote_run_<id>.log на сервере). Heartbeat-строки
# benchmark.py ([hb] phase=...) попадают в этот лог и выводятся локально.
#
# При локальном Ctrl-C interrupt_remote шлёт SIGTERM/SIGKILL на ВСЮ
# process group (kill -- -PID) — иначе python3-внук осиротевает и
# продолжает крутиться на сервере. Поэтому setsid обязателен.

set -euo pipefail

REMOTE_USER="${REMOTE_USER:-evyukhnevich}"
# IP/host сервера не хранится в репозитории: берётся из env REMOTE_HOST либо из
# файла .remote_host в корне проекта (gitignored). Резолв из файла — ниже, после
# вычисления REPO_ROOT.
REMOTE_HOST="${REMOTE_HOST:-}"
REMOTE_DIR="${REMOTE_DIR:-LORR26_Straple}"
# Порт SSH сервера (слушает на 2222, не на дефолтном 22). Переопределяется env
# REMOTE_PORT. Через SSH_OPTS его подхватывают и ssh, и rsync (-e "ssh ${SSH_OPTS}").
REMOTE_PORT="${REMOTE_PORT:-2222}"
# Keepalive: пакет каждые 10s, до 6 пропущенных (≈60s до разрыва).
# Дописывается ПЕРЕД пользовательским SSH_OPTS, чтобы пользователь мог
# переопределить значения, если очень нужно.
SSH_KEEPALIVE_OPTS="-o ServerAliveInterval=10 -o ServerAliveCountMax=6 -o TCPKeepAlive=yes"
SSH_OPTS="-p ${REMOTE_PORT} ${SSH_KEEPALIVE_OPTS} ${SSH_OPTS:-}"
PULL_LOGS="${PULL_LOGS:-1}"
# PULL_JSON=0 — НЕ тянуть тяжёлые out_*.json (per-tick траектории, до ~12MB/сценарий
# на room/rand; не нужны для throughput, только для viz). CSV/png/runs тянутся как
# обычно. Резко ускоряет pull на больших свипах (logs/ может раздуться до ~1GB).
PULL_JSON="${PULL_JSON:-1}"
REMOTE_POLL_INTERVAL="${REMOTE_POLL_INTERVAL:-10}"
# Как часто (сек) сэмплить ресурсы сервера (CPU/load/RAM/lifelong) в CSV во время
# bench. 0 — выключить мониторинг.
RESOURCE_SAMPLE_INTERVAL="${RESOURCE_SAMPLE_INTERVAL:-5}"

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

# Exclude-лист синхронизирован с .gitignore: всё, что генерируется/локальное.
# Примечание: logs/ и results/ на сервере при push НЕ трогаем (excluded);
# чистка logs/ и results/ из benchmark.py — единственный источник удаления.
# При pull обе папки забираются с --delete (mirror) — см. pull_results().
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
  "logs*/"
  "bench_results/"
  "results/"
  "proposal/"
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
  printf '\033[1;34m[run_remote]\033[0m %s\n' "$*" >&2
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
  # Убедимся, что каталог на сервере существует.
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "mkdir -p ${REMOTE_DIR}"
  # shellcheck disable=SC2046
  rsync -az --delete $(rsync_progress_args) \
    $(rsync_excludes_args) \
    -e "ssh ${SSH_OPTS}" \
    "${REPO_ROOT}/" "${SSH_TARGET}:${REMOTE_DIR}/"
}

pull_results() {
  # logs/ — единое зеркало сервера (--delete). benchmark.py сам чистит logs/
  # перед прогоном (если не передан --keep-logs), так что сервер = источник
  # истины: всё внутри logs/ — *.log, out_*.json, benchmark_results*.csv,
  # heatmap_*.png (если был --heatmaps png). Локальные накапливания → если
  # нужны, копировать в отдельную папку до следующего bench/pull.
  # PULL_JSON=0 → исключаем тяжёлые out_*.json (per-tick траектории). --delete всё
  # равно зеркалит, но --exclude'нутые файлы не удаляются локально (protect) и не
  # качаются. Папка out/ (если benchmark.py туда кладёт) тоже под out_*.json маской.
  # shellcheck disable=SC2086
  if ssh ${SSH_OPTS} "${SSH_TARGET}" "test -d ${REMOTE_DIR}/logs" 2>/dev/null; then
    log "pull ${SSH_TARGET}:${REMOTE_DIR}/logs/ -> ${REPO_ROOT}/logs/ (mirror)"
    mkdir -p "${REPO_ROOT}/logs"
    if [[ "${PULL_JSON}" == "0" ]]; then
      log "PULL_JSON=0 — пропускаю out_*.json (тяжёлые траектории)"
      rsync -az --delete $(rsync_progress_args) \
        --exclude='out_*.json' --exclude='out/' \
        -e "ssh ${SSH_OPTS}" \
        "${SSH_TARGET}:${REMOTE_DIR}/logs/" "${REPO_ROOT}/logs/"
    else
      rsync -az --delete $(rsync_progress_args) \
        -e "ssh ${SSH_OPTS}" \
        "${SSH_TARGET}:${REMOTE_DIR}/logs/" "${REPO_ROOT}/logs/"
    fi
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
  # Запускает python3 scripts/benchmark.py на сервере, отвязав от ssh-сессии.
  # На stdout печатает один PID нового process group leader (или ничего при ошибке).
  # Аргументы: 1=remote_args (уже %q-quoted), 2=log_rel, 3=exit_rel, 4=pid_rel.
  local remote_args="$1"
  local log_rel="$2"
  local exit_rel="$3"
  local pid_rel="$4"
  local res_rel="$5"

  # Wrapper: первой строкой пишем PID самой bash-обёртки в pid_rel — это
  # надёжный источник истины, не полагаемся на `$!` (после setsid он может
  # указывать на промежуточный процесс). Затем запускаем python и сохраняем
  # его exit code. Завернём в bash -c как один аргумент через %q — внутри
  # подстрока с ;, $? и > правильно переедет на сервер.
  # Внутри обёртки (та же setsid process-group, что и benchmark.py): стартуем
  # фоновый сэмплер ресурсов (если RESOURCE_SAMPLE_INTERVAL>0), записываем PID
  # самой обёртки, гоняем benchmark.py, сохраняем exit, затем глушим сэмплер.
  # Сэмплер всё равно умрёт с group'ой (kill -- -PGID), explicit kill — чистый путь.
  local sampler_start=""
  local sampler_stop=""
  if [[ "${RESOURCE_SAMPLE_INTERVAL}" != "0" ]]; then
    sampler_start="bash scripts/remote_resource_sampler.sh ${res_rel} ${RESOURCE_SAMPLE_INTERVAL} >/dev/null 2>&1 & __res_samp=\$!; "
    sampler_stop="; kill \$__res_samp >/dev/null 2>&1 || true"
  fi
  local wrapper
  wrapper="echo \$\$ > ${pid_rel}; ${sampler_start}python3 scripts/benchmark.py${remote_args}; echo \$? > ${exit_rel}${sampler_stop}"
  local wrapper_q
  wrapper_q="$(printf '%q' "${wrapper}")"

  # ВАЖНО: лог и exit-файл живут в .bench_runs/, а НЕ в logs/.
  # benchmark.py в начале делает shutil.rmtree(logs/) — наш активный
  # лог-файл сгорает вместе с папкой, exit-код пишется уже в свежую logs/.
  #
  # setsid: bash-обёртка получает новую сессию, становится session/group
  # leader (PGID == PID). Без этого все потомки сидят в PGID родительского
  # ssh-shell, и kill -- -PID на pid bash'а никого не убивает (PGID != PID),
  # а kill PID убивает только саму обёртку — python3-внук осиротевает и
  # продолжает работать. С setsid kill -- -PID валит всю group, включая
  # python3 и любых его детей (cmake/make/cc1plus при сборке).
  # setsid также отвязывает от controlling tty → SIGHUP при разрыве ssh
  # не доходит, так что nohup тут уже не нужен.
  # </dev/null важен, чтобы фоновой процесс не подвисал на чтении stdin
  # закрывающейся ssh-сессии.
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
  # Завершает удалённую process group по PGID (=PID, т.к. setsid в
  # start_remote_bench сделал bash-обёртку лидером своей группы). Шлём
  # сначала TERM на всю группу, даём 3 секунды на cleanup, потом KILL.
  # Без kill по группе python3-внук осиротеет и продолжит работать.
  # Best-effort: при отсутствии связи просто глотаем ошибку, иначе
  # trap зациклится.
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
  # Ждёт смерти удалённого процесса, печатая прирост лога локально.
  # Возвращает 0 — процесс завершился штатно, 1 — отвалились по count.
  local pid="$1"
  local log_rel="$2"
  local interval="${REMOTE_POLL_INTERVAL}"
  local offset=1
  local fail_count=0
  local fail_max=30   # ~5 минут при interval=10s
  local prev_log_size=-1
  local poll_n=0
  local first=1

  while :; do
    # Первый poll — сразу, без sleep, чтобы пользователь сразу увидел signal
    # of life (и поймал любую ошибку запуска). Дальше — sleep между poll'ами.
    if [[ "${first}" == "1" ]]; then
      first=0
    else
      sleep "${interval}"
    fi
    poll_n=$((poll_n + 1))

    local status_block
    # Один ssh: проверка PID, размер лога, инкрементальный хвост.
    # Header формата: __STATUS__ alive=<0|1> log_size=<N>
    # __POLL_END__ — sentinel: bash command substitution $(...) обрезает
    # trailing \n у вывода, и без sentinel последний \n хвоста терялся
    # на каждом poll'е — соседние [hb]/строки лога слипались. После
    # подстановки удаляем sentinel и сохраняем настоящий trailing \n.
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
        log "logs/results можно забрать позже: scripts/run_remote.sh pull"
        return 1
      fi
      continue
    fi
    fail_count=0

    # Снимаем sentinel — он только нужен был, чтобы $() не обрезал
    # последний настоящий \n хвоста файла. Если по какой-то причине
    # ssh не дописал sentinel (обрыв соединения), %suffix-операция —
    # no-op, status_block останется как есть.
    status_block="${status_block%__POLL_END__}"

    local header rest
    if [[ "${status_block}" == *$'\n'* ]]; then
      header="${status_block%%$'\n'*}"
      rest="${status_block#*$'\n'}"
    else
      header="${status_block}"
      rest=""
    fi
    # Trim возможный \r на конце header (CR от удалённого printf редок,
    # но если sshd навесит — regex проверки log_size провалятся).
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

    # Локальный signal-of-life: если новых байт нет — короткая статус-строка,
    # чтобы пользователь видел, что polling жив (или, наоборот, что лог завис).
    # Первый poll всегда печатает статус: на старте rest часто пустой, и без
    # этого пользователь после "remote pid=..." видит молчание.
    if [[ "${log_size}" =~ ^[0-9]+$ ]]; then
      if (( poll_n == 1 )) || (( log_size == prev_log_size )); then
        log "poll #${poll_n}: alive=${alive} log_size=${log_size}"
      fi
      prev_log_size=${log_size}
      offset=$((log_size + 1))
    fi

    if [[ "${alive}" == "0" ]]; then
      # Финальная дочитка: между предыдущим poll'ом и моментом смерти могли
      # вылиться последние строки (особенно traceback / "[total] wall time").
      # Берём остаток файла с текущего offset до конца — без проверки PID.
      # Sentinel — та же история, что в основном poll-е: $() съедает
      # trailing \n и без sentinel последняя строка лога обрезалась бы.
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
  # Возвращает в stdout exit code из файла на сервере, или 1 при ошибке.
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

# Страж от конкурирующих прогонов: на сервере НЕ должно быть уже работающего
# benchmark.py / lifelong (свои процессы) — иначе новый bench снесёт общий
# bench_build/ под работающим (ABI-mismatch, краши) и оба пишут в один CSV.
# $1 = kill_running (1 → остановить найденное и продолжить; 0 → отказать).
# Возвращает 0, если можно стартовать; 1 — если заблокировано.
guard_no_concurrent_bench() {
  local kill_running="$1"
  local running
  # Только СВОИ процессы (-u): на shared-хосте чужие прогоны используют свой
  # bench_build в своём $HOME и нам не мешают (и убить их всё равно нельзя).
  # shellcheck disable=SC2086
  running=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "pgrep -u \$(id -un) -af '[s]cripts/benchmark.py' 2>/dev/null || true; \
     pgrep -u \$(id -un) -af 'bench_build/[l]ifelong' 2>/dev/null || true" 2>/dev/null) || true
  running="$(printf '%s' "${running}" | sed '/^[[:space:]]*$/d')"
  if [[ -z "${running}" ]]; then
    return 0
  fi
  log "⚠ На сервере УЖЕ идёт прогон (benchmark.py / lifelong):"
  printf '%s\n' "${running}" | sed 's/^/      /'
  if [[ "${kill_running}" != "1" ]]; then
    log "ОТКАЗ: новый bench снёс бы общий bench_build под работающим → гонка/порча CSV."
    log "  Дождись завершения, или перезапусти с флагом --kill-running, чтобы"
    log "  остановить запущенное и продолжить."
    return 1
  fi
  log "--kill-running: останавливаю запущенные прогоны (только свои процессы)…"
  # pkill -u свои: SIGTERM, пауза, затем SIGKILL. Чужих не трогает (нет прав).
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "pkill -TERM -u \$(id -un) -f '[s]cripts/benchmark.py' 2>/dev/null || true; \
     pkill -TERM -u \$(id -un) -f 'bench_build/[l]ifelong' 2>/dev/null || true; \
     sleep 3; \
     pkill -KILL -u \$(id -un) -f '[s]cripts/benchmark.py' 2>/dev/null || true; \
     pkill -KILL -u \$(id -un) -f 'bench_build/[l]ifelong' 2>/dev/null || true; \
     sleep 1" 2>/dev/null || true
  # shellcheck disable=SC2086
  running=$(ssh ${SSH_OPTS} "${SSH_TARGET}" \
    "pgrep -u \$(id -un) -af '[s]cripts/benchmark.py' 2>/dev/null || true; \
     pgrep -u \$(id -un) -af 'bench_build/[l]ifelong' 2>/dev/null || true" 2>/dev/null) || true
  running="$(printf '%s' "${running}" | sed '/^[[:space:]]*$/d')"
  if [[ -n "${running}" ]]; then
    log "не удалось остановить (ещё живо):"
    printf '%s\n' "${running}" | sed 's/^/      /'
    return 1
  fi
  log "остановлено, продолжаю."
  return 0
}

run_bench() {
  # Извлекаем наш флаг --kill-running (benchmark.py его не знает), остальное
  # прокидываем как есть.
  local kill_running=0
  local -a passthru=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --kill-running) kill_running=1; shift ;;
      *) passthru+=("$1"); shift ;;
    esac
  done
  set -- ${passthru[@]+"${passthru[@]}"}

  # Страж: не стартуем поверх работающего прогона (см. выше).
  if ! guard_no_concurrent_bench "${kill_running}"; then
    return 1
  fi

  # Всегда сносим bench_build/ перед push+rebuild. cmake-инкрементал
  # на этом репозитории периодически пропускает пересборку зависимых TU
  # при изменении layout struct'ов в *.hpp (config::Config — самый громкий
  # пример: добавили поле в SchedulerConfig → один .o читает Config со
  # старым sizeof, другой с новым → `get_config().threads = 0` вместо 30 →
  # scheduler фактически не работает). benchmark.py тоже делает clean
  # внутри. Дублируем здесь, чтобы remote-bench всегда стартовал с
  # абсолютно чистого build-каталога.
  clean_remote_build
  push_code
  local remote_args
  remote_args="$(quote_args "$@")"

  local run_id
  run_id="$(date -u +%Y%m%dT%H%M%SZ)_$$"
  # .bench_runs/ — не logs/, иначе benchmark.py сносит лог-файл shutil.rmtree
  # в самом начале (перед фазой сборки), и stdout/stderr уезжают в orphan-FD.
  local log_rel=".bench_runs/${run_id}.log"
  local exit_rel=".bench_runs/${run_id}.exit"
  local pid_rel=".bench_runs/${run_id}.pid"
  local res_rel=".bench_runs/${run_id}.resources.csv"

  log "remote run id=${run_id}"
  log "  log:  ${REMOTE_DIR}/${log_rel}"
  log "  exit: ${REMOTE_DIR}/${exit_rel}"
  log "запуск: python3 scripts/benchmark.py${remote_args}"

  # --build-jobs намеренно не инжектим: benchmark.py сам выбирает дефолт как
  # min(os.cpu_count(), parallel * threads). На сервере os.cpu_count() вернёт
  # тамошние ядра, так что локальные особенности не важны. Пользователь всё
  # ещё может передать --build-jobs N сам.
  # pybind11-global (из pip.txt) кладёт cmake-конфиг в ~/.local/share/cmake/pybind11,
  # но Python-модуля `pybind11` он не даёт, поэтому `python3 -m pybind11 --cmakedir`
  # не работает. Дотягиваемся до CMake через прямую env-переменную pybind11_DIR.
  local pid
  pid=$(start_remote_bench "${remote_args}" "${log_rel}" "${exit_rel}" "${pid_rel}" "${res_rel}") || {
    log "не удалось запустить процесс на сервере"
    return 1
  }
  pid="${pid//[$'\t\r\n ']}"
  if [[ -z "${pid}" || ! "${pid}" =~ ^[0-9]+$ ]]; then
    log "не получили валидный PID удалённого процесса (got: '${pid}')"
    return 1
  fi
  log "remote pid=${pid} (poll каждые ${REMOTE_POLL_INTERVAL}s)"

  # Ctrl-C / SIGTERM → попытка корректно убить удалённый процесс.
  # shellcheck disable=SC2064
  trap "interrupt_remote ${pid}" INT TERM

  local poll_rc=0
  poll_remote_bench "${pid}" "${log_rel}" || poll_rc=$?

  trap - INT TERM

  local rc
  if [[ "${poll_rc}" != "0" ]]; then
    # Слишком много сбоев polling'а — exit code сервер ещё не записал.
    rc=1
  else
    rc=$(read_remote_exit "${exit_rel}")
  fi
  log "remote benchmark.py rc=${rc}"

  report_resource_usage "${res_rel}" "${run_id}"

  if [[ "${PULL_LOGS}" == "1" ]]; then
    pull_results || log "pull_results failed (продолжаю)"
  fi
  return "${rc}"
}

# Тянет CSV ресурсов сервера с прогона и печатает сводку (пики CPU/load/RAM +
# флаг contention, если load1 > ncpu). Сохраняет CSV в logs/ для разбора.
report_resource_usage() {
  local res_rel="$1"
  local run_id="$2"
  [[ "${RESOURCE_SAMPLE_INTERVAL}" == "0" ]] && return 0
  mkdir -p logs
  local local_csv="logs/remote_resources_${run_id}.csv"
  # shellcheck disable=SC2086
  ssh ${SSH_OPTS} "${SSH_TARGET}" "cat ${REMOTE_DIR}/${res_rel} 2>/dev/null" > "${local_csv}" 2>/dev/null || true
  if [[ ! -s "${local_csv}" ]]; then
    rm -f "${local_csv}"
    log "ресурсы: CSV не найден/пуст (мониторинг выключен или прогон не стартовал)"
    return 0
  fi
  local summary
  summary=$(awk -F, 'NR>1 {
      n++; cpus+=$2; if($2+0>cpumax)cpumax=$2+0;
      if($3+0>l1max)l1max=$3+0; if($8+0>memmax)memmax=$8+0; memtot=$7; ncpu=$6;
      if($10+0>nlmax)nlmax=$10+0;
    } END {
      if(n>0){ warn=(l1max>ncpu+0? " ⚠load>ncpu=CPU-contention":"");
        printf "samples=%d cpu avg=%.0f%% peak=%.0f%% | load1 peak=%.2f/ncpu=%s%s | mem peak=%d/%d MB | lifelong peak=%d",
          n, cpus/n, cpumax, l1max, ncpu, warn, memmax, memtot, nlmax }
    }' "${local_csv}")
  log "ресурсы сервера → ${local_csv}"
  log "  ${summary}"
}

bootstrap() {
  log "bootstrap: apt-get + pip install на сервере (sudo требуется)"
  push_code
  # На Ubuntu 24.04+ системный python защищён PEP 668 (externally-managed-environment),
  # поэтому --user без --break-system-packages не сработает. --user кладёт пакеты
  # в ~/.local/lib/python* — систему не трогает, break-флаг лишь обходит проверку.
  # pybind11::embed в driver.cpp загружает системный python, поэтому именно system
  # python3 + user-site подходит (venv усложнил бы CMake-детект для сборки lifelong).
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
