#!/usr/bin/env bash
# Bootstrap for the GPU bench box: build tooling + idle auto-stop watchdog.
# Runs once at first boot via cloud-init; logs land in /var/log/cloud-init-output.log.
set -euxo pipefail

export DEBIAN_FRONTEND=noninteractive
apt-get update -y
# libboost-all-dev: lifelong links Boost; time: /usr/bin/time -v (RSS highwater);
# sysstat: pidstat (per-lane CPU%); gawk: portable awk for the samplers.
apt-get install -y build-essential cmake ninja-build python3-pip tmux htop jq \
  libboost-all-dev time sysstat gawk
python3 -m pip install 'pybind11-global>=2.10.1' numpy
# CMakeLists check_language(CUDA) silently degrades to a CPU-only build when
# nvcc is absent -- the gpu_dist lane would be silently inert. The DLAMI ships
# CUDA under /usr/local/cuda; plain Ubuntu AMIs need the toolkit installed.
test -x /usr/local/cuda/bin/nvcc || apt-get install -y nvidia-cuda-toolkit

# --- Idle auto-stop watchdog --------------------------------------------------
# Stops (never terminates) the instance after IDLE_ROUNDS consecutive idle
# checks. Idle = no logged-in session AND 5-minute load average below
# LOAD_THRESHOLD, so long benchmark runs in detached tmux keep the box alive
# through their CPU load. Touch /var/tmp/keep-alive to pause the watchdog.
cat >/usr/local/bin/idle-stop.sh <<'WATCHDOG'
#!/usr/bin/env bash
set -u
LOAD_THRESHOLD="1.0"
IDLE_ROUNDS=6 # 6 checks x 5 min = 30 min of idleness before stopping
COUNTER_FILE="/var/tmp/idle-stop.count"

if [[ -f /var/tmp/keep-alive ]]; then
  echo 0 >"${COUNTER_FILE}"
  exit 0
fi

sessions="$(who | wc -l)"
load="$(cut -d' ' -f2 /proc/loadavg)"
is_idle="$(echo "${sessions} ${load} ${LOAD_THRESHOLD}" | awk '{print ($1 == 0 && $2 < $3) ? 1 : 0}')"

count="$(cat "${COUNTER_FILE}" 2>/dev/null || echo 0)"
if [[ "${is_idle}" == "1" ]]; then
  count=$((count + 1))
else
  count=0
fi
echo "${count}" >"${COUNTER_FILE}"
logger -t idle-stop "sessions=${sessions} load5=${load} idle_rounds=${count}/${IDLE_ROUNDS}"

if ((count >= IDLE_ROUNDS)); then
  logger -t idle-stop "idle limit reached; shutting down (instance stops, EBS persists)"
  shutdown -h now
fi
WATCHDOG
chmod +x /usr/local/bin/idle-stop.sh

cat >/etc/cron.d/idle-stop <<'CRON'
*/5 * * * * root /usr/local/bin/idle-stop.sh
CRON
