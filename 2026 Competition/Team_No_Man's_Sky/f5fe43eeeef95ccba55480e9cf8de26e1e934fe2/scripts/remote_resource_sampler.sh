#!/usr/bin/env bash
#
# Сэмплер ресурсов сервера для run_remote.sh: раз в interval секунд пишет в CSV
# загрузку CPU, loadavg, память и число активных lifelong-процессов. Запускается
# в фоне внутри bench-обёртки (та же process-group, что и benchmark.py), поэтому
# умирает вместе с прогоном (kill -- -PGID / pkill / explicit kill после solve).
#
# Назначение: видеть, забит ли сервер (CPU util, load > ncpu = oversubscribe /
# битва за ЦП), сколько ест RAM, сколько симуляций крутится одновременно.
#
# Использование: remote_resource_sampler.sh <output_csv> [interval_sec=5]
#
# Колонки CSV:
#   unix_ts        — время сэмпла (epoch сек)
#   cpu_pct        — загрузка ВСЕХ ядер за интервал (0..100; первый сэмпл 0)
#   load1/5/15     — loadavg (load1 > ncpu ⇒ перегрузка/contention)
#   ncpu           — число логических ядер
#   mem_total_mb   — всего RAM
#   mem_used_mb    — занято RAM
#   mem_avail_mb   — доступно RAM
#   n_lifelong     — сколько lifelong-процессов сейчас выполняется (≈ параллелизм)

set -u

out="${1:?usage: remote_resource_sampler.sh <output_csv> [interval_sec]}"
interval="${2:-5}"

echo "unix_ts,cpu_pct,load1,load5,load15,ncpu,mem_total_mb,mem_used_mb,mem_avail_mb,n_lifelong" > "${out}"

prev_total=0
prev_idle=0

while true; do
  # CPU util через дельту /proc/stat (первая строка cpu).
  read -r _ u nice sys idle iow irq sirq steal _ < /proc/stat || true
  total=$(( u + nice + sys + idle + iow + irq + sirq + steal ))
  idle_all=$(( idle + iow ))
  cpu_pct=0
  if [ "${prev_total}" -gt 0 ]; then
    dt=$(( total - prev_total ))
    di=$(( idle_all - prev_idle ))
    if [ "${dt}" -gt 0 ]; then
      cpu_pct=$(( (100 * (dt - di)) / dt ))
    fi
  fi
  prev_total=${total}
  prev_idle=${idle_all}

  read -r l1 l5 l15 _ < /proc/loadavg || true
  ncpu=$(nproc 2>/dev/null || echo 0)
  mem=$(free -m 2>/dev/null | awk '/^Mem:/{print $2","$3","$7}')
  [ -z "${mem}" ] && mem="0,0,0"
  nlife=$(pgrep -c -f 'bench_build/[l]ifelong' 2>/dev/null || true)
  nlife=${nlife:-0}

  echo "$(date +%s),${cpu_pct},${l1},${l5},${l15},${ncpu},${mem},${nlife}" >> "${out}"
  sleep "${interval}"
done
