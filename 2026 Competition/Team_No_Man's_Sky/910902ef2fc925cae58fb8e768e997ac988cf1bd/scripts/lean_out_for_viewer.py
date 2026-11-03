#!/usr/bin/env python3
"""Ужать out.json до viewer-lean копии для scripts/viewer.html.

Зачем: сырой out.json на fulfill/iron (10000 агентов × 20-60k тиков) раздувается до
500 MB+ в основном за счёт поля `errors` (per-tick лог невалидных действий, ~300 MB)
и `plannerPaths` (запланированные траектории, ~120 MB). Браузер не может fetch'нуть
такую строку — лимит длины JS-строки ~536 MB (V8/Chrome) → viewer.html падает с
"Unexpected end of JSON input". Lean-копия (~130 MB, ВСЕ агенты) грузится штатно.

Что оставляем (всё нужное для реплея + диагностики):
  start, actualPaths, actualSchedule, events, tasks, delayIntervals — реплей позиций,
  цели, назначения; teamSize/makespan/agentMaxCounter/actionModel/version — мета;
  metrics, config — панель «Диагностика по тикам» (metrics.*.series) и конфиг прогона.
Что срезаем: errors, plannerPaths, plannerSchedule, predict*, *Times, *Errors — на
реальный реплей агентов и на metrics.*.series НЕ влияют.

actualPaths копируются как есть (реплей байт-в-байт корректен, все 10000 агентов).

Usage: python3 scripts/lean_out_for_viewer.py IN.json OUT.json
"""
import json
import sys

KEEP = {
    "teamSize", "makespan", "agentMaxCounter", "actionModel", "version",
    "start", "actualPaths", "actualSchedule", "events", "tasks", "delayIntervals",
    "metrics", "config", "numTaskFinished",
}


def main() -> None:
    if len(sys.argv) != 3:
        sys.stderr.write("usage: lean_out_for_viewer.py IN.json OUT.json\n")
        sys.exit(2)
    data = json.load(open(sys.argv[1]))
    lean = {k: v for k, v in data.items() if k in KEEP}
    with open(sys.argv[2], "w") as out:
        json.dump(lean, out, separators=(",", ":"))


if __name__ == "__main__":
    main()
