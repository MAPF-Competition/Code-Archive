# Executor E-track loop — iter3: max_passes итог + следующие рычаги

Дата: 2026-06-29. Ветка `execution-1/priority-tpg-tuning`.

## max_passes — ИТОГ (Win #1)

- **mp2→mp4 = +7.29% dense within-run** (rand +11.3%), монотонно (mp3 +4.69%), **воспроизведено**
  (mp4: 62045 и 62079 в двух прогонах). Плато на mp4 (mp6/8/12 — шум вокруг mp4).
- **fulfill: НЕЙТРАЛ** (mp4 vs mp2: fulfill-A −2.7%, fulfill-B +1.9% — в пределах fulfill single-run
  шума ~5-8%). mp4 чуть медленнее по wall (больше проходов на 10000 агентов).
- **Решение: сменить дефолт config.hpp:2363 `.max_passes` 2→4** (reversible, env
  `LORR_PRIORITY_TPG_MAX_PASSES`). Гейт: валидация на DEFAULT/TFOG-планере (running bt9dm7flx) —
  переносится ли dense-win на E-track-планер. Если да → коммит дефолта + PR. Если mp4 регрессит TFOG →
  держать mp2 / идея #2.

## Идея #2 — time-budgeted fixpoint convergence (follow-up, NEXT branch)

`next_command` принимает `exec_time_limit`, но **НЕ использует** (policy:1232 `int /*exec_time_limit*/`).
Fixpoint (policy:1349-1416) крутит фиксированный `max_passes`. Дизайн: крутить до сходимости
(`changed==false`) ИЛИ до бюджета времени — полная сходимость на дешёвых малых картах (где она быстра),
авто-кап на дорогом fulfill (10000 агентов). Под флагом `LORR_PRIORITY_TPG_TIME_BUDGET` default-off:
```
const int cap = time_budget ? max(base_passes, 32) : base_passes;
const auto t0 = steady_clock::now();
while (changed && iter_guard < cap) {
    if (time_budget && iter_guard >= base_passes && exec_time_limit > 0
        && elapsed_ms(t0) > exec_time_limit*6/10) break;  // оставить ~40% на predict_resolve
    iter_guard++; ...
}
```
Раскомментить `exec_time_limit`. EV умеренный (dense-плато mp4 → беспл. проходов мало; но снимает
fulfill wall-cost mp4 на реальном eval, где executor конкурирует за время тика). Тестить ПОСЛЕ max_passes PR.

## Следующие рычаги (после max_passes), по EV

1. **Priority-weight sweep** (dist=100/staged=1/age=10/delay=50, env config.cpp:490-499) — НЕ свипались
   на top-scheduler-фрейме. Определяют GO-порядок в congestion → rand/room/fulfill. Low-risk, env-driven.
   Свип по одному: age{10,30,50}, dist{50,100,200}, delay{0,50,100} на rand+room.
2. **EXEC-20 re-sort priority между fixpoint-проходами** — сейчас сорт 1 раз (policy:1300). С учётом
   что mp помогает, boost STOP'нутых (blocked) между проходами может compound. Цена: re-sort/проход.
3. **predict_resolve coverage** — остаточные reject'ы (~1-1.7%). ОСТОРОЖНО: −27% over-STOP урок.

Не делать: EXEC-02/03 (мертвы, [[project_exec_delay_stop_false_premise]]), swap_check/chain_bonus/
random_tie (research-негатив), map-name диспатч (запрещён E-track).
