[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #43 — `1611f23` «PEPIBTX_LNS → EPIBTX, одиночный solver без портфеля» — **iron NEW рекорд LH 81538; 3-е (9.276); конкурент рванул bos (теряем bos LH)**

- **Конфиг:** planner с портфельного **PEPIBTX_LNS** на одиночный **EPIBTX** (нет portfolio, нет LNS). Мотивация (commit) — подозрение на **iron exit-139** у портфельного варианта; одиночный solver как crash-safe. Профиль ≈ plain-EPIBTX (#40).
- **Total: 9.276** под current_max от себя (источник). 3-е место (#41 9.563 > #44 9.512 > #43). plain без LNS: rand-A 8693 (vs #41 11860), fulfill-B 58459 (vs 69980) — warehouse/rand-A просели.
- **🏆 iron NEW LH 81538** — побил #40 80661, наш новый рекорд iron (max 80661→81538). Единственная NEW LH.
- **🚨 bos LH ПОТЕРЯН:** #43 bos=9595 (наш best, ★) но score 0.854 → **конкурент рванул bos-max 9538→≈11235** (+18%). Это просадило bos-скоры ВСЕХ сабов ~15% → combined-флагман #41 актуализ. 9.722→9.563. **5 LH в портфеле** (было 6).
- **⚠ Warnings:** `[Invalid Schedules]` iron/orz/fulfill-A; `[Invalid Actions]` 10/11 (чисто maze-A).
- **Verdict:** plain-EPIBTX = crash-safe hedge, iron-рекорд держим (81538 LH); но по score LNS (#41/#44 ~9.5) > plain (#43 9.28). #44 далее подтвердил, что LNS не крашится → plain не нужен.

## Сводка «что принёс»

Что принёс #43 (PEPIBTX_LNS → EPIBTX, одиночный solver без портфеля):
- **iron NEW рекорд LH 81538** (побил #40 80661) — plain EPIBTX (одиночный solver, без portfolio/LNS); мотивация — защита от подозрения на iron exit-139 у портфельного PEPIBTX_LNS. Total 9.276 (3-е место).
- **Конкурент рванул bos 9538→≈11235** в это окно → мы потеряли bos LH (наш best #43=9595/0.854 ★). Это просадило bos-скоры ВСЕХ сабов ~15% → combined-флагман #41 актуализ. 9.722→9.563.
- **Профиль ≈ plain (#40):** iron/bos высоко, warehouse/rand-A низко (нет LNS): rand-A 8693 (vs #41 LNS 11860), fulfill-B 58459 (vs 69980), fulfill-A 21908. НЕ дотянул до #41/#44-LNS (~9.5).
- **⚠** `[Invalid Schedules]` iron/orz/fulfill-A; `[Invalid Actions]` 10/11 (чисто maze-A).
- **Вывод:** plain-EPIBTX (#43) = crash-safe hedge, но LNS (#41/#44) выше по score. **iron-рекорд 81538 — наш (держим LH).**

---
**Пересборка:** `git checkout 1611f23 -- solution/src/ && ./compile.sh`
