[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #50 — `31e4395` «override: rand → SYNC_STEP на d3 (чистый re-test p16×t4)» — **🏆 НОВЫЙ ФЛАГМАН 9.363 (1-е); рекорд tasks 216942; 0 LH, 3 NEW ★ best (maze-A/B, room-B)**

- **Конфиг:** flagship EPIBTX_LNS **depth=3** (откат с d4), override режимов: **ВСЕ малые карты (rand/maze/room) → SYNC**, крупные (fulfill/iron/orz/bos) → STEP. Прежнее rand→STEP было артефактом d4-коллапса; чистый A/B (p16×t4 без oversubscribe, `depth_mode_matrix_2026-06-27.md`): rand·SYNC **+3.3% LNS / +2.1% EPIBTX** на d3, все 4 сценария SYNC/нейтрал вне between-run шума.
- **🏆 Total: 9.363 (1-е) — НОВЫЙ ФЛАГМАН**, обогнал #48 (актуализ. 9.148), #41 (9.108). Рекорд по tasks 216942. eval-отчёт показывает 9.364 (sum округлённых ячеек); наш exact-sum 9.363 (расхождение 0.001 — fulfill-B 0.99957 округл. до 1.000). Флагман **по балансу** (как #41), не по LH.
- **SYNC на малых broadly помог (vs #48):** maze-B 213→237 (+11%), maze-A 189→194, room-A 905→924, room-B 909→916, orz 7910→7928; iron 77498 (vs 76739), fulfill-A 22916 (vs 22530) тоже выше. fulfill-B 72698 ≈ #48 72729; fulfill-C 8191 чуть ниже #48 8353.
- **0 NEW LH:** fulfill-B 72698 округл. 1.000 но < #48 72729 (LH у #48); rand-A 18157 < #49 18427 (LH у #49). **3 NEW ★ best: maze-A 194, maze-B 237 (отобрал у #19 228 — впервые с #19!), room-B 916.**
- **🚨 конкурент вырос:** iron 90815→≈91389 (iron-скоры всех −; #47 0.901→0.895), room-B 963→≈995 (+3.3%), bos 12247→≈12261. Просадило старые сабы.
- **⚠ rand·SYNC d3-специфичен:** на d4 SYNC = −53% на rand (d4-коллапс). При возврате к d4 убрать RAND из SYNC-группы.
- **⚠ Warnings:** `[Invalid Actions]` 9/11; `None` на maze-A/maze-B; `[Invalid Schedules]` orz.
- **Verdict:** **rand→SYNC + все-малые→SYNC на d3 — реальный плюс (+0.2 над #48 по балансу), новый combined-оптимум; для сабмита #50.** iron остаётся узким местом (конкурент 91389 vs наш best 81835 plain). **POTENTIAL = 10.281.**

## Сводка «что принёс»

Что принёс #50 (override: rand → SYNC_STEP на d3, все малые карты → SYNC — новый флагман):
- **Конфиг:** flagship EPIBTX_LNS **depth=3** (откат с d4), override режимов: **ВСЕ малые карты (rand/maze/room) → SYNC**, крупные (fulfill/iron/orz/bos) → STEP. Прежнее rand→STEP было артефактом d4-коллапса; на d3-флагмане rand хочет SYNC (чистый A/B p16×t4 без oversubscribe: rand·SYNC +3.3% LNS / +2.1% EPIBTX, все 4 сценария SYNC/нейтрал вне шума — `depth_mode_matrix_2026-06-27.md`).
- **🏆 НОВЫЙ ФЛАГМАН: Total 216942 / 9.363** (eval-отчёт 9.364 = sum округлённых ячеек; наш exact-sum 9.363, расхождение 0.001 из-за fulfill-B 0.99957→1.000) — **рекорд по tasks**, обогнал #48 (актуализ. 9.148), #41 (9.108). Флагман **по балансу** (как #41), не по LH.
- **SYNC на малых broadly помог (vs #48):** maze-B 213→237 (+11%), maze-A 189→194, room-A 905→924, room-B 909→916, orz 7910→7928. iron 77498 (vs #48 76739), fulfill-A 22916 (vs 22530) — тоже выше. fulfill-B 72698 ≈ #48 72729, fulfill-C 8191 (vs 8353) чуть ниже.
- **0 NEW LH:** fulfill-B 72698 округляется до 1.000, но < нашего рекорда #48 72729 (LH у #48); rand-A 18157 < #49 18427 (LH у #49). **3 NEW ★ best:** maze-A 194 (>#49 191), **maze-B 237 (отобрал ★ у #19 228 — впервые с #19!)**, room-B 916 (>#48 909).
- **🚨 конкурент вырос на 3 картах:** iron 90815→≈91389 (iron-скоры всех −, #47 0.901→0.895), room-B 963→≈995 (+3.3%), bos 12247→≈12261. Эти рывки просадили старые сабы.
- **⚠ rand·SYNC d3-специфичен:** на d4 SYNC даёт −53% на rand (d4-коллапс). При возврате к d4 — убрать RAND из SYNC-группы. depth=3 — текущий флагман-выбор.
- **⚠ Warnings:** `[Invalid Actions]` 9/11; `None` на maze-A/maze-B; `[Invalid Schedules]` orz.
- **Вывод: rand→SYNC + все-малые→SYNC на d3 — реальный плюс (+0.2 над #48 по балансу), новый combined-оптимум.** Для сабмита #50. iron остаётся узким местом (конкурент 91389, наш best 81835 plain). **POTENTIAL = 10.281.**

---
**Пересборка:** `git checkout 31e4395 -- solution/src/ && ./compile.sh`
