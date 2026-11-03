# 62. Ускорить preprocess планера (`init_smart_dist_dp`) — путь считается дважды + аллокации

**Приоритет:** P3 (perf, не блокер). **Тип:** planner perf. **Reversible:** да (каждый пункт независим,
compile-smoke).

## Контекст / замер
На fulfill-A (10000 агентов, LEAD X=1, budget=180ms) per-boundary фазы PEPIBTX_LNS (out.json
`metrics.planner.active`, замер 2026-07-19 planning-54):
- `solve_time_ms` (LNS-луп) = 154ms
- **`preprocess_time_ms` = 49ms** (надмножество: `clear()` = recompute_order + init_smart_dist +
  init_robot_desires + init_seed_desires), из них
- **`init_smart_dist_dp` = 37ms** ← доминанта setup'а.

Т.е. ~⅓ бюджета уходит на setup ДО LNS. На больших картах (iron/orz) хуже. HM = **Precomputed**
(O(1) get) → узкое место НЕ HM-запрос, а **вычисление путей операций** `compute_op_paths`.

`init_smart_dist_dp` (`epibtx.cpp:1682`): на каждый агент (10k) × каждую op (18 после фильтра
`verify_operation`, depth=3) считает `compute_op_paths` (9 graph-lookups + 3 heap-аллокации `Path`)
+ `validate_path` + (для valid) `get_smart_dist_IMPL`.

## Находки (верифицировано по коду)
1. **Путь считается ДВАЖДЫ на valid op.** `init_smart_dist_dp` кладёт пути в `local_op_*`
   (`epibtx.cpp:1724` compute_op_paths), но `get_smart_dist_IMPL` (`epibt.cpp:105`) зовёт
   `oneshot_nodes_path` → **пересчитывает `compute_op_paths` заново** (через thread_local ring),
   игнорируя готовый `local_op_*` (доступен через `EPIBTX::op_nodes_path`, `epibtx.cpp:63`).
   get_smart_dist_IMPL — init-only (потом `get_smart_dist` читает кэш `smart_dist_dp`).
2. **`compute_op_paths` (`operations_map.cpp:20`) аллоцирует 3 heap-вектора `Path` на вызов** —
   на 10k×18 (+ recompute) сотни тысяч мелких malloc/free каждый solve.
3. **Пути СТАТИЧНЫ:** `compute_op_paths(node, op)` зависит только от геометрии карты (get_to_node/
   get_to_edge — предпосчитанные graph-таблицы), НЕ от рантайма. Пересчитываются на КАЖДОМ solve
   (2000 boundary'ев/прогон × 180k = 360M пересчётов), хотя можно предпосчитать per-(node, op) ОДИН
   раз: 70k узлов × 18 op × 3 пути × depth3 ≈ 45-136 МБ (< threshold 2 ГБ) → влезает.

## Оптимизации (по возрастанию impact)
- **(a)** убрать recompute в `get_smart_dist_IMPL` — юзать `local_op_*` (сделать доступ виртуальным
  `op_nodes_path` в EPIBT, EPIBTX override, либо inline smart_dist в init_smart_dist_dp).
- **(b)** `compute_op_paths` писать в переиспользуемые пред-размеренные буферы (out-params), без
  per-call аллокаций; `local_op_*` персистить между solve (resize, не assign).
- **(c) КРУПНЕЙШИЙ:** предпосчитать op-пути per-(node, op) один раз при init (flat-таблица) →
  `init_smart_dist_dp`/`get_smart_dist_IMPL`/`add_path`/`remove_path` становятся lookup'ом, убирает
  per-solve вычисление путей целиком. ⚠ проверить, что ops-пул не меняется в рантайме (delay_wait_prefix
  открывает WC/WR — но это фикс на старте, не per-solve).

## Метод
Сначала **проинструментировать `init_smart_dist_dp`** раздельными таймерами (compute_op_paths vs HM-get
vs validate vs остальное) → подтвердить, что compute_op_paths доминирует (HM=Precomputed → ожидаемо),
потом бить в доминанту. Проверять: `preprocess_time_ms`/`init_smart_dist_time_ms` в out.json ДО/ПОСЛЕ +
`finished` (не должен упасть — байт-в-байт логика, только быстрее). Валидировать на fulfill-A + iron
(там setup ещё дороже). Порождено в planning-54 (LEAD_STEP кампания).
