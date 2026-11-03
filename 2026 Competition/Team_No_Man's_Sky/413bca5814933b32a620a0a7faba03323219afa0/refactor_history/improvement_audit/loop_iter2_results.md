# Improvement loop — iteration 2 (results)

Дата: 2026-06-15. Метод: ultracode (8 агентов = 4 пары имплемент→состязательный
verify, конвейером). **Без сборки/бенчей.** Цель — закрыть весь
«безопасный-без-бенча» тир из очереди iter1 (byte-identical / non-default UB).
Все 4 файла непересекающиеся → параллельные кодеры в main-tree без конфликтов;
ни один не трогает `config.*` (без флагов).

Все 4 verify-вердикта: **SHIP** (is_correct, is_byte_identical_or_safe, ноль
required_fixes/compile_risks/behavior_risks).

## Реализовано (все byte-identical, UNVERIFIED — нужна remote-сборка)

1. **`fplan-weight-scratch`** (perf-identical) — `epibtx.hpp` + `epibtx.cpp`.
   Локальный `std::vector<int32_t> weight(robots.size())` в
   `recompute_order_and_power` (зовётся из `clear()` каждый boundary + ctor) →
   член `order_weight_scratch` + `.assign(robots.size(), 0)`. Экономит heap-alloc
   на boundary (iron N=10k). Byte-identical: `order` — перестановка, каждый
   индекс пишется до чтения; `.assign(n,0)` == zero-init `vector(n)`. Гонки НЕ
   вносит — функция уже мутирует член `robot_power.resize()` (already
   non-reentrant per-instance).

2. **`xcut-matrix-fill`** (perf-identical) — `matrix.hpp`. Добавлен
   `#include <algorithm>`; ручные циклы `fill()` → `std::fill_n(data_,
   linear_size(), value)`, copy-ctor → `std::copy`. План ссылался на
   несуществующее поле `size_` — кодер адаптировал под фактические
   `data_`/`rows_`/`cols_`/`linear_size()`. Только `Matrix<uint32_t>` (POD) →
   лоуерится в memset/memcpy. Empty-matrix edge сохранён.

3. **`xcut-dhm-reset`** (correctness/UB) — `dynamic_heuristic_matrix.cpp` (в
   `src/environment/`, не `src/utils/` — путь в брифе был неверен). `reset()`
   теперь сбрасывает `graph_max_weight_ = -1` (член `int64_t`, sentinel). Чинит
   stale Dial-ring bound при in-process re-init (HM-replay). Флагман
   (dijkstra_lambda=0) — recompute() выходит рано, вывод не меняется. hpp не
   тронут (член уже есть).

4. **`fexec-nullptr-ub`** (UB removal) — `executor_dispatch.cpp:2628`. Ссылка
   `const ::State &src` биндилась к `*(const ::State*)nullptr` через тернарник
   ДО guard'а `continue` = UB при bind. Guard передвинут выше, бинд напрямую
   `env->system_states[ui]`. Byte-identical на реальных входах (ui<size);
   single-tick путь (default-off). Зеркалит безопасный шаблон с :2665.

## Состояние очереди после iter2

Безопасный-без-бенча тир **исчерпан**. Всё оставшееся в очереди (iter1) меняет
поведение флагмана → **требует A/B-бенча**, которого в режиме «без запуска кода»
нет. Поэтому loop здесь упирается в реальный блок:

- **Нужен `run_remote.sh`** чтобы (а) подтвердить сборку iter1+iter2 (7 файлов,
  все UNVERIFIED), (б) начать бенчить flag-кандидатов:
  `epibtx-priority-tie-eviction` (топ-рычаг planned-wait на dense/random),
  `greedy_source_weight-split`, `predict_resolve` thread_local scratch,
  `fexec-spin-cv-wait`.
- Non-flagship crash/UB (`causal-re-expansion-exit1`, `causal-tfog-flow-int64`,
  `causal-pibt-recursion-guard`) — имплементировать можно вслепую (за флагом),
  но EV=0 без оценки тех планеров.

Следующий конструктивный шаг — пользователь прогоняет `run_remote.sh` (сборка +
smoke на simple/tunel/dense), затем A/B топ-флаг-кандидатов.
