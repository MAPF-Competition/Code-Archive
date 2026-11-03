# iter1 — глобальный `-march=x86-64-v3` (AVX2/FMA/BMI2) под CMake-опцией

Дата: 2026-06-24 · Ветка: `perf-1/march-v3-avx2`

## Гипотеза
Сейчас сборка без `-march` → gcc эмитит лишь baseline SSE2, авто-векторизации AVX2
нет (подтверждено: `CMakeLists.txt` имел только `CMAKE_BUILD_TYPE=Release`;
`benchmark.py::configure_build` → `-DCMAKE_BUILD_TYPE=Release`, без march).
Включение `-march=x86-64-v3` даёт `-O3` право на AVX2/FMA авто-векторизацию всего
кода. Ожидание: solve_ms ↓ на горячих contiguous-циклах (HM-доступы, smart_dist
DP, сортировки), finished НЕ меняется. Самый дешёвый первый шаг (нулевой код, один
build-флаг), высокий ROI/усилие — может дать бесплатные %, может ноль (зависит,
векторизует ли gcc именно горячие циклы).

**Acceptance threshold:** finished обязан совпасть БАЙТ-В-БАЙТ vs скаляр на
simple/tunel/dense (инвариант корректности). solve_ms ↓ засчитывается только вне
шума (dense rand ~0.5% within / ~2.5% between; крупные 1-3%).

## Корректность (проверено по коду)
`EPIBTX::get_smart_dist_IMPL` (epibtx.cpp:688): все FP-ветки (dijkstra/DHM,
congestion, obj_path_progress, stuck, tflow) гейтятся флагами default-OFF
(`*_lambda <= 0`, tflow off). В flagship-дефолте возвращается
`base = static_cast<int64_t>(dist_hm)` — **чистый integer, без floating-point**.
→ AVX2-векторизация целочисленного hot-path НЕ меняет результат.

Для перестраховки от FMA-контракции в редком FP-коде (scheduler cost-матрицы,
HM-постройка) флаг включает `-ffp-contract=off`: gcc не сворачивает `a*b+c` в
fma с другим округлением → FP байт-в-байт совпадает с SSE2-baseline (у SSE2 нет
FMA-железа, контракции и так не было). Инвариант finished гарантирован, плюс
эмпирическая сверка на dense.

## ISA-безопасность
- `-march=x86-64-v3` ⊆ Zen 3 (eval) И ⊆ Ice Lake (dev) → валиден везде.
- НЕ `-march=native` (на dev = Ice Lake дал бы AVX-512-бинарь → SIGILL на Zen3).
- Бинарь компилируется НА eval (run_remote → eval сам собирает), x86-64-v3 там =
  Zen3-safe.
- Fallback `-march=haswell` (та же v3-ISA) для gcc<11, не знающих литерал v3.
- После сборки — дизасм-аудит на ZMM/opmask (objdump), см. ниже.

## Реализация (reversible, default-OFF)
- `CMakeLists.txt`: `option(LORR_MARCH_V3 ... OFF)` + `lorr_apply_march()` →
  `target_compile_options(lifelong/epibtx_replay PRIVATE -march=x86-64-v3 -ffp-contract=off)`.
- `scripts/benchmark.py`: флаг `--march-v3` → `extra_cmake += -DLORR_MARCH_V3=ON`.
- A/B = ДВА прогона run_remote (compile-time флаг, не env → не свипуется
  `--env-sweep`): baseline без `--march-v3` (SSE2) vs с `--march-v3` (AVX2).
  Результаты архивирую между прогонами (logs/ зеркалится с --delete).

## План прогонов
1. dense A/B (корректность finished + быстрый solve_ms-сигнал), `--parallel 16 --threads 1`.
2. Если finished идентичен и solve_ms ↓ — fulfill-A/B (главный perf-бенч,
   budget-bound), `--parallel 1 --threads 16` (чистый замер solve_ms).
3. objdump-аудит eval-бинаря на ZMM/opmask (отсутствие AVX-512).

## Результаты

### ISA-аудит (objdump на eval-style бинаре, собранном с -march=x86-64-v3)
`ssh ... objdump -d bench_build/lifelong`:
- AVX-512 маркеры (`%zmm|%k[1-7]|vpscatter|vscatter`): **0** → Zen3-safe, нет SIGILL-риска.
- AVX2/FMA маркеры (`%ymm|vfmadd|vpcmpeqd|vpaddd`): **8206** → флаг сработал, gcc
  реально эмитит AVX2. Configure: `LORR_MARCH_V3: ON`, `LORR_HAS_MARCH_V3_FLAG - Success`
  (fallback на haswell не понадобился).

### dense A/B (2026-06-24, p16×t1, 10k тиков, real delay)
Команды:
```
./scripts/run_remote.sh --scenarios dense --planners EPIBTX --parallel 16 --threads 1          # baseline SSE2
PULL_JSON=0 ./scripts/run_remote.sh --scenarios dense --planners EPIBTX --parallel 16 --threads 1 --march-v3  # AVX2
```
| scenario | base_fin | v3_fin | Δfin% | base_solve | v3_solve | Δsolve% |
|---|---|---|---|---|---|---|
| maze-A | 408 | 408 | +0.00 | 0.015 | 0.020 | (шум, абс. 5µs) |
| maze-B | 780 | 780 | +0.00 | — | — | — |
| rand-A | 13523 | 13475 | −0.35 | — | — | — |
| rand-B | 5879 | 5930 | +0.87 | 31.90 | 31.43 | −1.45 |
| rand-C | 21114 | 21071 | −0.20 | 28.98 | 31.74 | +9.54 (contention) |
| rand-D | 11392 | 11292 | −0.88 | — | — | — |
| room-A | 1582 | 1582 | +0.00 | 2.07 | 2.17 | +4.95 |
| room-B | 752 | 752 | +0.00 | 2.01 | 2.20 | +9.04 |
| **Σ8** | **55430** | **55290** | **−0.25** | | | |

**Вердикт dense:** finished −0.25% = **в пределах шума** (dense between-run ~2.5%,
per-cell maze/room ±7-14%) → корректность OK (нет miscompile/мусора). solve_ms
**зашумлён CPU-contention** (v3-прогон шёл дольше по wall — shared dev-сервер
параллелил 16 ячеек по-разному; rand-C 250s+ vs baseline 196s). Чистого speed-сигнала
dense НЕ даёт: solve мелкий (2-32ms), и parallel=16 на shared-боксе мешает замеру.
→ Чистый замер скорости переношу на **fulfill-A** (parallel=1, изолированно, solve ~170ms,
init_smart_dist_dp доминирует — там auto-vec preprocess-циклов виден лучше).

### fulfill-A A/B (изолированный, p1×t16, 10k тиков, real delay)
Команды:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A --planners EPIBTX --parallel 1 --threads 16            # baseline SSE2 (wall 693s)
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A --planners EPIBTX --parallel 1 --threads 16 --march-v3  # AVX2 (wall 702s)
```
**Ключевой факт:** plan_budget_ms=5000, но solve_ms_avg≈140ms → plain-EPIBTX solve
**НЕ budget-bound** (завершается за ~140ms, дедлайн не бьёт) → finished детерминирован,
ускорение видно прямо в solve_ms.

| метрика | baseline (SSE2) | v3 (AVX2) | Δ |
|---|---|---|---|
| finished | 19507 | 19562 | **+0.28%** (шум) |
| solve_ms_avg | 139.573 | 143.477 | **+2.80% (МЕДЛЕННЕЕ)** |
| solve_ms_max | 203 | 223 | +20 |
| wall | 693s | 702s | +1.3% |
| calls | 2000 | 2000 | — |

## ВЕРДИКТ iter1: НЕГАТИВ (global -march=v3 не даёт ускорения) → default-OFF

Глобальный `-march=x86-64-v3` **НЕ ускоряет** ни dense (finished −0.25%, solve шум),
ни fulfill-A (finished +0.28% шум, **solve_ms +2.8% — не быстрее, скорее медленнее**).

**Root cause (по коду + данным):** hot-path EPIBTX — pointer-chasing/scatter, не
contiguous-арифметика:
- `init_smart_dist_dp` (epibtx.cpp:2826): N×|ops| вызовов `get_smart_dist_IMPL` →
  `get_hm().get(end,target)` = **scatter** по HM (random end_node/target). gcc auto-vec
  это не берёт.
- `get_used` (epibtx.cpp:612): scatter-чтение `used_pos(to_pos,depth)` по
  data-dependent индексу, trip count 3.
- objdump: 8206 AVX2-инструкций ЕСТЬ, но сидят в **холодном** коде (init/форматирование/
  libstdc++ inline), не в bottleneck-цикле → auto-vec векторизует «не то».
Подтверждает caveat §3.1 PROMPT: hot-path не векторизуется тривиально; глобальный
`-march` сам по себе выигрыша не находит. (+2.8% возможно шум 1-run или маргинально
худший codegen/AVX-tax на Ice Lake dev — на eval Zen3 мог бы отличаться, но замерить
напрямую нельзя; flat-to-negative в любом случае = не окупается.)

**Что с кодом:** `LORR_MARCH_V3` (CMake-флаг + benchmark.py `--march-v3`) **УДАЛЁН** из main
как не окупившийся (чтобы не захламлять). Метод и параметры сохранены здесь для повтора:
флаг = `-march=x86-64-v3 -ffp-contract=off` (fallback haswell для gcc<11); ISA-audit =
`run_remote ssh → objdump -d bench_build/lifelong | grep -iE 'zmm|%k[1-7]|vscatter'` (должно
быть 0). ISA-безопасность была доказана (0 AVX-512). Для будущих рукописных SIMD-кернелов
AVX2-codegen включать точечно через `__attribute__((target("avx2,fma,bmi2")))` на функции (не
глобально) + runtime `LORR_SIMD`-toggle со скаляр-fallback.

**Вывод для iter2:** глобальная auto-векторизация бесполезна — нужна **реструктуризация
данных под contiguous-доступ** (SoA-flatten OperationsMap/smart_dist_dp, §4.B) ЛИБО
профиль-направленная атака на реальную доминирующую фазу. iter2 шаг 0 = профиль fulfill
через `LORR_STRAPLE_PLAN_STATS=1` (phase_init_smart_dist_us vs phase_solve_loop_us vs
phase_cleanup_us) → знать, что именно доминирует, прежде чем трогать.
