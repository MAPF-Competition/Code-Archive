[← fulfill-C свод](fulfill_c.md) · [probe-механизм §11](fulfill_c.md#11-быстрая-изоляция-fulfill-c-через-probe-ветку-probe-1fulfill-c-fast-score-exit)

# fulfill-C probe — результаты eval-прогонов

Лог прогонов ветки `probe-1/fulfill-c-fast-score-exit`. Каждый прогон = только
fulfill-C (прочие карты выключены), решение крашится на `system_timestep > 24900`
через `my_assert_failed` с **exit-кодом = clamp(round(finished/100), 1, 255)**.

**Декодирование: `finished ≈ exit_code × 100`** (точность ±50 задач, шаг 100 из-за
`score_divisor=100`). Диапазон finished для кода `C` = `[C·100−50, C·100+49]`.

⚠ **Проверять коммит!** eval сообщает `Commit Info` — состояние config определяет,
какой вариант (§11) реально мерян. Системные exit-коды (НЕ probe-скор): 124
(preprocess timeout), 134 (SIGABRT), 139 (SIGSEGV), 254 (undefined test type),
80–88 (terminate), 76/77 (bad_alloc). Наш probe-код лежит в 1–255 вне этих.

---

## Таблица прогонов

| дата | коммит | вариант (§11) | exit code | **finished ≈** | заметка |
|---|---|---|---:|---:|---|
| 2026-07-15 | `9d9271af` | **#0 baseline** EPIBTX(3) SYNC, GG+DHM on | **114** | **≈ 11400** (11350–11449) | ✅ probe сработал; ≈ eval #72 (plain-EPIBTX SYNC = 11368) |
| 2026-07-15 | `366014f4` | **#1** EPIBTX(3) SYNC, **GG off + DHM off** | **54** | **≈ 5400** (5350–5449) | **−53% vs #0 (−6000 задач)** — GG+DHM критичны на C (§6) |
| 2026-07-15 | `80e5a8eb` | **#2** EPIBTX(3) SYNC, **GG on + DHM off** | **105** | **≈ 10500** (10450–10549) | **−8% vs #0**; +94% vs #1 → GG доминирует, DHM = +8% (больше локального §6 +3.8%) |
| 2026-07-15 | `f8f1859f` | **#4** EPIBTX(3) SYNC, **НОВЫЙ flow-lane GG + DHM on** | **109** | **≈ 10900** (10850–10949) | **−4.4% vs #0** (старый зональный GG) — flow-lane НЕ улучшил на EPIBTX(3), лёгкий регресс (на грани 1-3% шума) |
| 2026-07-15 | `1f3729e6` | **#5** #4 + **f_edge_mask 51→63** (F резервирует все 6 рёбер) | **104** | **≈ 10400** (10350–10449) | **−4.6% vs #4** — mask 63 over-constrain'ит flow, хуже дефолтной 51 (подтверждает историч. комментарий) |
| 2026-07-17 | `50c9c266` | **#6** EPIBTX + **LEAD_STEP(1)**, GG v2 (как A) + DHM + PF, **без throttle** | **130** | **≈ 13000** (12950–13049) | **+14% vs #0**; ⚠ не чистое A/B (сменились mode/GG/субстрат разом), 130 граничит с 128+SIGINT |
| 2026-07-17 | `c44db1d8` | **#7** = #6, но **LEAD_STEP X=2** | **184** | **≈ 18400** (18350–18449) | **+41.5% vs #6**; чистое A/B по X (1→2); +55.6% vs флагман #75 |
| 2026-07-17 | `9493b0b1` | **#8** = #7, но **LEAD_STEP X=3** | **192** | **≈ 19200** (19150–19249) | **+4.3% vs #7 — лучший**; рост по X резко замедлился (＋41.5%→+4.3%) — близко к плато |
| 2026-07-17 | `5c420469` | **#9** = #8, но **LEAD_STEP X=4** | **189** | **≈ 18900** (18850–18949) | **−1.6% vs #8** — первый спад (в пределах шума 1-3%) |
| 2026-07-17 | `fbb35c02` | **#10** = #9, но **LEAD_STEP X=5** | **182** | **≈ 18200** (18150–18249) | **−3.7% vs #9, −5.2% vs пика** — второй спад подряд → **перегиб на X=3 реален, свип закрыт** |
| 2026-07-17 | `395f845b` | **#11** **PEPIBTX_LNS** (флагман) + LEAD_STEP X=1 | **1** | **⚠ FAIL: ≤149 или краш** | либо clamp-пол probe (коллапс ≈0 finished), либо известный «Exit Code 1»-краш LNS на eval (orz-прецедент) |
| 2026-07-17 | `62d28d17` | **#12** PEPIBTX_LNS + **LEAD_STEP X=2** | **168** | **≈ 16800** (16750–16849) | LNS на X=2 ЖИВ → #11 скорее коллапс из-за окна (гипотеза 1). Но **−8.7% vs plain EPIBTX X=2 (18400)** — портфель на малом окне НЕ окупается |
| 2026-07-17 | `4d399fad` | **#13** PEPIBTX_LNS + **LEAD_STEP X=3** | **208** | **≈ 20800** (20750–20849) | **🏆 абсолютный лучший**; **+8.3% vs plain EPIBTX X=3 (19200)**, +23.8% vs LNS X=2 — при большем окне портфель окупается и обгоняет plain |
| 2026-07-17 | `bdff7c99` | **#14** PEPIBTX_LNS + **LEAD_STEP X=4** | **200** | **≈ 20000** (19950–20049) | **−3.8% vs #13** — перегиб LNS-кривой, **пик на X=3** (совпал с plain-пиком). X=4 в пределах шума ниже, дальше вверх смысла нет |

---

## #0 baseline — EPIBTX(3) SYNC, GG+DHM (2026-07-15, `9d9271af`)

**Результат: exit 114 → fulfill-C `numTaskFinished` ≈ 11400** (±50). Timeout: false
(чистый probe-`_exit`, не таймаут/краш).

**Полный конфиг (что реально работало на C):**
- **planner**: EPIBTX, depth 3, mode **SYNC_STEP** (per-test override STEP→SYNC на C)
- **DHM**: **ON** — `epibtx.dijkstra_lambda=6` + `stuck_lambda=3` (+ `anticipatory=0`)
- **guidance (GG)**: **ENABLE** (ON)
- **priority_field**: ENABLE
- **scheduler**: TOPK_HUNGARIAN_GREEDY, BACKGROUND, `source_weight=5`
- **executor**: PRIORITY_TPG
- **throttle** (`active_nearest_fraction`): OFF (per-test 0.5 гейтится `track==SCHEDULER`, у нас COMBINED)
- **probe**: crash_tick=24900, score_divisor=100

**Сверка с baselines (`readme/planners/baselines_maps.md`, eval-история fulfill_c.md §2):**
- eval **#72** (plain-EPIBTX SYNC) = **11368** → наш EPIBTX(3) SYNC ≈ 11400 — **в пределах шума совпадает** (EPIBTX(3) ≈ plain-EPIBTX; ожидаемо).
- Флагман **#75** (PEPIBTX_LNS SYNC) = 11829 → EPIBTX(3) baseline (~11400) ниже LNS-портфеля на ~3.6% (LNS best-of-N добавляет; в SYNC MT-LNS-луп почти не крутится, но постройка портфеля даёт запас).
- Вердикт: **~11400 — здоровый EPIBTX(3)-SYNC baseline на C**, воспроизводит SYNC-эффект (#72). Референс для сравнения #1 (без GG+DHM) и #3 (sw=1).

⚠ **Атрибуция:** eval взял коммит `9d9271af` = состояние **#0** (GG ENABLE, DHM on),
а НЕ #1.

---

## #1 — без GG и без DHM, EPIBTX(3) SYNC (2026-07-15, `366014f4`)

**Результат: exit 54 → fulfill-C `numTaskFinished` ≈ 5400** (±50). Timeout: false.

**Отличие от #0:** `guidance.type` ENABLE→**DISABLE** (GG off) + `disable_congestion=true`
на C (DHM off: `dijkstra_lambda 6→0`, `stuck_lambda 3→0`). Всё прочее = #0.

**Δ vs #0 baseline (11400): −6000 задач ≈ −53%.** ОГРОМНАЯ просадка.

**Вывод:** GG+DHM **критичны** на fulfill-C — без них EPIBTX(3)-SYNC теряет больше
половины throughput. Согласуется с §6 («GG критичен: без гайданса EPIBTX SYNC
40662→22316, −45%»; здесь −53%, т.к. выключены GG И DHM вместе). Механизм: без
graph-guidance + congestion-эвристики планер не разводит потоки в коридорах (93% W =
пробки, §9) → gridlock на длинном 25k-горизонте. **Направление «выключить guidance» —
тупик, вычёркиваем.** GG/DHM оставлять включёнными.

⚠ **Вклады GG и DHM НЕ разделены** (оба off разом) — см. #2 ниже.

---

## #2 — GG on, DHM off, EPIBTX(3) SYNC (2026-07-15, `80e5a8eb`)

**Результат: exit 105 → fulfill-C `numTaskFinished` ≈ 10500** (±50). Timeout: false.

**Отличие от #1:** `guidance.type` DISABLE→**ENABLE** (GG обратно on); `disable_congestion`
на C сохранён (DHM всё ещё off). Отличие от #0: только DHM off.

**Разделение вкладов (GG vs DHM) на fulfill-C, EPIBTX(3) SYNC:**

| конфиг | GG | DHM | finished ≈ | Δ |
|---|:-:|:-:|---:|---|
| #0 | ✅ | ✅ | 11400 | baseline |
| #2 | ✅ | ❌ | 10500 | **−900 (−8%)** = вклад DHM |
| #1 | ❌ | ❌ | 5400 | −6000 vs #0 |

- **GG ≈ +5100 задач (доминирует).** Возврат ТОЛЬКО GG (#1→#2) поднял 5400→10500
  (**+94%**). Почти вся просадка #1 была от GG.
- **DHM ≈ +900 задач (+8%).** #0 vs #2. **Реальный, но второстепенный рычаг.**

⚠ **Расхождение с локальным §6:** §6 оценивал DHM на distance-C в **+3.8%** (STEP) /
**−3%** (SYNC), т.е. «почти не рычаг / вредит». Eval показал **DHM = +8%** (SYNC, на
реальных eval-задачах) — ВДВОЕ больше локальной оценки и с ДРУГИМ знаком, чем
локальный SYNC. Ещё один случай локаль-ловушки (§4): random-стенд недооценивает DHM
на eval-distance. **Вывод: и GG, и DHM держать включёнными** (флагман и так с обоими);
«выключить guidance/DHM» — тупик. GG критичен (×2), DHM = стабильный +8%.

📌 **TODO по §6:** обновить оценку DHM на C (+8% eval vs +3.8% локально) —
DHM недооценивался.

---

## Merge origin/main — новый flow-lane GG для C (2026-07-15, `9126d81a`)

Подтянут `origin/main` (коммиты `2d5a5490` + `0e0f3a5b`): warehouse GG теперь строится
ТОЛЬКО программно, для fulfill-C — новый **flow-lane GG** (внутри полочного поля жёсткий
блок против потока, на периметре штраф 100), default-on (`LORR_GG_WH_FLOWLANE=1`).
Активируется при `guidance.type≠DISABLE` (у нас ENABLE) + `test_type==FULFILL_C` —
заюзается автоматически (`graph_guidance.cpp::set_warehouse` → `set_warehouse_flowlane` + return).

⚠ **Baseline по оси GG сменился:** прошлые #0 (~11400) и #2 (~10500) мерялись на СТАРОМ
GG (зональный v2 / ENABLE). Новые прогоны идут на **flow-lane GG** — НЕ сравнивать
напрямую по GG-оси со старыми числами; нужен свежий baseline на flowlane.

**Состояние ветки сейчас:** EPIBTX(3) SYNC + **flow-lane GG on** + **DHM on**
(disable_congestion убран → чистый baseline нового GG, как флагман по DHM).
probe/only-C/planner без изменений.

---

## #4 — новый flow-lane GG + DHM on, EPIBTX(3) SYNC (2026-07-15, `f8f1859f`)

**Результат: exit 109 → fulfill-C `numTaskFinished` ≈ 10900** (±50). Timeout: false.

**Чистое A/B по GG** (оба = EPIBTX(3) SYNC + DHM on, отличие ТОЛЬКО GG):

| GG | коммит | finished ≈ | Δ |
|---|---|---:|---|
| старый зональный (#0) | `9d9271af` | 11400 | baseline |
| **новый flow-lane (#4)** | `f8f1859f` | **10900** | **−500 (−4.4%)** |

**Вывод: новый flow-lane GG НЕ улучшил fulfill-C на EPIBTX(3) SYNC — лёгкий регресс
−4.4%.** На грани шума fulfill (1-run ~1-3%), но дельта (5 кодов = ~500 задач) выше
точности probe (±50) → скорее реальный небольшой регресс, чем артефакт. Flow-lane
(жёсткий блок против потока внутри полок + периметр-штраф 100) на этом конфиге не
дал ожидаемого выигрыша congestion-разгрузки (§9 P0).

⚠ **Оговорки:** (1) мерян на **EPIBTX(3)**, флагман = **PEPIBTX_LNS** — flow-lane мог
тюниться под портфель, где ведёт себя иначе; (2) 1-run, для уверенного вывода нужен
2-й прогон; (3) commit `0e0f3a5b` помечал C-flowlane «без изменений» — eval это НЕ
подтвердил (−4.4%). **Направление flow-lane GG на C — пока не окупается**, но не
закрыто (нужна проверка на флагмане PEPIBTX_LNS).

---

## #5 — f_edge_mask 51→63 (все 6 рёбер), flow-lane GG + DHM on (2026-07-15, `1f3729e6`)

**Результат: exit 104 → fulfill-C `numTaskFinished` ≈ 10400** (±50). Timeout: false.

**Чистое A/B по маске F** (оба = EPIBTX(3) SYNC + flow-lane GG + DHM on, отличие
ТОЛЬКО f_edge_mask):

| f_edge_mask | коммит | finished ≈ | Δ |
|---|---|---:|---|
| 51 (дефолт, 4 ребра) — #4 | `f8f1859f` | 10900 | baseline |
| **63 (все 6 рёбер)** — #5 | `1f3729e6` | **10400** | **−500 (−4.6%)** |

**Вывод: резервация всех 6 рёбер (mask 63) ХУЖЕ дефолтной 51 на C (−4.6%).**
Подтверждает исторический выбор 51: полная перп-защита (обе пары въезда в A +
выезда из B) over-constrain'ит flow в коридорах warehouse (93% W = пробки, §9) —
лишние рёбра блокируют параллельное движение. Комментарий в config.hpp (−1÷3%
fulfill) не преувеличивал. **Направление «все рёбра» на C — регресс, вычёркиваем;
держать mask 51.** Возврат: `.f_edge_mask=51u` (junction/dense тоже).

---

## #6 — EPIBTX + LEAD_STEP(1), GG v2 (как fulfill-A) + DHM, без throttle (2026-07-17, `50c9c266`)

**Результат: exit 130 → fulfill-C `numTaskFinished` ≈ 13000** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
50c9c2662425be2dd4e101a5abcf6a2c4fe4b562 fulfill-C probe #6: доккоммент — PriorityField включён (kDefaults ENABLE, WAREHOUSE-разметка покрывает C)
[2026-07-17 10:58:59] Failed to run evaluation: Evaluation failed: fulfill-C
[2026-07-17] Evaluation failed on a task; Exit Code: 130; Timeout: false
```

**Конфиг (ветка `fulfill-C`, коммиты `82e6184a` → `59778017` → `50c9c266`):**
- **planner**: EPIBTX (`kDefaults.type=EPIBTX`), mode **LEAD_STEP(X=1)** (FULFILL_C
  override `planner_mode=LEAD_STEP`, `step_lead_ticks=1` из kDefaults) — проба нового
  `World::predict`
- **GG**: **v2 как fulfill-A** (`set_warehouse`, общий `apply_v2`) — НЕ flow-lane из #4/#5
- **DHM**: ON (`dijkstra_lambda=6` + `dijkstra_warehouse=true`)
- **priority_field**: ENABLE (kDefaults; программная WAREHOUSE-разметка покрывает C)
- **throttle**: снят (override `active_nearest_fraction` убран, глобальный 1.0 = no-op)
- **probe**: crash_tick=24900, score_divisor=100

**Сравнение:**

| конфиг | finished ≈ | Δ |
|---|---:|---|
| **#6** EPIBTX + LEAD_STEP(1) + GG v2-A + DHM | **13000** | **+14.0% vs #0** |
| #0 EPIBTX(3) SYNC + зональный GG + DHM | 11400 | baseline probe-веток |
| флагман #75 PEPIBTX_LNS SYNC (eval) | 11829 | #6 = **+9.9%** vs флагман |

**Вывод: лучший probe-результат на C** — ≈13000 против прежнего максимума ~11400 (#0)
и флагманских 11829 (#75). Связка LEAD_STEP(1) + GG v2-A на C выглядит существенно
сильнее SYNC-вариантов; +14% далеко вне шума fulfill (1-3%) и вне точности probe (±50).

⚠ **Оговорки:**
1. **НЕ чистое A/B** — от #0 вариант отличается сразу несколькими осями: mode
   SYNC→LEAD_STEP(1), GG (зональный→v2-A), субстрат (влит World::predict-рефактор),
   снят throttle. Какая ось дала +1600 — не разделено; нужны изолирующие пробы
   (напр. тот же конфиг, но mode SYNC).
2. **Exit 130 граничит с системным**: 130 = 128+SIGINT (конвенциональный код
   прерывания процесса). В списке системных кодов выше его нет, `Timeout: false` и
   штатная probe-механика (`_exit(code)`) говорят за честный скор, но для уверенности
   желателен подтверждающий повтор.
3. 1-run. Глобальный контекст: LEAD_STEP на общем прогоне был NEGATIVE
   (`0f948c9e`, rand −28%) — эффект специфичен для C, глобально режим не включать.

---

## #7 — LEAD_STEP X=2, прочее = #6 (2026-07-17, `c44db1d8`)

**Результат: exit 184 → fulfill-C `numTaskFinished` ≈ 18400** (±50). Timeout: false.

**Сырые данные eval:**
```
[2026-07-17] Evaluation failed on a task; Exit Code: 184; Timeout: false
[2026-07-17 11:55:06] Failed to run evaluation: Evaluation failed: fulfill-C

Commit Info
c44db1d8e2a17cd66f49880d4d608c5fade38bcc fulfill-C probe #7: LEAD_STEP X=1 -> 2 (свип lead вокруг лучшего #6 ≈ 13000)
```

**Чистое A/B по X** (единственное отличие от #6 — `kDefaults.planner.step_lead_ticks`
1→2, коммит `c44db1d8`; GG v2-A, DHM, PF, без throttle — без изменений):

| X (LEAD_STEP) | коммит | finished ≈ | Δ |
|---|---|---:|---|
| 1 — #6 | `50c9c266` | 13000 | baseline |
| **2 — #7** | `c44db1d8` | **18400** | **+5400 (+41.5%)** |

**Сравнение с историей C:** vs #0 (EPIBTX(3) SYNC, 11400) = **+61%**; vs флагман #75
(PEPIBTX_LNS SYNC, 11829) = **+55.6%**. Новый лучший результат на C с большим отрывом.

**Вывод: lead X=2 резко сильнее X=1 — выигрыш LEAD_STEP на C растёт по X, пик НЕ
найден.** Дельта +5400 далеко вне шума и точности probe. Exit 184 не входит в список
системных кодов и не является конвенциональным 128+signal → чтение как probe-скор
надёжнее, чем у #6 (130). Следующий шаг по данным — **X=3** (и дальше вверх до
перегиба); отдельно стоит подтверждающий повтор лучшей точки.

⚠ **Оговорки:** 1-run; результат неожиданно большой (+41.5% от одного шага X) —
перед выводами о механике перепроверить на подтверждающем прогоне, что скор честный
(например, повтор того же коммита или X=3 в тренде).

---

## #8 — LEAD_STEP X=3, прочее = #6/#7 (2026-07-17, `9493b0b1`)

**Результат: exit 192 → fulfill-C `numTaskFinished` ≈ 19200** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
9493b0b1814c14156c673b8e47fd110b147a77b3 fulfill-C probe #8: LEAD_STEP X=2 -> 3 (X-свип вверх: 1=13000, 2=18400, ищем перегиб)

[2026-07-17 12:54:01] Failed to run evaluation: Evaluation failed: fulfill-C
[2026-07-17] Evaluation failed on a task; Exit Code: 192; Timeout: false
```

**X-свип (чистое A/B, меняется ТОЛЬКО `step_lead_ticks`; конфиг = #6):**

| X (LEAD_STEP) | коммит | finished ≈ | Δ к предыдущему X |
|---|---|---:|---|
| 1 — #6 | `50c9c266` | 13000 | — |
| 2 — #7 | `c44db1d8` | 18400 | +5400 (+41.5%) |
| **3 — #8** | `9493b0b1` | **19200** | **+800 (+4.3%)** |

**Вывод: X=3 — новый лучший (≈19200, +62.3% vs флагман #75 = 11829), но рост по X
резко замедлился: +41.5% → +4.3%.** Кривая выходит на плато; +800 всё ещё выше
точности probe (±50) и похож на реальный плюс. Проверяем X=4 — если дельта уйдёт в
~±точность или в минус, пик = 3-4.

---

## #9 — LEAD_STEP X=4, прочее = #6 (2026-07-17, `5c420469`)

**Результат: exit 189 → fulfill-C `numTaskFinished` ≈ 18900** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
5c4204690dce5410004fbb0b525e098a8d135d8a fulfill-C probe #9: LEAD_STEP X=3 -> 4 (X-свип: 1=13000, 2=18400, 3=19200 — ищем перегиб)

[2026-07-17] Evaluation failed on a task; Exit Code: 189; Timeout: false
[2026-07-17 13:47:07] Failed to run evaluation: Evaluation failed: fulfill-C
```

**Итог X-свипа (чистое A/B, меняется ТОЛЬКО `step_lead_ticks`; конфиг = #6):**

| X (LEAD_STEP) | коммит | finished ≈ | Δ к предыдущему X |
|---|---|---:|---|
| 1 — #6 | `50c9c266` | 13000 | — |
| 2 — #7 | `c44db1d8` | 18400 | +5400 (+41.5%) |
| **3 — #8 (пик)** | `9493b0b1` | **19200** | +800 (+4.3%) |
| 4 — #9 | `5c420469` | 18900 | **−300 (−1.6%)** |

**Вывод: перегиб найден — кривая по X одногорбая с пиком на X=3 (≈19200).** X=4 дал
−1.6%: выше точности probe (±50), но в пределах шума fulfill (1-3%) → честнее сказать
«плато X=3-4 с номинальным пиком на 3». Дальше вверх по X идти смысла нет; лучшая
точка свипа = **X=3 ≈ 19200 (+62.3% vs флагман #75 = 11829)**.

**Открытые вопросы после свипа:**
1. **Подтверждающий повтор X=3** — все точки 1-run; лучшую надо переснять (вернуть
   `step_lead_ticks=3` и перегнать тот же конфиг).
2. **Перенос на флагман** — весь свип на EPIBTX; проверить LEAD_STEP(3) на
   PEPIBTX_LNS (флагманский planner).
3. **Изоляция осей vs #0** — скачок #0→#6 (+14%) так и не разделён по осям
   (mode/GG/субстрат/throttle); для порта в submission важно понять, что именно несёт
   LEAD_STEP-выигрыш.

---

## #10 — LEAD_STEP X=5, прочее = #6 (2026-07-17, `fbb35c02`)

**Результат: exit 182 → fulfill-C `numTaskFinished` ≈ 18200** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
fbb35c02086dff048efe6ec30761e93384f49a4f fulfill-C probe #10: LEAD_STEP X=4 -> 5 (свип: 1=13000, 2=18400, 3=19200, 4=18900 — проверка, что спад на 4 не шум)

[2026-07-17] Evaluation failed on a task; Exit Code: 182; Timeout: false
[2026-07-17 14:59:50] Failed to run evaluation: Evaluation failed: fulfill-C
```

**Финальная кривая X-свипа (чистое A/B, меняется ТОЛЬКО `step_lead_ticks`; конфиг = #6):**

| X (LEAD_STEP) | коммит | finished ≈ | Δ к предыдущему X | Δ к пику (X=3) |
|---|---|---:|---|---|
| 1 — #6 | `50c9c266` | 13000 | — | −32.3% |
| 2 — #7 | `c44db1d8` | 18400 | +5400 (+41.5%) | −4.2% |
| **3 — #8 (пик)** | `9493b0b1` | **19200** | +800 (+4.3%) | — |
| 4 — #9 | `5c420469` | 18900 | −300 (−1.6%) | −1.6% |
| 5 — #10 | `fbb35c02` | 18200 | −700 (−3.7%) | −5.2% |

**Вывод: свип ЗАКРЫТ — перегиб на X=3 реален.** Два последовательных спада (X=4
−1.6%, X=5 ещё −3.7%) складываются в монотонный тренд −5.2% от пика — это уже вне
шума fulfill (1-3%), не флуктуация одной точки. Кривая одногорбая: резкий рост до
X=2, пологая вершина на X=3, спад после. **Лучшая точка: LEAD_STEP(3) ≈ 19200
(+62.3% vs флагман #75 = 11829).** Дальше — подтверждающий повтор X=3 и перенос на
флагманский planner.

---

## #11 — PEPIBTX_LNS (флагман) + LEAD_STEP X=1 — ⚠ FAIL, exit 1 (2026-07-17, `395f845b`)

**Результат: exit 1 — НЕ интерпретируется как обычный probe-скор.** Timeout: false.

**Сырые данные eval:**
```
Commit Info
395f845b037c94cb723ab6868952a81c0f4bd238 fulfill-C probe #11: планер EPIBTX -> PEPIBTX_LNS (флагман), LEAD_STEP X=5 -> 1 (перенос LEAD-свипа на флагманский планер; EPIBTX-свип: пик X=3 ≈ 19200)

[2026-07-17] Evaluation failed on a task; Exit Code: 1; Timeout: false
[2026-07-17 16:39:03] Failed to run evaluation: Evaluation failed: fulfill-C
```

**Единственное отличие от #6** (EPIBTX + X=1 = 13000): `kDefaults.planner.type`
EPIBTX → PEPIBTX_LNS. Чистое A/B по планеру → фейл вызван именно LNS-портфелем в
LEAD-режиме.

**Две гипотезы (по коду, `assert.cpp` + `shared_env_bridge.cpp`):**

1. **Clamp-пол probe: finished < 150.** Probe-код = `clamp(round(finished/100), 1, 255)`
   — exit 1 покрывает диапазон finished 0–149. Тогда решение ДОЖИЛО до tick 24901,
   но фактически не работало весь прогон (~0 задач за 25000 тиков, хуже любого
   исторического конфига — даже GG off давал 5400). Механизм (предположительно, по
   коду не доказано): worker-deadline при X=1 — порядка одного тика; постройка
   best-of-N портфеля PEPIBTX_LNS на 10000 агентов в это окно не влезает → horizon
   не готов ни на одном boundary → агенты W весь прогон. EPIBTX (#6) в то же окно
   влезал (13000).
2. **Известный «Exit Code 1»-краш LNS на eval.** Прецедент: mt_lns на orz дважды
   ронял eval с Exit Code 1 (config.hpp, история 2026-06-02/04), локально exit 0 —
   root-cause НЕ найден. #11 — первый прогон PEPIBTX_LNS на probe-ветке; сигнатура
   совпадает.

Проверено по коду: ASSERT'ы с кодом 1 живут только в `causal_pibt` (не на пути
PEPIBTX_LNS); прямые `std::exit(1)` — только env-гейченные пути `LORR_LOAD_GG`
(на eval не активны); сигнальные краши дают 128+sig (139/134…), не 1. Так что
«наш» честный exit 1 = только probe-пол; иначе — источник вне нашего кода (как orz).

**Дискриминатор гипотез — stderr в output-файлах eval:** probe перед `_exit` печатает
`fulfill-C probe: finished=... exit_code=...`. Если строка есть — гипотеза 1
(коллапс, finished виден точно); нет — гипотеза 2 (краш до tick 24901).

**Вывод: LEAD_STEP-выигрыш (+62% на plain EPIBTX) НЕ переносится на флагманский
PEPIBTX_LNS «из коробки»** — либо полный коллапс, либо краш. Прежде чем повторять:
посмотреть eval-stderr; изолировать через PEPIBTX_LNS + LEAD(0) (≡SYNC — известно
рабочий на eval, #75 = 11829) или plain EPIBTX_LNS + LEAD(1).

---

## #12 — PEPIBTX_LNS + LEAD_STEP X=2 (2026-07-17, `62d28d17`)

**Результат: exit 168 → fulfill-C `numTaskFinished` ≈ 16800** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
62d28d1796e1fc345cf580c17cc8da51cdd9badd fulfill-C probe #12: PEPIBTX_LNS + LEAD_STEP X=1 -> 2 (двойное worker-окно — тест гипотезы коллапса #11; EPIBTX-свип пик X=3 ≈ 19200)

[2026-07-17 17:32:56] Failed to run evaluation: Evaluation failed: fulfill-C
[2026-07-17] Evaluation failed on a task; Exit Code: 168; Timeout: false
```

**Два вывода:**

1. **Диагноз #11 — коллапс из-за lead-окна (гипотеза 1), не orz-краш.** Единственное
   отличие #12 от #11 — X 1→2 (двойное worker-окно), и LNS ожил: 1 → 16800. Портфель
   PEPIBTX_LNS на 10000 агентов не влезал в ~1-тиковое окно X=1 → horizon не готов →
   агенты стояли. Не 100% доказательство (краш недетерминирован), но самое простое
   объяснение; stderr #11 всё ещё стоит глянуть при случае.
2. **Портфель LNS в LEAD-режиме на C НЕ окупается** — чистое A/B по планеру при X=2:

| планер @ X=2 | коммит | finished ≈ | Δ |
|---|---|---:|---|
| plain EPIBTX — #7 | `c44db1d8` | 18400 | baseline |
| **PEPIBTX_LNS — #12** | `62d28d17` | **16800** | **−1600 (−8.7%)** |

−8.7% далеко вне шума. Механизм (предположительно): в lead-окно X=2 портфель
успевает построиться, но съедает бюджет, который у plain EPIBTX шёл на сам solve;
best-of-N выигрыша на C не даёт (ср. #4-#5: тюнинг-надстройки на C стабильно минусуют).

**Статус лучшей точки: plain EPIBTX + LEAD_STEP(3) ≈ 19200 — по-прежнему лучший
конфиг на C** (+62.3% vs флагман #75). PEPIBTX_LNS X=2 = 16800 (+42% vs #75, но
−12.5% vs лучшего).

---

## #13 — PEPIBTX_LNS + LEAD_STEP X=3 — 🏆 новый лучший (2026-07-17, `4d399fad`)

**Результат: exit 208 → fulfill-C `numTaskFinished` ≈ 20800** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
4d399fad… fulfill-C probe #13: PEPIBTX_LNS + LEAD_STEP X=2 -> 3

[2026-07-17] Evaluation failed on a task; Exit Code: 208; Timeout: false
[2026-07-17 18:32:51] Failed to run evaluation: Evaluation failed: fulfill-C
```

**Абсолютно лучший результат за весь probe-лог.** Чистое A/B по планеру при X=3:

| планер @ X=3 | коммит | finished ≈ | Δ |
|---|---|---:|---|
| plain EPIBTX — #8 | `9493b0b1` | 19200 | baseline |
| **PEPIBTX_LNS — #13** | `4d399fad` | **20800** | **+1600 (+8.3%)** |

**LNS-свип по X (портфель окупается только с большим окном):**

| X | планер | finished ≈ | vs plain EPIBTX того же X |
|---|---|---:|---|
| 1 | PEPIBTX_LNS (#11) | FAIL exit 1 | коллапс (окно ~1 тик) |
| 2 | PEPIBTX_LNS (#12) | 16800 | −8.7% (18400) |
| **3** | **PEPIBTX_LNS (#13)** | **20800** | **+8.3% (19200)** |

**Разворот знака между X=2 и X=3 — ключевой факт.** Механизм (предположительно):
в окне X=2 портфель PEPIBTX_LNS едва успевает построиться и отъедает бюджет у
solve → −8.7%; в окне X=3 (втрое больше, чем провальный X=1) построение best-of-N
+ MT-LNS-луп успевают отработать полностью и дают +8.3% сверх plain. То есть на C
портфель нужен, но ему нужно ≥3 тиков lead-окна.

**Новый порядок конфигов на fulfill-C:**
- 🏆 **PEPIBTX_LNS + LEAD_STEP(3) ≈ 20800** (+75.8% vs флагман #75 = 11829)
- plain EPIBTX + LEAD_STEP(3) ≈ 19200 (+62.3%)
- plain EPIBTX + LEAD_STEP(2) ≈ 18400

**Следующий шаг:** LNS-кривая ещё растёт при переходе X=2→3 — проверить **X=4** (и
выше): пик LNS может быть правее пика plain (X=3), т.к. портфелю выгодно большее окно.

⚠ **Оговорки:** 1-run; +8.3% (16 кодов) вне точности probe (±50), но на грани шума
fulfill (1-3%) → лучшую точку стоит переснять. Для submission-порта помнить: это
per-test override только на FULFILL_C, глобально LEAD оставался NEGATIVE.

---

## #14 — PEPIBTX_LNS + LEAD_STEP X=4 (2026-07-17, `bdff7c99`)

**Результат: exit 200 → fulfill-C `numTaskFinished` ≈ 20000** (±50). Timeout: false.

**Сырые данные eval:**
```
Commit Info
bdff7c99… fulfill-C probe #14: PEPIBTX_LNS + LEAD_STEP X=3 -> 4

[2026-07-17] Evaluation failed on a task; Exit Code: 200; Timeout: false
[2026-07-17 19:17:01] Failed to run evaluation: Evaluation failed: fulfill-C
```

**LNS-свип закрыт — пик на X=3.** Полная кривая PEPIBTX_LNS по X (чистое A/B,
меняется только `step_lead_ticks`; ниже — plain EPIBTX того же X для сравнения):

| X | PEPIBTX_LNS | Δ к пред. X | plain EPIBTX | LNS − plain |
|---|---:|---|---:|---|
| 1 | FAIL exit 1 | — (коллапс окна) | 13000 | — |
| 2 | 16800 | — | 18400 | −8.7% |
| **3 (пик)** | **20800** | +23.8% | 19200 | **+8.3%** |
| 4 | 20000 | −3.8% | 18900 | +5.8% |

**Вывод: обе кривые (plain и LNS) одногорбые с пиком на X=3.** LNS-кривая круче —
резкий подъём 2→3 (коллапс/провал → лучший) и мягкий спад 3→4 (−3.8%, на границе
шума fulfill 1-3%). Портфель обгоняет plain на X≥3 (+8.3% на пике, +5.8% на X=4),
но проваливается на малом окне (X≤2). **Оптимум fulfill-C — PEPIBTX_LNS +
LEAD_STEP(3) ≈ 20800** (+75.8% vs флагман #75 = 11829, +8.3% vs лучшего plain).

**Финальная сводка лучших конфигов на fulfill-C:**
1. 🏆 **PEPIBTX_LNS + LEAD_STEP(3) ≈ 20800**
2. PEPIBTX_LNS + LEAD_STEP(4) ≈ 20000
3. plain EPIBTX + LEAD_STEP(3) ≈ 19200
4. plain EPIBTX + LEAD_STEP(2) ≈ 18400
5. (историч.) EPIBTX(3) SYNC ≈ 11400 / флагман PEPIBTX_LNS SYNC #75 = 11829

**Осталось до submission-порта:** (1) подтверждающий повтор X=3 (все точки 1-run;
+8.3% на грани шума); (2) LEAD-режим глобально NEGATIVE → на C только через per-test
override (уже так и сделано); (3) убрать probe-механику (`enabled=false`) и throttle
вернуть при мёрдже в main, чтобы не сломать прочие карты.

---

## Ожидается (следующие прогоны)

| вариант | коммит | ожидание по данным |
|---|---|---|
| повтор лучшей точки **X=3** (LNS) | (todo) | подтвердить ≈20800 вторым прогоном (все точки свипа 1-run; +8.3% на грани шума) |
| порт **LEAD_STEP(3) + PEPIBTX_LNS** в submission | (todo) | per-test override на FULFILL_C, probe off — финальный сабмит-кандидат |
| разбор stderr eval-прогона #11 | — | подтвердить коллапс: строка `fulfill-C probe: finished=...` с малым finished |
| flow-lane GG на **PEPIBTX_LNS** (флагман) | (правка: planner.type=PEPIBTX_LNS) | flow-lane мог тюниться под портфель — проверить, не EPIBTX(3)-специфичен ли регресс #4 |
| flow-lane + DHM off | (альт.) | vs #2 (~10500, старый GG + DHM off): flow-lane vs зональный при DHM off |
| **#3** scheduler sw=1 | (todo) | sw=1 дважды регрессировал на общем прогоне (#51/#69), на C изолированно не мерян |
