# PEPIBTX quality iter1 — результаты (2026-07-02)

Стенд: fulfill-A/B, 10k тиков, p4×t16, GG ENABLE, delay real, budget 5000ms,
TOPK(BACKGROUND), один бинарь (пакет в коде, отличия только env). Прогоны:
(a) baseline PEPIBTX_LNS (флаги off), (b) пакет SELECTOR+FOLLOWUP+WAIT_RETRY on
(+ в том же прогоне свежий EPIBTX_LNS-реф — env-флаги на него не действуют).
Сырьё: `bench_results/2026-07-02_pepibtx_quality/{a_baseline,b_package}.csv`.

## finished

| scen | PEPIBTX_LNS base (a) | PEPIBTX_LNS пакет (b) | Δ | EPIBTX_LNS реф (b) |
|---|--:|--:|--:|--:|
| fulfill-A | 22538 | 22651 | **+0.50%** | 23351 |
| fulfill-B | 35489 | 35418 | **−0.20%** | 35676 |

Пакет THROUGHPUT-НЕЙТРАЛЕН (шум fulfill 1-run ~1-3%). PEPIBTX_LNS по-прежнему
ниже EPIBTX_LNS на A (−3.0%), паритет на B.

## MT-профиль (главная находка)

| метрика | base A | пакет A | base B | пакет B |
|---|--:|--:|--:|--:|
| mt_iterations_avg | 622881 | 231975 | 1289926 | 739536 |
| mt_commit_noop_share | 0.975 | 0.943 | 0.994 | 0.993 |
| construct/lns ms | 33.8/234.3 | 27.7/221.0 | 13.5/158.4 | 9.0/153.3 |
| mt_rounds_avg | 3.97 | 3.97 | 3.99 | 3.99 |

**Инсайт (вердикт селектора): пустышки НЕ от плохого выбора агента.** Селектор
срезал итерации ×2.7 (кандидат-лист+пересборки дороже random-пика), но noop_share
почти не сдвинулся (0.975→0.943): агент «не на лучшем op» в большинстве случаев
НЕ может улучшиться — его лучший op прочно занят (потому он и не на нём); цепочка
переоткрывает тот же компромисс → no-op. Улучшение возможно только когда РЯДОМ
что-то освободилось. При 622k итераций/boundary (≈60 попыток на агента) LNS-фаза
УЖЕ насыщена по покрытию — лимитирует не число итераций, а:
1) **качество construction-базы** (EPIBTX_LNS с серийной постройкой стабильно выше);
2) **acceptance/objective** (todo/12): consider принимает только Σ-progress —
   плато-walk почти не открывает новых конфигураций;
3) сила оператора (одиночный re-place слаб; cluster-destroy?).

wait-retry construction: экономия скромная (construct и так 9-34ms, lns_share
0.87-0.92) — не рычаг на fulfill.

## Дальше (iter2)
- **(c) ST-construct** (`LORR_PEPIBTX_ST_CONSTRUCT=1` + селектор off):
  серийный `solve_multipass()` master + MT-LNS — главный кандидат (историческая
  «phase2» давала +1.6% vs EPIBTX_LNS). Прогон в очереди.
- Если (c) плюсует — ablation селектора поверх (c).
- Отдельно: MT-cluster-destroy (несколько claim'ов + совместная перестройка) и
  anneal-acceptance в MT — только после вердикта (c).
- Флаги SELECTOR/FOLLOWUP/WAIT_RETRY остаются в коде default-off
  (нейтральны, диагностическая ценность метрик сохранена).

## iter2 — run (c): ST-construct (2026-07-02) ✅ ПЕРВЫЙ ПЛЮС

`LORR_PEPIBTX_ST_CONSTRUCT=1` (серийный `EPIBTX::solve_multipass()` master + MT-LNS
воркеры), fulfill 10k p4×t16, run 1:

| scen | ST=1 | vs base (a) | vs EPIBTX_LNS-реф (b) |
|---|--:|--:|--:|
| fulfill-A | **24207** | **+7.41%** | **+3.67%** |
| fulfill-B | 35311 | −0.50% | −1.02% |

**PEPIBTX_LNS впервые ОБОГНАЛ EPIBTX_LNS на fulfill-A.** Профиль: rounds=0 (маркер ST),
construct 130/53ms (дороже MT-шных 34/14ms — качество за время), LNS-фаза 184/146ms;
noop_share 0.998/1.000 — поверх качественной серийной базы одиночный re-place почти
ничего не находит (согласуется с инсайтом iter1: сила PEPIBTX_LNS относительно
EPIBTX_LNS — в том, что LNS-бюджет не делит один поток, а не в MT-постройке).
Подтверждающий run 2 (within-run ST=0,1) запущен. Если подтвердится: ablation
(+селектор поверх ST), затем dense/rand-регрессия (там MT-постройка была сильна —
проверить, что ST не роняет open-карты), потом решение о дефолте PEPIBTX_LNS.

## iter2 — финал (2026-07-02): ST-construct ПОДТВЕРЖДЁН, dense чист

Run 2 (within-run ST=0,1): fulfill-A +8.96%, 2-run mean **+8.17%** (22259→24078,
разброс ST=1 1.07%); fulfill-B −0.45% (шум, разброс 0.05%). **PEPIBTX_LNS(ST)
24078 > EPIBTX_LNS 23351 (+3.1%) — стабильно.**

Dense-регрессия (50 сценариев ×2, 10k, p64×t1, within-run):

| group | ST=0 | ST=1 | Δ |
|---|--:|--:|--:|
| simple | 1196 | 1193 | −0.25% |
| tunnel | 5530 | 5466 | −1.16% |
| maze | 13599 | 13764 | +1.21% |
| room | 18955 | 19410 | +2.40% |
| rand | 63978 | 63613 | −0.57% |
| **TOTAL** | **103258** | **103446** | **+0.18%** |

Все группы в пределах своего шума (dense Σ-порог ~2.5%) → **регрессии нет**.

**Вердикт кампании iter1-2: LORR_PEPIBTX_ST_CONSTRUCT=1 — реальный выигрыш
(fulfill-A +8.2% vs base, +3.1% vs EPIBTX_LNS; B и dense нейтральны).**
Схема: серийная качественная постройка одного общего состояния + 16 воркеров
чистой MT-LNS. Для шипа: перенести флаг из env-статика в config.hpp (kDefaults)
и решить, делать ли default-on у PEPIBTX_LNS. iter3-кандидаты: acceptance
(anneal + best-incumbent в MT), MT-cluster-destroy (одиночный re-place поверх
хорошей базы находит ~0.2%), селектор поверх ST (пере-ablation).

## iter3 (2026-07-02): anneal + MT-cluster-destroy поверх ST — НЕЙТРАЛ

Стенд: fulfill-A/B 10k p4×t16, ST-construct default-on, декарт
`LORR_PEPIBTX_LNS_ANNEAL_TOL=0,4 × LORR_PEPIBTX_MT_CLUSTER_PROB_INV=0,8`.
Run 1 частично потерян (краш restore: пропуск disable-агентов, которых
push-chain'ы легально перестраивают — фикс 64ba1e86, restore гейтится ровно
skipped_init_); run 2 с фиксом — 8/8 без крашей.

| A \ B | cl=0 | cl=8 |   | cl=0 | cl=8 |
|---|--:|--:|---|--:|--:|
| tol=0 | 24033 | 24072 |  | 35366 | 35302 |
| tol=4 | 23877 | 23902 |  | 35293 | 35249 |

- **Anneal tol=4: лёгкий минус везде** (−0.2…−0.65%, знак стабильный по 4 парам).
  Плато-спуск с restore-страховкой не окупается при столь высоком noop_share —
  ухудшения принимаются, а компенсирующих улучшений LNS не находит.
- **Cluster (K=4, R=2, каждая 8-я итерация): в шуме.** 2-run на A: +1.16%/+0.16%
  (среднее +0.66% < шума), B ±0.2%. commit_rate кластеров можно посмотреть в
  mt_cluster_commit_rate из out.json при желании копать дальше (свип K/R/prob).
- Оба рычага остаются default-off. Выигрыш кампании = ST-construct (+8.17% A).

Гипотезы, НЕ закрытые iter3 (для продолжения): objective-член (todo/12) — acceptance
менять бессмысленно, пока сама метрика сепарабельна; сильнее neighborhood
(коридор-целиком destroy по PriorityField-перекрёсткам?); tol-свип {1,2} дешёв,
но ожидание слабое (знак минуса стабилен).
