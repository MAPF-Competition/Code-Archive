# orz-пакет: HM-сжатие (снять RAM-сериализацию) + dirty-set свипы

**Приоритет P1 — orz слабейшая карта Combined И S-track.** Механизмы:
[heuristics draft, идея 06](../../../loop_ideas/idea_campaign_2026-07-02/drafts/heuristics_draft.md),
[planner-lns draft, идея 07](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-lns_draft.md);
направление B из [17_lns_sweep_count.md](17_lns_sweep_count.md).

## Состав

1. **HEURISTICS-06 orientation-delta сжатие Precomputed HM** (M/L): хранить
   per-orientation дельты вместо 4 полных строк → orz HM ~74 GiB → ~37 GiB.
   Эффект-инфраструктурный: сейчас orz гоняется ТОЛЬКО `--parallel 1` (память,
   [project_orz_ram_serial]) — сжатие возвращает orz в параллельный бенч-конвейер
   (p2) и снимает eval-OOM-грань. Требует аккуратности в hot-path `get()` (одна
   доп. арифметика на lookup).
2. **LNS-07 dirty-set свипы (serial EPIBTX_LNS)** (M): `dirty_epoch[cell]` в
   add/remove_path; свип пропускает агентов, чья окрестность не менялась с их
   последней попытки; полный свип каждый K-й (страховка). Цель: orz ~3 свипа →
   десятки; закрыть LNS −15% vs plain EPIBTX на orz. Флаг `LORR_LNS_DIRTY_SET`.
3. Связка: валидация ST-construct на orz — уже в [задаче 27](27_zero_code_benches.md) №1.

## Тест

orz 10k `--parallel 1 --threads 16` (до сжатия), flag 0/1; успех dirty-set =
`lns_sweeps` ×3+ И finished вне ~7% orz-шума (2 серийных прогона). Сжатие HM:
сначала byte-identity finished на dense/rand (маленькие Precomputed), потом orz
RAM-замер (ssh-мониторинг разрешён) + прогон p2.

**Связанное:** [08_reclaim_orz_bos.md](08_reclaim_orz_bos.md) (воспроизводство
рекордного конфига orz #25 — независимый шаг, можно в тот же заход),
[04_epibtx_lns_speedup.md](04_epibtx_lns_speedup.md) (общая цель «LNS ≥ EPIBTX всегда»).
