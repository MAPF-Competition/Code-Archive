[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #45 — `76752cb` «EPIBTX_LNS → PEPIBTX_LNS, best-of-N портфель (config.threads инстансов)» — **3-е (9.249); портфель ХУЖЕ single LNS; room-A NEW LH 952**

- **Конфиг:** planner на портфельный **PEPIBTX_LNS** — запускает N=config.threads инстансов EPIBTX_LNS, берёт лучший (best-of-N). Тот самый портфель, от которого #43 откатывали на одиночный solver.
- **Total: 9.249 — ХУЖЕ single LNS** (#41 9.526 / #44 9.474), ≈ #43 plain (9.239). Дробление compute на N инстансов: per-instance качество падает, best-of-N не компенсирует. **fulfill-C 8306** (vs #41 single 13188!), **rand-A 10896** (vs 11860), **iron 76935** (vs 79461) просели. **Вердикт: портфель не окупает дробление.**
- **🏆 room-A NEW LH 952** — подняли свой же #37-LH (950→952); room-A LH #37→#45. **★ best:** maze-A (186, наш новый максимум), room-B (897, обновил #41 889).
- **Конкурент рванул maze-A 190→≈197** (#45 186/0.944) → maze-A-скоры всех просели (#41 0.968→0.934); bos ещё чуть (11235→11248).
- **⚠ Warnings:** `[Invalid Actions]` на всех 11 (нет чистых).
- **Verdict:** **PEPIBTX_LNS портфель НЕ помогает** (best-of-N делит compute) → single LNS (#41/#44) остаётся флагманом. Портфель забрал room-A LH + maze-A/room-B ★, но total ниже single. **POTENTIAL = 10.400.**

## Сводка «что принёс»

Что принёс #45 (EPIBTX_LNS → PEPIBTX_LNS, best-of-N портфель = config.threads инстансов):
- **Портфель ХУЖЕ single LNS: 9.249** (vs #41 9.526 / #44 9.474) — best-of-N над N инстансами EPIBTX_LNS делит compute на N, per-instance качество падает, и «лучший из N» не компенсирует. fulfill-C 8306 (vs #41 13188!), rand-A 10896 (vs 11860), iron 76935 (vs 79461) просели.
- **🏆 room-A NEW LH 952** — подняли свой же #37-LH (950→952); room-A LH переходит #37→#45. Единственная NEW LH.
- **Конкурент рванул maze-A 190→≈197** (#45 186/0.944) — наш best maze-A теперь 186 (#45 ★), но max 197 у конкурента. maze-A-скоры всех просели (#41 0.968→0.934). bos ещё чуть (11235→11248).
- **★ best:** room-A LH (952), maze-A (186), room-B (897, обновил #41 889).
- **⚠** `[Invalid Actions]` на всех 11 (нет чистых).
- **Вывод:** портфель PEPIBTX_LNS не окупает дробление compute → single LNS (#41/#44) остаётся флагманом. Портфель ≈ plain (#43) по total (~9.24). Для submission — single LNS.

---
**Пересборка:** `git checkout 76752cb -- solution/src/ && ./compile.sh`
