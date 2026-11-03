#!/usr/bin/env python3
"""
Пересчитывает actualized score для submission.md.

Score формула на лидерборде:
    score_per_map = my_tasks / max(my_tasks, max_other_tasks_global)

Это значит: всякий раз, когда max_global на карте растёт (после ЛЮБОГО
сабмита — нашего или чужого), score всех старых сабмитов на этой карте
ретроспективно уменьшается (если они не лидеры).

Способ актуализации score'ов: **повторно отправить уже сабмиченный коммит**
на evaluation-сервер. Сервер вернёт свежие score'ы, по которым можно
восстановить current_max_global на каждой карте.

Этот скрипт:
1) По свежему resubmit'у (известные tasks + score) восстанавливает текущий
   max_global на каждой карте.
2) Пересчитывает score всех остальных сабмитов с этим current_max.
3) Печатает обновлённую таблицу + total по каждому сабмиту.

Использование:
- При **новом сабмите**: дописать в `SUBMISSIONS` запись `(label, sha,
  {map: tasks, ...})` и обязательно дозалить `LATEST_RESUBMIT_*` свежими
  score'ами этого сабмита (его тогда автоматически берём как источник
  current_max).
- При **resubmit'е старого коммита**: обновить `LATEST_RESUBMIT_*` свежими
  score'ами; SUBMISSIONS не трогать.
- Запустить:  python3 scripts/recompute_submission_scores.py
- Вставить результат в submission.md.
"""
from __future__ import annotations

# ============================================================================
# ВВОДНЫЕ ДАННЫЕ
# ============================================================================
# Список всех сабмитов (старшим первым). Каждый элемент:
#   (label, sha, {map_name: tasks, ...})
#
# tasks — абсолютное число задач (объективный, не относительный).
# Для FAILED-карт (#4 fulfill-C) — None.

SUBMISSIONS = [
    ("#1 default",                        "a9dfe00", {
        "bos": 6182, "fulfill-A": 10959, "fulfill-B": 20327, "fulfill-C":  4975,
        "iron": 15123, "maze-A":     72, "maze-B":      128, "orz":       2946,
        "rand-A": 5594, "room-A":   285, "room-B":      467,
    }),
    ("#2 greedy w=5",                     "2bbbf67", {
        "bos": 7702, "fulfill-A":  8329, "fulfill-B": 18976, "fulfill-C":  4416,
        "iron": 15714, "maze-A":   109, "maze-B":      176, "orz":       1743,
        "rand-A": 6351, "room-A":   204, "room-B":      540,
    }),
    ("#3 greedy w=1",                     "6c14526", {
        "bos": 6968, "fulfill-A":  9156, "fulfill-B": 22032, "fulfill-C":  3924,
        "iron": 15602, "maze-A":   106, "maze-B":      109, "orz":       1218,
        "rand-A": 6215, "room-A":   181, "room-B":      472,
    }),
    # #4 — FAILED, исключаем
    ("#5 greedy w=2",                     "bfdff21", {
        "bos": 7027, "fulfill-A":  8944, "fulfill-B": 18152, "fulfill-C":  4837,
        "iron": 15040, "maze-A":   113, "maze-B":      154, "orz":       1295,
        "rand-A": 6021, "room-A":   308, "room-B":      484,
    }),
    ("#6 EPIBT bugfix",                   "5476318", {
        "bos": 3312, "fulfill-A":  3583, "fulfill-B":  8317, "fulfill-C":  4065,
        "iron":  2045, "maze-A":    76, "maze-B":      129, "orz":       1509,
        "rand-A": 2794, "room-A":   309, "room-B":      336,
    }),
    ("#7 EPIBTX_LNS(4)+GG",               "024d038", {
        "bos": 4097, "fulfill-A":  6788, "fulfill-B": 10443, "fulfill-C":  5768,
        "iron":  2260, "maze-A":   133, "maze-B":      191, "orz":       1757,
        "rand-A": 3079, "room-A":   389, "room-B":      575,
    }),
    ("#8 TFOG_PIBT",                      "8b59290", {
        "bos": 7342, "fulfill-A":  9732, "fulfill-B": 19876, "fulfill-C":  5207,
        "iron": 18431, "maze-A":   121, "maze-B":      166, "orz":       2980,
        "rand-A": 5707, "room-A":   300, "room-B":      468,
    }),
    ("#9 MSEPIBTX(3)+GG",                 "e53f6d5", {
        "bos": 4862, "fulfill-A":  6725, "fulfill-B": 10996, "fulfill-C":  5619,
        "iron":  2405, "maze-A":   116, "maze-B":      160, "orz":       5151,
        "rand-A": 3427, "room-A":   447, "room-B":      610,
    }),
    ("#10 MSEPIBTX(3)+GG v2",             "5e63330", {
        "bos": 4862, "fulfill-A":  6725, "fulfill-B": 11204, "fulfill-C":  5621,
        "iron":  2405, "maze-A":   131, "maze-B":      175, "orz":       5161,
        "rand-A": 3882, "room-A":   503, "room-B":      713,
    }),
    ("#11 MSEPIBTX(3)+GG v3+edge6",       "dfe5fcf", {
        "bos": 4862, "fulfill-A":  7152, "fulfill-B": 10669, "fulfill-C":  6730,
        "iron":  2405, "maze-A":   138, "maze-B":      166, "orz":       5230,
        "rand-A": 3631, "room-A":   538, "room-B":      698,
    }),
    ("#12 PMSEPIBTX_LNS(3)+GG",           "9924e52", {
        "bos": 4225, "fulfill-A":  7010, "fulfill-B": 10949, "fulfill-C":  7400,
        "iron":     0, "maze-A":   144, "maze-B":      216, "orz":       3200,
        "rand-A": 3961, "room-A":   499, "room-B":      726,
    }),
    ("#13 DEFAULT+HUNGARIAN_GREEDY",      "a48b735", {
        "bos": 7360, "fulfill-A":  8761, "fulfill-B": 18950, "fulfill-C":  4468,
        "iron": 15512, "maze-A":   126, "maze-B":      162, "orz":       3124,
        "rand-A": 6236, "room-A":   396, "room-B":      507,
    }),
    ("#14 DEFAULT+TOPK_HUNGARIAN_GREEDY",  "6fffb44", {
        "bos": 7599, "fulfill-A":  8370, "fulfill-B": 21563, "fulfill-C":  4642,
        "iron": 17171, "maze-A":   137, "maze-B":      161, "orz":       2825,
        "rand-A": 6817, "room-A":   315, "room-B":      538,
    }),
    ("#15 DEFAULT+LNS",                    "dc7f44e", {
        "bos": 7525, "fulfill-A":  8731, "fulfill-B": 18931, "fulfill-C":  4660,
        "iron": 17697, "maze-A":    87, "maze-B":      181, "orz":       2919,
        "rand-A": 6531, "room-A":   351, "room-B":      457,
    }),
    ("#16 DEFAULT+PARALLEL_LNS",           "dbe6941", {
        "bos": 7624, "fulfill-A":  9169, "fulfill-B": 18456, "fulfill-C":  4703,
        "iron": 11042, "maze-A":   115, "maze-B":      128, "orz":       3208,
        "rand-A": 6495, "room-A":   346, "room-B":      452,
    }),
    ("#17 PRIORITY_TPG",                   "cd0ba88", {
        "bos": 5880, "fulfill-A":  7614, "fulfill-B": 24868, "fulfill-C":  7367,
        "iron": 15091, "maze-A":    99, "maze-B":      126, "orz":       1588,
        "rand-A": 8316, "room-A":   399, "room-B":      497,
    }),
    ("#18 MSEPIBTX+PRIORITY_TPG+TOPK_HUN",  "43dcf63", {
        "bos": 4935, "fulfill-A":  5430, "fulfill-B": 13175, "fulfill-C":  6415,
        "iron":     8, "maze-A":   147, "maze-B":      168, "orz":       5299,
        "rand-A": 4815, "room-A":   710, "room-B":      768,
    }),
    ("#19 PMSEPIBTX_LNS+PRIORITY_TPG+TOPK_HUN", "28306b3", {
        "bos": 4419, "fulfill-A":  9275, "fulfill-B": 15922, "fulfill-C":  9400,
        "iron":     0, "maze-A":   155, "maze-B":      228, "orz":       3054,
        "rand-A": 5389, "room-A":   729, "room-B":      793,
    }),
    ("#20 Merge main",                       "246947a", {
        "bos": 4676, "fulfill-A": 11723, "fulfill-B": 23244, "fulfill-C": 12813,
        "iron":     0, "maze-A":   166, "maze-B":      221, "orz":       4909,
        "rand-A": 6125, "room-A":   633, "room-B":      823,
    }),
    ("#21 tflow v7 GG-aware A*",              "dde7acb", {
        "bos": 4582, "fulfill-A": 11732, "fulfill-B": 23315, "fulfill-C": 12366,
        "iron":     0, "maze-A":    99, "maze-B":      154, "orz":       5000,
        "rand-A": 6259, "room-A":   433, "room-B":      457,
    }),
    ("#22 PMSEPIBTX_LNS(4) tflow OFF",         "17d0430", {
        "bos": 4827, "fulfill-A": 12423, "fulfill-B": 27373, "fulfill-C": 13010,
        "iron":     0, "maze-A":   145, "maze-B":      220, "orz":       4929,
        "rand-A": 6645, "room-A":   638, "room-B":      824,
    }),
    ("#23 enable iron and orz",                "4279a5d", {
        "bos": 7183, "fulfill-A":  4072, "fulfill-B": 19605, "fulfill-C":  7195,
        "iron":     2, "maze-A":   138, "maze-B":      187, "orz":       9670,
        "rand-A": 4867, "room-A":   777, "room-B":      848,
    }),
    ("#24 hotfix",                             "7e70496", {
        "bos": 7422, "fulfill-A":   412, "fulfill-B":  3761, "fulfill-C":  2255,
        "iron":  6218, "maze-A":   147, "maze-B":      147, "orz":       9573,
        "rand-A": 4081, "room-A":   708, "room-B":      496,
    }),
    ("#25 add SYNC STEP",                      "b25abf3", {
        "bos": 7215, "fulfill-A": 10572, "fulfill-B": 21018, "fulfill-C": 12804,
        "iron":  6094, "maze-A":   149, "maze-B":      178, "orz":      12015,
        "rand-A": 5904, "room-A":   715, "room-B":      815,
    }),
    ("#26 source_weight=1",                    "f09fefb", {
        "bos": 6821, "fulfill-A": 11802, "fulfill-B": 23126, "fulfill-C": 12824,
        "iron":  5066, "maze-A":   149, "maze-B":      157, "orz":      11023,
        "rand-A": 5611, "room-A":   616, "room-B":      700,
    }),
    ("#27 submit",                             "bb95b25", {
        "bos": 6756, "fulfill-A": 10894, "fulfill-B": 23188, "fulfill-C": 12783,
        "iron":  5607, "maze-A":   169, "maze-B":      209, "orz":       8558,
        "rand-A": 5429, "room-A":   750, "room-B":      762,
    }),
    ("#28 fix stale iron comment",             "ff50803", {
        "bos": 7420, "fulfill-A": 11611, "fulfill-B": 21526, "fulfill-C": 13215,
        "iron":  6481, "maze-A":   151, "maze-B":      161, "orz":          0,
        "rand-A": 5733, "room-A":   722, "room-B":      817,
    }),
    ("#29 disable orz (.orz=false)",           "17800d7", {
        "bos": 7607, "fulfill-A": 13671, "fulfill-B": 21469, "fulfill-C":  6549,
        "iron":  6632, "maze-A":   156, "maze-B":      165, "orz":          0,
        "rand-A": 5840, "room-A":   695, "room-B":      776,
    }),
    ("#30 iron fix BlockPDB bs=6",             "76a8515", {
        "bos": 7592, "fulfill-A": 13613, "fulfill-B": 21877, "fulfill-C":  6610,
        "iron": 34952, "maze-A":   150, "maze-B":      165, "orz":          0,
        "rand-A": 5930, "room-A":   697, "room-B":      773,
    }),
    ("#31 EPIBTX(3) STEP GG=ENABLE iron",      "b9b3038", {
        "bos": 7458, "fulfill-A": 11600, "fulfill-B": 20250, "fulfill-C":  6248,
        "iron": 39537, "maze-A":   152, "maze-B":      167, "orz":       8290,
        "rand-A": 5722, "room-A":   772, "room-B":      816,
    }),
    ("#32 SYNC_STEP (STEP->SYNC_STEP)",         "c54b069", {
        "bos": 7049, "fulfill-A": 10652, "fulfill-B": 20361, "fulfill-C": 11820,
        "iron": 38914, "maze-A":   149, "maze-B":      155, "orz":       8435,
        "rand-A": 5498, "room-A":   758, "room-B":      846,
    }),
    ("#33 EPIBTX_LNS(3) STEP (single-thread)",  "167c8a8", {
        "bos": 6760, "fulfill-A": 11634, "fulfill-B": 20531, "fulfill-C":  5183,
        "iron": 36355, "maze-A":   179, "maze-B":      191, "orz":       7256,
        "rand-A": 6118, "room-A":   772, "room-B":      856,
    }),
    ("#34 EPIBTX(3) STEP + BG+reassign",         "291210c", {
        "bos": 7382, "fulfill-A": 15046, "fulfill-B": 29760, "fulfill-C":  7187,
        "iron": 50364, "maze-A":   175, "maze-B":      195, "orz":       8445,
        "rand-A": 6589, "room-A":   816, "room-B":      816,
    }),
    ("#35 S-track TOPK_HUN BG+reassign/DEFAULT", "961157b", {
        "bos": 7883, "fulfill-A":  7182, "fulfill-B": 15858, "fulfill-C":  3675,
        "iron": 17049, "maze-A":   141, "maze-B":      166, "orz":       3202,
        "rand-A": 7140, "room-A":   330, "room-B":      571,
    }),
    ("#36 COMBINED + dijkstra HM",               "8d0e057", {
        "bos": 9290, "fulfill-A": 21156, "fulfill-B": 57022, "fulfill-C":  9023,
        "iron": 56743, "maze-A":   176, "maze-B":      188, "orz":       7424,
        "rand-A": 7880, "room-A":   921, "room-B":      881,
    }),
    ("#37 EPIBTX_LNS(3) STEP + dijkstra",        "c7ac2bd", {
        "bos": 9120, "fulfill-A": 22441, "fulfill-B": 69739, "fulfill-C":  8416,
        "iron": 52703, "maze-A":   182, "maze-B":      211, "orz":       6762,
        "rand-A": 13948, "room-A":  950, "room-B":      885,
    }),
    ("#38 EPIBTX non-LNS + dijkstra + op-inherit", "3f8c202", {
        "bos": 9296, "fulfill-A": 21116, "fulfill-B": 57929, "fulfill-C":  9104,
        "iron": 57299, "maze-A":   175, "maze-B":      185, "orz":       7268,
        "rand-A": 8035, "room-A":   854, "room-B":      888,
    }),
    ("#39 EPIBTX_LNS + dijkstra + op-inherit",    "4179f3d", {
        "bos": 9176, "fulfill-A": 23137, "fulfill-B": 69995, "fulfill-C":  8283,
        "iron": 52522, "maze-A":   185, "maze-B":      209, "orz":       6728,
        "rand-A": 14593, "room-A":  910, "room-B":      843,
    }),
    ("#40 EPIBTX (revert MT) + split connectivity verify", "bd4cac8", {
        "bos": 9538, "fulfill-A": 21468, "fulfill-B": 58288, "fulfill-C": 13016,
        "iron": 80661, "maze-A":   180, "maze-B":      204, "orz":       7486,
        "rand-A": 8277, "room-A":   945, "room-B":      875,
    }),
    ("#41 EPIBTX_LNS single-thread + op-inherit + connectivity-fix", "64df36e", {
        "bos": 9169, "fulfill-A": 22739, "fulfill-B": 69980, "fulfill-C": 13188,
        "iron": 79461, "maze-A":   184, "maze-B":      214, "orz":       6764,
        "rand-A": 11860, "room-A":  863, "room-B":      889,
    }),
    # #42 — E-track (Execution Track): planner/scheduler/mode=DEFAULT, guidance=DISABLE,
    # только executor=PRIORITY_TPG наш. Конфиг идентичен на combined- и E-track (везде
    # DEFAULT planner) → combined-строка = E-track скор. Делит max_global с combined.
    ("#42 E-track PRIORITY_TPG executor (DEFAULT planner/sched)", "86fe488", {
        "bos": 5907, "fulfill-A": 7402, "fulfill-B": 23907, "fulfill-C": 7790,
        "iron": 14864, "maze-A":   87, "maze-B":      155, "orz":       1629,
        "rand-A": 8597, "room-A":   397, "room-B":      533,
    }),
    ("#43 PEPIBTX_LNS->EPIBTX single solver (no portfolio)", "1611f23", {
        "bos": 9595, "fulfill-A": 21908, "fulfill-B": 58459, "fulfill-C": 13113,
        "iron": 81538, "maze-A":   180, "maze-B":      204, "orz":       7539,
        "rand-A": 8693, "room-A":   945, "room-B":      871,
    }),
    # #44 — planner EPIBTX → EPIBTX_LNS (одиночный LNS-solver без портфеля, =#41-флагман).
    # Re-run #41-конфига; raises НИ ОДИН max (всё ≤ текущих); source остаётся #43.
    ("#44 EPIBTX->EPIBTX_LNS single LNS-solver (=#41 config)", "f71052c", {
        "bos": 9276, "fulfill-A": 22476, "fulfill-B": 69792, "fulfill-C": 13047,
        "iron": 78415, "maze-A":   185, "maze-B":      213, "orz":       6577,
        "rand-A": 11366, "room-A":  896, "room-B":      877,
    }),
    # #45 — planner EPIBTX_LNS → PEPIBTX_LNS (best-of-N портфель, config.threads инстансов).
    # Портфель ХУЖЕ single LNS (#41/#44 ~9.5): total 9.249 — fulfill-C/rand-A/iron просели
    # (инстансы делят compute). Взял room-A NEW LH 952 (подняли с 950 #37). source=#45.
    ("#45 EPIBTX_LNS->PEPIBTX_LNS best-of-N portfolio (config.threads)", "76752cb", {
        "bos": 9280, "fulfill-A": 22639, "fulfill-B": 69188, "fulfill-C": 8306,
        "iron": 76935, "maze-A":   186, "maze-B":      214, "orz":       6688,
        "rand-A": 10896, "room-A":  952, "room-B":      897,
    }),
    # #46 — "todo: iron-crash" коммит (Signal11 в Simulator::move), но с eval-результатами.
    # Регрессный ран (8.67): fulfill-C 2886 (краш/Invalid Actions), bos 7173, room-A 784 просели.
    # НО fulfill-B NEW LH 70153 (побил #39 69995). source=#46. НЕ флагман (#41 single LNS 9.52).
    ("#46 iron-crash-todo run (fulfill-B NEW LH; fulfill-C/bos просели)", "58b3f12", {
        "bos": 7173, "fulfill-A": 22469, "fulfill-B": 70153, "fulfill-C": 2886,
        "iron": 76213, "maze-A":   184, "maze-B":      207, "orz":       8476,
        "rand-A": 11299, "room-A":  784, "room-B":      860,
    }),
    # #47 — EPIBTX чистый STEP + f_edge_mask=51 (новая F-резервационная модель: убрана перп-пара
    # въезда в A vs модели «все 6 рёбер» mask 63). Plain EPIBTX (без LNS): total 9.177 ≈ уровень
    # #40/#43 plain (<LNS #41 9.5). iron NEW LH 81835 (рекорд). source=#47.
    ("#47 EPIBTX чистый STEP + f_edge_mask=51", "82438a1", {
        "bos": 7949, "fulfill-A": 20601, "fulfill-B": 58877, "fulfill-C": 9482,
        "iron": 81835, "maze-A":   181, "maze-B":      194, "orz":       10501,
        "rand-A": 14008, "room-A":  792, "room-B":      858,
    }),
    # #48 — planner.type EPIBTX → EPIBTX_LNS (mode STEP). LNS на дефолтном budget: локально
    # +15-16% над plain EPIBTX на fulfill (A 22853 vs 19732, B 34908 vs 30185), +19% малые.
    # 🏆🏆 2 NEW LH: fulfill-B 72729 (побил #46 70153) + rand-A 17240 (побил #39 14593, +18%).
    # 🚨 iron LH ПОТЕРЯН: конкурент рванул 81835→≈90815 (#48 iron 76739/0.845). Total 9.258 —
    # НОВЫЙ ФЛАГМАН (> #41 9.197 после iron-обрушения). source=#48.
    ("#48 EPIBTX->EPIBTX_LNS (mode STEP, default budget)", "a7dc968", {
        "bos": 7279, "fulfill-A": 22530, "fulfill-B": 72729, "fulfill-C": 8353,
        "iron": 76739, "maze-A":   189, "maze-B":      213, "orz":       7910,
        "rand-A": 17240, "room-A":  905, "room-B":      909,
    }),
    # #49 — Merge planning-9: lazy OperationsMap (заявлен iron OOM-фикс), depth=4, flagship
    # EPIBTX_LNS. 🚨 iron OOM-фикс НЕ СРАБОТАЛ: iron=0 (краш/OOM на eval, warnings None) → total
    # рухнул до 8.115 (vs #48 9.258). 🏆 rand-A NEW LH 18427 (побил #48 17240). room-B-max вырос
    # 953→≈963 (конкурент). НЕ флагман (iron=0). source=#49.
    ("#49 lazy OperationsMap depth=4 (iron=0 краш; rand-A NEW LH)", "afa6538", {
        "bos": 7367, "fulfill-A": 21488, "fulfill-B": 69401, "fulfill-C": 8039,
        "iron":    0, "maze-A":   191, "maze-B":      212, "orz":       7105,
        "rand-A": 18427, "room-A":  829, "room-B":      864,
    }),
    # #50 — override: rand → SYNC_STEP на d3 (flagship EPIBTX_LNS depth=3). Все малые карты → SYNC,
    # fulfill/iron/orz/bos → STEP. SYNC на маленьких помог maze/room (maze-B 212→237 +12%, maze-A
    # 191→194, room-A 829→924). iron вернулся 77498 (lazy-opmap), но iron-max КОНКУРЕНТ вырос
    # 90815→≈91389; room-B-max 963→≈995, bos 12247→≈12261 (конкурент). 0 NEW LH (fulfill-B 72698 <
    # #48 72729; rand-A 18157 < #49 18427 — оба ≈лидер, но records наши же). НОВЫЙ ФЛАГМАН по
    # балансу: 9.363 (eval 9.364 sum-округлённых). source=#50.
    ("#50 rand->SYNC d3 (all small SYNC; flagship EPIBTX_LNS d3)", "31e4395", {
        "bos": 7283, "fulfill-A": 22916, "fulfill-B": 72698, "fulfill-C": 8191,
        "iron": 77498, "maze-A":   194, "maze-B":      237, "orz":       7928,
        "rand-A": 18157, "room-A":  924, "room-B":      916,
    }),
    # #51 — planner.type EPIBTX_LNS → EPIBTX (plain, non-LNS), depth=3, + TOPK_HUNGARIAN_GREEDY
    # source_weight 5→1. РЕГРЕССИЯ vs флагман #50 (9.363): plain EPIBTX без LNS просаживает
    # warehouse (fulfill-B 56486 vs #50 72698, fulfill-A 20939 vs 22916) и rand-A (11263 vs 18157);
    # source_weight=1 не вытянул. Total 8.735 (eval) / 8.734 (exact-sum). НЕ флагман, 0 NEW ★/LH
    # (каждая карта < нашего же record). 🚨 КОНКУРЕНТ вырос: iron 91389→≈91429, fulfill-C 17438→≈17441.
    # source=#51 (наши LH сохранены SENTINEL: fulfill-B #48, orz #25, rand-A #49).
    ("#51 EPIBTX plain (non-LNS) d3 + TOPK_HUN source_weight=1", "2c2807c", {
        "bos": 8062, "fulfill-A": 20939, "fulfill-B": 56486, "fulfill-C": 9209,
        "iron": 80366, "maze-A":   180, "maze-B":      216, "orz":      10173,
        "rand-A": 11263, "room-A":  857, "room-B":      855,
    }),
    # #52 — per-map planner-type override (test_config_override + axis planner_type): orz/bos/fulfill-C
    # → plain EPIBTX (orz +SYNC_STEP+DHM off), остальные (fulfill-A/B, iron, малые) — LNS-флагман #50;
    # TOPK source_weight откат 1→5 (убрана регрессия #51). 🏆 НОВЫЙ ФЛАГМАН: Total 220682 / 9.651 —
    # рекорд (>#50 9.362). orz +46% (7928→11579, к LH #25 12015), bos +11% (7283→8095), fulfill-C +16%
    # (8191→9523) — per-map plain EPIBTX. rand-A/малые чуть ниже #50 (тот же конфиг — eval-шум 1-run).
    # 0 NEW ★/LH (каждая карта < нашего же record). source=#52.
    ("#52 per-map EPIBTX override (orz/bos/fulfill-C→plain) + sw=5", "0eb2046", {
        "bos": 8095, "fulfill-A": 22751, "fulfill-B": 72617, "fulfill-C": 9523,
        "iron": 77106, "maze-A":   190, "maze-B":      237, "orz":      11579,
        "rand-A": 16793, "room-A":  896, "room-B":      895,
    }),
]

# Pinned floor для max_global, когда свежий датапойнт не даёт восстановить max
# (score округлён грубо). max_global на лидерборде только растёт со временем —
# пинимся к прошлому источнику, чтобы грубое округление не «опускало» max.
# #36 — COMBINED flagship (9.187, +1.14): почти везде implied растёт сам.
# bos pinned (monotonic; #36 implied 9499 < 9501). iron: #36 score 0.804 точно →
# max∈[70597,70620]; #35 (0.241) дал floor ≥70597; прошлый 70743 был coarse
# over-estimate → pin к 70600 (в overlap; #36=0.804, #35=0.241, #34=0.713 — все ок).
# fulfill-A/room-A — LH (score 1.000): max = наши tasks (21156/921, мы лидеры).
# fulfill-B/C, rand-A — implied растёт сам (67562/17454/10220). orz → 12015 (#25 LH).
PINNED_PREVIOUS_MAX = {
    # #52 (источник, per-map EPIBTX override + sw=5). Конкурентные max держим monotonic floor от #51
    # (#52 implied ниже floor из-за coarse score: bos 8095/0.661→12247<12261; fulfill-A
    # 22751/0.983→23150<23155; iron 77106/0.844→91358<91429). fulfill-C 9523/0.546→17441 = pin.
    # room-B 895/0.899 двусмыслен (995 или 996 round) → PIN 995 + SENTINEL (держим монотонный 995, не
    # бампим max на шуме округления). Держим LH: rand-A #49, fulfill-B #48, room-A #45, orz #25 (SENTINEL).
    "bos":       12261,  # конкурентный max, monotonic floor (#52 8095/0.661 implied 12247 < 12261)
    "fulfill-A": 23155,  # конкурентный max, monotonic floor (#52 22751/0.983 implied 23150 < 23155)
    "fulfill-C": 17441,  # конкурентный max (#52 9523/0.546 implied 17441 = pin)
    "iron":      91429,  # конкурентный max, monotonic floor (#52 77106/0.844 implied 91358 < 91429; наш best #47 81835)
    "room-B":      995,  # конкурентный max, monotonic floor (#52 895/0.899 двусмыслен 995/996; держим 995; наш best #50 916)
}

# Самый свежий датапойнт лидерборда (наш resubmit ИЛИ публичная посылка
# конкурента). Эти score'ы отражают текущий лидерборд (max_global по каждой
# карте) и являются единственным источником истины для current_max.
#
# Чтобы получить эти числа: либо пересабмитить старый известный коммит
# (resubmit), либо взять свежие score'ы из публичной посылки конкурента
# (S-track / E-track). Score формула одинакова: tasks/max_global.
#
# Источник 2026-06-29: наш сабмит #52 "per-map EPIBTX override (orz/bos/fulfill-C→plain) + sw=5"
# (0eb2046) — test_config_override с осью planner_type: orz/bos/fulfill-C → plain EPIBTX (orz также
# +SYNC_STEP +DHM off, реконструкция #25), остальные карты — LNS-флагман #50; TOPK source_weight
# откат 1→5 (убрана регрессия #51). 🏆 НОВЫЙ ФЛАГМАН: Total 220682 / 9.651 (eval; наш exact-sum
# 9.651) — рекорд (>#50 9.362). orz +46% (7928→11579, к LH #25 12015), bos +11% (7283→8095),
# fulfill-C +16% (8191→9523). rand-A/малые чуть ниже #50 (тот же конфиг — eval-шум 1-run).
#
# Конкурентные max держим monotonic floor (#52 implied ниже из-за coarse score: bos→12247<12261,
# fulfill-A→23150<23155, iron→91358<91429; eval bos 0.661 vs наш 0.660 от pin). Держим LH: **rand-A
# #49, fulfill-B #48, room-A #45, orz #25 = 4 LH** (iron+bos у конкурента). fulfill-B/orz/rand-A —
# SENTINEL (наши LH, #52 ниже record). room-B SENTINEL + pin 995 (#52 0.899 двусмыслен 995/996).
# #52 ★ best: нет (каждая карта < нашего же record).
LATEST_RESUBMIT_LABEL = "#52 per-map EPIBTX override + sw=5 2026-06-29"
LATEST_RESUBMIT_SHA   = "0eb2046"
LATEST_RESUBMIT_TASKS = {
    "bos":       8095,      # 0.661; pin 12261 (implied 12247 < floor; #43 9595 ★)
    "fulfill-A": 22751,     # 0.983; pin 23155 (implied 23150 < floor; #39 23137 ★)
    "fulfill-B": 72617,     # SENTINEL → 72729 (#48 LH; #52 72617 < record)
    "fulfill-C": 9523,      # 0.546 → max≈17441 (конкурент; #28 13215 ★)
    "iron":      77106,     # 0.844 → max≈91429 (конкурент monotonic; наш best #47 81835)
    "maze-A":    190,       # 0.964 → max≈197 (конкурент; наш best #50 194)
    "maze-B":    237,       # 0.940 → max=252 (конкурент; наш best #50 237)
    "orz":       11579,     # SENTINEL → 12015 (#25 LH; #52=11579/12015=0.964 — наш 2-й orz)
    "rand-A":    16793,     # SENTINEL → 18427 (#49 LH; #52=16793/18427=0.911)
    "room-A":    896,       # 0.941; Protection 1 → 952 (#45 LH; implied 952=floor)
    "room-B":    895,       # SENTINEL + pin 995 (конкурент; наш best #50 916)
}
LATEST_RESUBMIT_SCORES = {
    # карта: score #52 "per-map EPIBTX override + sw=5" 2026-06-29 → max_global = round(tasks/score).
    "bos":       0.661,   # 8095 / 0.661 → ≈12247; pin 12261 (monotonic floor)
    "fulfill-A": 0.983,   # 22751 / 0.983 → ≈23150; pin 23155 (monotonic floor)
    "fulfill-B": 0.0,     # SENTINEL → 72729 (#48 LH; #52=72617 < record)
    "fulfill-C": 0.546,   # 9523 / 0.546 → ≈17441 (конкурент)
    "iron":      0.844,   # 77106 / 0.844 → ≈91358; pin 91429 (monotonic floor; iron LH у конкурента)
    "maze-A":    0.964,   # 190 / 0.964 → ≈197 (конкурент; наш best #50 194)
    "maze-B":    0.940,   # 237 / 0.940 → 252 (конкурент; наш best #50 237)
    "orz":       0.0,     # SENTINEL → 12015 (#25 LH; #52=11579/12015=0.964)
    "rand-A":    0.0,     # SENTINEL → 18427 (#49 LH; #52=16793/18427=0.911)
    "room-A":    0.941,   # 896 / 0.941 → 952 = #45 max (room-A LH у #45)
    "room-B":    0.0,     # SENTINEL + pin 995 (#52 0.899 двусмыслен 995/996; держим 995)
}

MAPS = ["bos", "fulfill-A", "fulfill-B", "fulfill-C", "iron",
        "maze-A", "maze-B", "orz", "rand-A", "room-A", "room-B"]


def compute_current_max():
    """
    Восстанавливаем current_max_global по картам:
    - implied_max = my_tasks / score, если score < 1.0 и my_tasks > 0
    - implied_max = my_tasks, если score == 1.0 (мы лидер)
    - implied_max = 0, если my_tasks == 0 или score == 0 (нет данных)
    """
    current_max = {}
    for m in MAPS:
        my_tasks = LATEST_RESUBMIT_TASKS.get(m, 0) or 0
        score = LATEST_RESUBMIT_SCORES.get(m, 0.0)
        if my_tasks == 0 or score == 0.0:
            implied = 0
        elif score >= 1.0:
            implied = my_tasks
        else:
            implied = round(my_tasks / score)
        current_max[m] = implied

    # Защита 1: max не может быть меньше нашего собственного максимального
    # tasks по этой карте за всю историю (мы как минимум сами это число
    # достигли).
    for m in MAPS:
        for label, sha, tasks_dict in SUBMISSIONS:
            t = tasks_dict.get(m)
            if t is None:
                continue
            if t > current_max[m]:
                current_max[m] = t

    # Защита 2: pinned floor из прошлого источника, для случаев когда свежий
    # датапойнт не информативен (score округлён до 0.000, не даёт восстановить
    # max). max_global на лидерборде только растёт со временем.
    for m, pinned in PINNED_PREVIOUS_MAX.items():
        if pinned > current_max.get(m, 0):
            current_max[m] = pinned

    return current_max


def recompute_table(current_max):
    """Возвращает таблицу: list of (label, sha, {map: (tasks, score)}, total)."""
    rows = []
    for label, sha, tasks_dict in SUBMISSIONS:
        scores = {}
        total_score = 0.0
        total_tasks = 0
        for m in MAPS:
            t = tasks_dict.get(m)
            if t is None:
                scores[m] = (None, None)
                continue
            mx = current_max[m]
            s = t / mx if mx > 0 else 0.0
            scores[m] = (t, s)
            total_score += s
            total_tasks += t
        rows.append((label, sha, scores, total_tasks, total_score))
    return rows


def find_best_per_map(rows):
    """Лучший score по каждой карте (★ best); для score==1.0 → 🏆 LH."""
    best = {}
    for m in MAPS:
        best_score = -1.0
        best_label = None
        best_tasks = None
        for label, sha, scores, _, _ in rows:
            t, s = scores[m]
            if t is None or s is None:
                continue
            if s > best_score + 1e-6:
                best_score = s
                best_label = label
                best_tasks = t
        best[m] = (best_label, best_tasks, best_score)
    return best


def print_results(current_max, rows):
    print("=" * 80)
    print(f"Source of current_max: {LATEST_RESUBMIT_LABEL} ({LATEST_RESUBMIT_SHA})")
    print("=" * 80)
    print()
    print(f"{'Map':12s} | {'tasks':>6s} | {'score':>6s} | {'current_max':>11s}")
    print("-" * 50)
    for m in MAPS:
        t = LATEST_RESUBMIT_TASKS.get(m, 0)
        s = LATEST_RESUBMIT_SCORES.get(m, 0.0)
        print(f"{m:12s} | {t:6d} | {s:6.3f} | {current_max[m]:11d}")

    print()
    print("=" * 80)
    print("Updated scores (current max from latest resubmit)")
    print("=" * 80)
    print()

    # Заголовок MD-таблицы
    header = "| Map        | " + " | ".join(f"{r[0]:>30}" for r in rows) + " |"
    print(header)
    sep = "|------------|" + "|".join(["-" * 32 for _ in rows]) + "|"
    print(sep)

    best = find_best_per_map(rows)

    for m in MAPS:
        cells = []
        best_label, _, _ = best[m]
        for label, sha, scores, _, _ in rows:
            t, s = scores[m]
            if t is None:
                cells.append(f"{'—':>30}")
            else:
                # mark best
                marker = ""
                if label == best_label:
                    marker = " 🏆" if s >= 0.9999 else " ★"
                cell = f"{t:>5} / **{s:.3f}**{marker}"
                cells.append(cell.rjust(30))
        print(f"| {m:10s} | " + " | ".join(cells) + " |")

    # Total
    cells = []
    for label, sha, scores, total_tasks, total_score in rows:
        cells.append(f"{total_tasks} / **{total_score:.3f}**".rjust(30))
    print(f"| **Total**  | " + " | ".join(cells) + " |")

    print()
    print("Total scores (sorted by score desc):")
    sorted_rows = sorted(rows, key=lambda r: -r[4])
    for label, sha, _, total_tasks, total_score in sorted_rows:
        print(f"  {label:32s} ({sha[:7]})  total={total_score:.3f}  tasks={total_tasks}")

    print()
    print("Best per map:")
    total_best = 0.0
    for m in MAPS:
        label, t, s = best[m]
        marker = "🏆" if s >= 0.9999 else "★ "
        print(f"  {m:12s} {marker} {label:32s}  tasks={t:>5}  score={s:.3f}")
        total_best += s
    print(f"  {'POTENTIAL':12s}    {'best-of-each-map sum':>32s}  total={total_best:.3f}")


# Короткие заголовки колонок для таблицы submission.md (в порядке SUBMISSIONS).
# Каждый: (header_text, отметка-лидера). Лидер по total помечается ★ в шапке.
DOC_HEADERS = [
    "#1 default `a9dfe00`",
    "#2 greedy w=5 `2bbbf67`",
    "#3 greedy w=1 `6c14526`",
    "#5 greedy w=2 `bfdff21`",
    "#6 EPIBT+GREEDY bugfix `5476318`",
    "#7 EPIBTX_LNS(4)+GG `024d038`",
    "#8 TFOG_PIBT+GREEDY `8b59290`",
    "#9 MSEPIBTX(3)+GG `e53f6d5`",
    "#10 MSEPIBTX(3)+GG v2 `5e63330`",
    "#11 MSEPIBTX(3)+GG v3+edge6 `dfe5fcf`",
    "#12 PMSEPIBTX_LNS(3)+GG `9924e52`",
    "#13 DEFAULT+HUNGARIAN_GREEDY `a48b735`",
    "#14 DEFAULT+TOPK_HUN `6fffb44`",
    "#15 DEFAULT+LNS `dc7f44e`",
    "#16 DEFAULT+PARALLEL_LNS `dbe6941`",
    "#17 PRIORITY_TPG `cd0ba88`",
    "#18 MSEPIBTX+PT+TOPK `43dcf63`",
    "#19 PMSEPIBTX_LNS+PT+TOPK `28306b3`",
    "#20 Merge main `246947a`",
    "#21 tflow v7 `dde7acb`",
    "#22 PMSEPIBTX_LNS(4) `17d0430`",
    "#23 enable iron+orz `4279a5d`",
    "#24 hotfix `7e70496`",
    "#25 add SYNC STEP `b25abf3`",
    "#26 source_weight=1 `f09fefb`",
    "#27 submit `bb95b25`",
    "#28 fix stale iron `ff50803`",
    "#29 disable orz `17800d7`",
    "#30 iron fix bs=6 `76a8515`",
    "#31 EPIBTX(3) STEP `b9b3038`",
    "#32 SYNC_STEP `c54b069`",
    "#33 EPIBTX_LNS(3) STEP `167c8a8`",
    "#34 EPIBTX(3) STEP+BG+reassign `291210c`",
    "#35 S-track BG+reassign `961157b`",
    "#36 COMBINED+dijkstra `8d0e057`",
    "#37 EPIBTX_LNS(3)+dijkstra `c7ac2bd`",
    "#38 EPIBTX non-LNS+op-inherit `3f8c202`",
    "#39 EPIBTX_LNS+op-inherit `4179f3d`",
    "#40 EPIBTX revert-MT+split-verify `bd4cac8`",
    "#41 EPIBTX_LNS+conn-fix `64df36e`",
    "#42 E-track PRIORITY_TPG `86fe488`",
    "#43 PEPIBTX_LNS→EPIBTX single `1611f23`",
    "#44 EPIBTX_LNS single (=#41) `f71052c`",
    "#45 PEPIBTX_LNS portfolio `76752cb`",
    "#46 iron-crash todo `58b3f12`",
    "#47 EPIBTX STEP f_edge=51 `82438a1`",
    "#48 EPIBTX_LNS STEP `a7dc968`",
    "#49 lazy OpsMap d4 (iron=0) `afa6538`",
    "#50 rand→SYNC d3 `31e4395`",
    "#51 EPIBTX plain d3 sw=1 `2c2807c`",
    "#52 per-map EPIBTX override `0eb2046`",
]


# Катастрофические ячейки (iron=0/8/2, orz=0, warehouse-collapse #24) —
# помечаются ⚠ в таблице submission.md. Ключ: (map, sha).
WARN_CELLS = {
    ("iron", "9924e52"), ("iron", "43dcf63"), ("iron", "28306b3"),
    ("iron", "246947a"), ("iron", "dde7acb"), ("iron", "17d0430"),
    ("iron", "4279a5d"),
    ("orz", "ff50803"), ("orz", "17800d7"), ("orz", "76a8515"),
    ("fulfill-A", "7e70496"),
    ("fulfill-B", "7e70496"),
    ("fulfill-C", "7e70496"), ("fulfill-C", "17800d7"),
}


def print_doc_table(current_max, rows):
    """Печатает таблицу в точном формате submission.md (короткие заголовки + sha)."""
    best = find_best_per_map(rows)
    leader_idx = max(range(len(rows)), key=lambda i: rows[i][4])

    headers = list(DOC_HEADERS)
    headers[leader_idx] += " ★"

    print()
    print("=" * 80)
    print("MD-таблица для submission.md (короткие заголовки)")
    print("=" * 80)
    print()
    print("| Map        | " + " | ".join(headers) + " |")
    print("|------------|" + "|".join(["---:" for _ in rows]) + "|")

    for m in MAPS:
        best_label, _, _ = best[m]
        cells = []
        for label, sha, scores, _, _ in rows:
            t, s = scores[m]
            if t is None:
                cells.append("—")
                continue
            marker = ""
            if label == best_label:
                marker = " 🏆" if s >= 0.9999 else " ★"
            elif (m, sha) in WARN_CELLS:
                marker = " ⚠"
            cells.append(f"{t} / **{s:.3f}**{marker}")
        print(f"| {m:10s} | " + " | ".join(cells) + " |")

    cells = []
    for i, (label, sha, scores, tt, ts) in enumerate(rows):
        suffix = " ★ TOP" if i == leader_idx else ""
        cells.append(f"{tt} / **{ts:.3f}**{suffix}")
    print("| **Total**  | " + " | ".join(cells) + " |")


if __name__ == "__main__":
    cmax = compute_current_max()
    rows = recompute_table(cmax)
    print_results(cmax, rows)
    print_doc_table(cmax, rows)
