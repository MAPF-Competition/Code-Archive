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
    # #53 — E-track (Execution Track): max_passes 2→4 поверх #42-конфига (planner/scheduler/mode=DEFAULT,
    # guidance=DISABLE, executor=PRIORITY_TPG). ЕДИНСТВЕННОЕ изменение vs #42 — executor.priority_tpg.max_passes
    # 2→4 (config.hpp:2370). 🚨 РЕГРЕССИЯ на E-track: total 70132 / 4.243 (eval) vs #42 71268 / 4.351 → −1136
    # tasks (−1.6%), −0.108. Локальный dense-бенч давал +5.6..+7.29%, но на E-track НЕ перенеслось:
    # fulfill-B −1570 (−6.6%, короткий window=4 — executor-bottleneck), room-B −11%, room-A/bos/maze-B/rand-A
    # просели; выиграли длинно-window карты iron +3.4% / orz +3.5% / fulfill-A +2.5% (window=11, executor
    # менее значим) + fulfill-C/maze-A. max_passes=4 вредит именно там, где executor решает. НЕ сабмит
    # (#42 mp2 лучше). E-track делит max_global с combined; source остаётся #52. 0 NEW ★/LH.
    ("#53 E-track PRIORITY_TPG max_passes=4 (over #42)", "5b7cf58", {
        "bos": 5672, "fulfill-A": 7588, "fulfill-B": 22337, "fulfill-C": 7973,
        "iron": 15367, "maze-A":   93, "maze-B":      147, "orz":       1686,
        "rand-A": 8420, "room-A":  375, "room-B":      474,
    }),
    # #54 — main: planner.type EPIBTX_LNS → PEPIBTX_LNS + ALNS default-on (planning-33, PR #30) +
    # PriorityField PROGRAM default (planning-34, PR #31: warehouse-only, перекрёстки ×100, decay 0.5)
    # поверх per-map override #52 (orz → EPIBTX+SYNC+DHM off; bos/fulfill-C → EPIBTX, mode STEP).
    # 🏆 НОВЫЙ ФЛАГМАН: Total 224448 / 9.766 (eval) — рекорд tasks. 🏆🏆 2 NEW LH: bos 13057
    # (+61% vs #52 8095; прошлый max конкурента 12261) + fulfill-A 23467 (поле; прошлый max 23155).
    # iron 79532 (+3.1%, PEPIBTX_LNS+ALNS). 🚨 rand-A 13936 (−17% vs #52 16793, вне шума — подозрение
    # на PEPIBTX_LNS под 250ms-бюджетом, эхо #45). Конкурент вырос: fulfill-C 17441→≈18600,
    # maze-A→198, maze-B→256, room-B→≈1002, iron→≈91521. source=#54.
    ("#54 PEPIBTX_LNS+ALNS + PriorityField PROGRAM", "f2dee37", {
        "bos": 13057, "fulfill-A": 23467, "fulfill-B": 71779, "fulfill-C": 9988,
        "iron": 79532, "maze-A":   195, "maze-B":      236, "orz":      10462,
        "rand-A": 13936, "room-A":  891, "room-B":      905,
    }),
    # #55 — снятие трёх per-map override'ов (запрос юзера, 2026-07-04): fulfill-C (ab0b2f3),
    # bos (38a392a), orz (e032280) → все крупные карты на kDefaults-флагмане PEPIBTX_LNS+ALNS
    # STEP; в test_config_override осталась ТОЛЬКО SYNC_STEP-группа малых (tunnel/simple/rand/
    # maze/room). НЕ флагман: Total 223558 / 9.571 (eval) — −890 tasks / −0.137 vs #54 (9.708 на
    # общих max). 🚨 orz 8295 (−21% vs #54 10462, −31% к LH #25 12015; −0.181 score) — риск
    # снятия orz-override РЕАЛИЗОВАЛСЯ (локальная 2×2 предсказала: флагман 5681 vs override
    # 6303). 🏆🏆 bos 13820 (+5.8% — флагман на bos ЛУЧШЕ plain-override, снятие подтверждено) +
    # fulfill-A 23539 — оба NEW LH-рекорды. fulfill-C 9768 (−2.2% — локальный +8.8% не
    # перенёсся, в пределах шума крупных карт). source=#55.
    ("#55 override-снятие orz/bos/fulfill-C → флагман", "e032280", {
        "bos": 13820, "fulfill-A": 23539, "fulfill-B": 72097, "fulfill-C": 9768,
        "iron": 79957, "maze-A":   191, "maze-B":      229, "orz":       8295,
        "rand-A": 13826, "room-A":  931, "room-B":      905,
    }),
    # #56 — Merge guidance-3/orz-lane-median-weights (e5e8728, 2026-07-06). Два прод-значимых
    # дефолт-флипа поверх #55: (1) orz lane-GG danger554 oneway100 — заменён
    # solution/guidance_graphs/orz900d.txt, авто-грузится под kDefaults (d7f020f6; локально
    # 8517 vs старый программный ~4210); (2) DHM default-on на CITY/bos λ=20 (90d5cc8e +
    # рефактор dc5ec46f; локально bos +4.9..+5.9%). S-track fleet-throttle под флагом
    # strack_submit (default-off) + метрики — инертны. 🏆 НОВЫЙ ФЛАГМАН: Total 235903 / 9.809
    # (eval) — рекорд tasks и score. 🏆🏆 2 NEW LH-рекорда: orz 20899 (+152% vs #55 8295,
    # +74% над старым max #25 12015 — lane-GG прорыв) + bos 14243 (+3.1% vs #55 13820, DHM
    # CITY). 🚨 rand-A 12999 (−6.0% vs #55, −29% к LH #49 — кровотечение продолжается).
    # Конкурент вырос только на room-B 1002→≈1013. source=#56.
    ("#56 orz lane-GG danger554 + DHM CITY/bos", "e5e8728", {
        "bos": 14243, "fulfill-A": 23442, "fulfill-B": 72308, "fulfill-C": 9766,
        "iron": 80028, "maze-A":   193, "maze-B":      235, "orz":      20899,
        "rand-A": 12999, "room-A":  871, "room-B":      919,
    }),
    # #57 — S-track сабмит (scheduling-19, ab53fef, 2026-07-06): kDefaults.track = SCHEDULER.
    # НЕ combined-флагман. Пересобрано на track-mode механизме (main 039bb4f7): одно поле
    # kDefaults.track вместо 4 ручных флипов (planner/mode/GG/executor + strack_submit).
    # apply_track_profile переводит связку в S-track: stock planner/executor (сервер форсит),
    # наш scheduler TOPK BACKGROUND+reassign + per-map fleet-throttle. Combined-стек (#56)
    # НЕ затронут (combined = Track::COMBINED). На S-track-леадборде Total 88678 / 5.107 (eval;
    # тот же combined max_global — bos 7689/0.54→14243 и т.д.). ПОЗАДИ S-track-конкурента.
    # Все tasks < текущих max → 0 NEW ★/LH, source current_max остаётся #56. ⚠ iron/orz
    # [Invalid Schedules] (не катастрофа: iron 19332, orz 5722 — просто stock-planner-профиль).
    ("#57 S-track submit kDefaults.track=SCHEDULER", "ab53fef", {
        "bos": 7689, "fulfill-A": 12285, "fulfill-B": 24952, "fulfill-C": 8559,
        "iron": 19332, "maze-A":   143, "maze-B":      168, "orz":       5722,
        "rand-A": 8929, "room-A":   358, "room-B":      541,
    }),
    # #58 — S-track сабмит (scheduling-20, 2986fc3, 2026-07-06): throttle −5пп на всех 7
    # троттл-картах (active_nearest_fraction −0.05: bos 0.85, fulfill-A 0.45, fulfill-B/C 0.60,
    # iron/rand 0.55, orz 0.30) поверх #57. НЕ combined-флагман (track=SCHEDULER; main держит
    # COMBINED). Total 87406 / 5.167 (eval) — −1272 tasks vs #57, но score +0.060 (карты с
    # высоким max выиграли: bos +571, iron +467, fulfill-C +309, maze-B +35; проиграл rand-A
    # −1372). ⚠ Обрывов НЕТ (предсказанные gridlock'и не сработали): fulfill-A выжил (11613,
    # −5.5% не −89%), fulfill-C +3.6%. Вывод: −5пп троттлинг помог S-track (5.107→5.167), gap к
    # конкуренту 5.847 сузился −0.74→−0.68. ⚠ [Invalid Schedules] прибавились на fulfill-A/maze-B
    # (+iron/orz как в #57). Все tasks < текущих max → 0 NEW ★/LH, source current_max = #56.
    ("#58 S-track throttle −5пп (active_nearest_fraction −0.05)", "2986fc3", {
        "bos": 8260, "fulfill-A": 11613, "fulfill-B": 24355, "fulfill-C": 8868,
        "iron": 19799, "maze-A":   142, "maze-B":      203, "orz":       5733,
        "rand-A": 7557, "room-A":   394, "room-B":      482,
    }),
    # #59 — S-track сабмит (scheduling-20, 3e262fe, 2026-07-06): UNIFORM throttle
    # active_nearest_fraction=0.9 на ВСЕХ 11 картах (база kDefaults + все 7 per-map = 0.9),
    # track=SCHEDULER. Первая точка свипа единого F (0.9→0.1). НЕ combined-флагман.
    # Total 81211 / 4.927 (eval) — ХУЖЕ per-map #58 (5.167) и #57 (5.107) на 0.18–0.24:
    # единый 0.9 недотроттливает карты, которым нужен тяжёлый throttle — orz 3981 (vs #58
    # 5733 при orz=0.30) и fulfill-C 5377 (vs 8868 при 0.60) проседают. bos/rand/iron ≈
    # per-map. Разброс оптимальных F по картам большой (orz 0.3 ↔ bos 0.9) → единый F вряд
    # ли побьёт per-map. Свип — readme/scheduler/strack_uniform_throttle_sweep.md. Все tasks
    # < текущих max → 0 NEW ★/LH, source current_max = #56. ⚠ [Invalid Schedules] iron/maze-B.
    ("#59 S-track uniform throttle F=0.9 (все карты)", "3e262fe", {
        "bos": 8174, "fulfill-A": 10649, "fulfill-B": 23677, "fulfill-C": 5377,
        "iron": 19844, "maze-A":   131, "maze-B":      215, "orz":       3981,
        "rand-A": 8234, "room-A":   372, "room-B":      557,
    }),
    # #60 — S-track сабмит (scheduling-20, 466f321, 2026-07-06): UNIFORM throttle
    # active_nearest_fraction=0.8 на ВСЕХ картах, track=SCHEDULER. 2-я точка свипа единого F.
    # Total 88520 / 5.324 (eval) — 🏆 НАШ ЛУЧШИЙ S-track: +0.157 над per-map #58 (5.167),
    # +0.397 над uniform-0.9 #59 (4.927). ОПРОВЕРГАЕТ прогноз «uniform не побьёт per-map»:
    # #58 переtroттливал fulfill-B (0.8=26832 vs 0.60=24355, +10%) и rand-A (0.8=9369 vs
    # 0.55=7557, +24%) — единый 0.8 их не душит. Цена: orz 4000 (хочет ~0.3, при 0.8 почти не
    # троттлится) и fulfill-C 7337 остаются низкими, но выигрыш warehouse/rand перевешивает.
    # Свип — readme/scheduler/strack_uniform_throttle_sweep.md. Все tasks < max → 0 NEW ★/LH,
    # source #56. ⚠ [Invalid Schedules] fulfill-A/iron/maze-B/orz.
    ("#60 S-track uniform throttle F=0.8 (все карты)", "466f321", {
        "bos": 7914, "fulfill-A": 11901, "fulfill-B": 26832, "fulfill-C": 7337,
        "iron": 19791, "maze-A":   153, "maze-B":      202, "orz":       4000,
        "rand-A": 9369, "room-A":   446, "room-B":      575,
    }),
    # #61 — S-track сабмит (scheduling-20, 7d3fb36, 2026-07-06): UNIFORM throttle
    # active_nearest_fraction=0.7 на ВСЕХ картах, track=SCHEDULER. 3-я точка свипа единого F.
    # Total 88208 / 5.136 (eval) — НИЖЕ пика 0.8 (#60 5.324) на −0.188. Кривая свипа: 0.9=4.927
    # < 0.8=5.324 > 0.7=5.136 → ПИК на F=0.8. Спад 0.8→0.7 = rand-A 9369→7681 (−18%, open-random
    # хочет высокий F, при 0.7 переtroттлен) + fulfill-B/iron/room чуть вниз; fulfill-C 7337→8551
    # и fulfill-A 11901→12390 подросли (хотят больше throttle), но не компенсируют. orz 4258 (мед-
    # ленно растёт, всё ещё низко). Свип — readme/scheduler/strack_uniform_throttle_sweep.md.
    # Все tasks < max → 0 NEW ★/LH, source #56. ⚠ [Invalid Schedules] fulfill-A/iron/maze-B/orz.
    ("#61 S-track uniform throttle F=0.7 (все карты)", "7d3fb36", {
        "bos": 8055, "fulfill-A": 12390, "fulfill-B": 26436, "fulfill-C": 8551,
        "iron": 19573, "maze-A":   142, "maze-B":      190, "orz":       4258,
        "rand-A": 7681, "room-A":   380, "room-B":      552,
    }),
    # #62 — S-track сабмит (scheduling-20, bf285e1, 2026-07-06): UNIFORM throttle
    # active_nearest_fraction=0.6 на ВСЕХ картах, track=SCHEDULER. 4-я точка свипа единого F.
    # Total 86219 / 5.161 (eval) — чуть выше 0.7 (#61 5.136), но ниже пика 0.8 (#60 5.324) на −0.163.
    # Кривая: 0.9=4.927 < 0.8=5.324 > 0.7=5.136 < 0.6=5.161 (0.6≈0.7, лёгкий локальный подъём:
    # fulfill-A 12604/fulfill-C 8960 растут, orz 4381; но bos 7597/fulfill-B 24069/rand-A/iron
    # падают). ПИК остаётся 0.8. Свип — readme/scheduler/strack_uniform_throttle_sweep.md.
    # Все tasks < max → 0 NEW ★/LH, source #56. ⚠ [Invalid Schedules] iron/maze-A/maze-B/orz.
    ("#62 S-track uniform throttle F=0.6 (все карты)", "bf285e1", {
        "bos": 7597, "fulfill-A": 12604, "fulfill-B": 24069, "fulfill-C": 8960,
        "iron": 18966, "maze-A":   132, "maze-B":      193, "orz":       4381,
        "rand-A": 8323, "room-A":   412, "room-B":      582,
    }),
    # #63 — combined-флагман (planning-*, a130391, 2026-07-08): AgentPriority history-boost
    # (delay/LET/stuck, default-off, knobs LORR_EPIBTX_AP_*_LAMBDA все 0) + simple/tunnel
    # SYNC_STEP depth=4 override (эти карты в тест-системе ОТСУТСТВУЮТ). Заявлено: все eval-
    # карты (maze-A/B, room-A/B, rand, fulfill, iron, orz, bos) БАЙТ-В-БАЙТ #56. 🏆 НОВЫЙ
    # ФЛАГМАН: Total 240556 / 9.974 (eval) — рекорд tasks и score (> #56 235903 / 9.809).
    # 🏆 rand-A 19705 / 1.000 NEW LH-рекорд (побил #49 18427 — восстановление после
    # −29%-провала #54-#56; на byte-identical коде = run-to-run noise, #56 rand-A 12999 был
    # неудачным низким прогоном). orz 18883 (шум, наш #56 LH 20899 держится), bos 14090 (шум,
    # #56 LH 14243), iron 80123, остальные ≈#56. 🚨 КОНКУРЕНТ ВЫРОС: fulfill-C 18600→≈19272
    # (0.511), iron 91521→≈92095 (0.870) — старые сабмиты просели ретроспективно на этих
    # картах. source=#63.
    ("#63 AgentPriority history-boost + simple/tunnel SYNC-d4", "a130391", {
        "bos": 14090, "fulfill-A": 23496, "fulfill-B": 72172, "fulfill-C": 9848,
        "iron": 80123, "maze-A":   192, "maze-B":      227, "orz":      18883,
        "rand-A": 19705, "room-A":   887, "room-B":      933,
    }),
    # #64 — S-track сабмит (scheduling-20, 6755e31, 2026-07-06 отправлен позже, после #63):
    # UNIFORM throttle active_nearest_fraction=0.5 на ВСЕХ картах, track=SCHEDULER. 5-я точка
    # свипа единого F (продолжение #59-#62; #63 = combined-флагман между ними). Total 83352 /
    # 4.943 (eval, против НОВОГО #63-max — rand-A/fulfill-C/iron подросли). Падение ускорилось vs
    # 0.6 (#62 5.161): bos 6919/fulfill-B 21624/rand-A 7003 рушатся (переtroттлены). Кривая свипа
    # (eval): 0.9=4.927 < 0.8=5.324 > 0.7=5.136 ≲ 0.6=5.161 > 0.5=4.943 → ПИК на 0.8 подтверждён.
    # fulfill-A 12172 (<0.6=12604) и fulfill-C 8979 (≈0.6=8960) ПЕРЕСТАЛИ расти → их оптимум ≈0.6.
    # orz 5145 (медленно растёт, всё ещё <<9915). Свип — readme/scheduler/strack_uniform_throttle_
    # sweep.md. Все tasks < max → 0 NEW ★/LH, source current_max = #63. ⚠ [Invalid Schedules]
    # iron/maze-B/orz/room-A.
    ("#64 S-track uniform throttle F=0.5 (все карты)", "6755e31", {
        "bos": 6919, "fulfill-A": 12172, "fulfill-B": 21624, "fulfill-C": 8979,
        "iron": 20159, "maze-A":   127, "maze-B":      165, "orz":       5145,
        "rand-A": 7003, "room-A":   399, "room-B":      660,
    }),
    # #65 — S-track сабмит (scheduling-20, df3bfdc, 2026-07-06 отправлен позже): UNIFORM throttle
    # active_nearest_fraction=0.4 на ВСЕХ картах, track=SCHEDULER. 6-я точка свипа единого F.
    # Total 77292 / 4.708 (eval, #63-max) — падение продолжается vs 0.5 (#64 4.943). Кривая
    # (#63-базис): 0.9=4.897<0.8=5.291>0.7=5.109≲0.6=5.131>0.5=4.943>0.4=4.708 → монотонный спад
    # ниже пика 0.8, свип вниз ИСЧЕРПАН. Спад 0.5→0.4: bos 6612/fulfill-B 18569/rand-A 6220 рушатся
    # (сильно переtroттлены). НО orz 5884 — МАКСИМУМ за весь uniform-свип (даже > per-map 5733@0.3;
    # orz хочет тяжёлый throttle 0.3-0.4). fulfill-C 8614 (плато). Свип — readme/scheduler/
    # strack_uniform_throttle_sweep.md. Все tasks < max → 0 NEW ★/LH, source #63. ⚠ [Invalid
    # Schedules] iron/maze-B/room-B.
    ("#65 S-track uniform throttle F=0.4 (все карты)", "df3bfdc", {
        "bos": 6612, "fulfill-A": 10947, "fulfill-B": 18569, "fulfill-C": 8614,
        "iron": 19065, "maze-A":   112, "maze-B":      146, "orz":       5884,
        "rand-A": 6220, "room-A":   440, "room-B":      683,
    }),
    # #66 — S-track сабмит (scheduling-20, 0f8aa29, 2026-07-06 отправлен позже): UNIFORM throttle
    # active_nearest_fraction=0.3 на ВСЕХ картах, track=SCHEDULER. 7-я точка свипа единого F.
    # Total 70869 / 4.155 (eval, #63-max) — обвал продолжается vs 0.4 (#65 4.708). Кривая
    # (#63-базис): ...>0.5=4.943>0.4=4.708>0.3=4.155 → монотонный спад, свип единого F ЗАКРЫТ.
    # Всё рушится (bos 6056/fulfill-B 15663/rand-A 4909/maze). 🔑 orz 5736 < 0.4=5884 → ORZ ПИКУЕТ
    # НА 0.4 (не ниже): пройден максимум orz-троттла ~5884@0.4. Свип — readme/scheduler/
    # strack_uniform_throttle_sweep.md. Все tasks < max → 0 NEW ★/LH, source #63. ⚠ [Invalid
    # Schedules] iron/maze-B/orz.
    ("#66 S-track uniform throttle F=0.3 (все карты)", "0f8aa29", {
        "bos": 6056, "fulfill-A": 9785, "fulfill-B": 15663, "fulfill-C": 7751,
        "iron": 19765, "maze-A":    98, "maze-B":      118, "orz":       5736,
        "rand-A": 4909, "room-A":   432, "room-B":      556,
    }),
    # #67 — combined-флагман (85c36a8, 2026-07-08): PriorityField зонный TEE=100 дефолтом
    # (решение юзера). Поле fulfill = 1860 перекрёстков + 317 зонных T-junction (вес 100). Dev
    # 2 прогона = шум, финал за eval. 🏆 НОВЫЙ ФЛАГМАН: Total 240933 / 10.030 (eval) — впервые
    # ПЕРЕШАГНУЛИ 10.0, рекорд tasks и score (> #63 240556 / 9.974). 🏆🏆 2 NEW LH-рекорда:
    # bos 14641 (+2.8% vs #56 14243) + rand-A 19916 (+1.1% vs #63 19705). warehouse ≈ шум
    # (fulfill-A 23288 −0.9%, fulfill-B 72527 +0.5%, fulfill-C 9909 +0.6% — «dev=шум»
    # подтвердилось). orz 18494 (шум, #56 LH 20899 держится) ⚠ [Invalid Schedules] в этом
    # прогоне. iron 79880, остальные ≈#63. source=#67.
    ("#67 PriorityField зонный TEE=100 дефолтом", "85c36a8", {
        "bos": 14641, "fulfill-A": 23288, "fulfill-B": 72527, "fulfill-C": 9909,
        "iron": 79880, "maze-A":   192, "maze-B":      236, "orz":      18494,
        "rand-A": 19916, "room-A":   943, "room-B":      907,
    }),
    # #68 — combined-флагман (1945bdc, 2026-07-10, merge planning-40): GoalRows HM iron + user-GG.
    # 🏆🏆 IRON BREAKTHROUGH: iron 132433 / 1.000 — ВПЕРВЫЕ ЗАБРАЛИ iron LH у конкурента (был
    # ≈92095), +65.8% над нашим прежним best #47 81835, +43.8% над #67 79880. GoalRows-HM
    # (эвристика на строки целей) + user-GG (руками нарисованный guidance-граф) сняли iron-затык
    # 10K агентов. 🏆 bos 14752 / 1.000 NEW LH-рекорд (+0.8% vs #67 14641). Total 293132 / 10.022
    # (eval) — рекорд tasks (+52199, +21.7% vs #67), но score ≈#67 (iron +0.133 съеден room-A
    # −0.148 [шум-ролл малой карты 943→803; user-GG-утечка опровергнута по коду
    # 2026-07-13, см. 68-*.md п.4] + rand/orz/maze шум). 🚨 iron-max
    # 92095→132433 РЕТРОСПЕКТИВНО обрушил iron-score всех старых сабмитов (#67 iron 0.867→0.603,
    # total 10.030→≈9.76). rand-A 19878 (шум, #67 LH 19916 держится), orz 18099 ⚠ [Invalid
    # Schedules]. source=#68.
    ("#68 GoalRows HM iron + user-GG (merge planning-40)", "1945bdc", {
        "bos": 14752, "fulfill-A": 23260, "fulfill-B": 72590, "fulfill-C": 9968,
        "iron": 132433, "maze-A":  197, "maze-B":      233, "orz":      18099,
        "rand-A": 19878, "room-A":   803, "room-B":      919,
    }),
    # #69 — combined-сабмит (eab7fd9, 2026-07-10): topk source_weight 5→1 на ВСЕХ треках
    # (kDefaults topk_hungarian_greedy.source_weight 5→1 покрывает combined/executor + сняты
    # per-map override'ы fulfill-A/B=1, fulfill-C=2 в strack_scheduler_override). 🚨 РЕГРЕССИЯ vs
    # флагман #68 (10.023): Total 286136 / 9.909 (eval) — −6996 tasks / −0.114 score, 0 LH (всё
    # просело ниже наших #68-рекордов). sw=1 = конфиг #51 (там rand-A −20%); подтверждено: sw=1
    # хуже sw=5 по всем крупным — iron 128685 (−2.8%), fulfill-B 70463 (−2.9%), bos 14123 (−4.3%),
    # fulfill-A/C/rand/room тоже вниз. НЕ флагман (#68 sw=5 остаётся). source current_max = #68
    # (регресс, НИ ОДИН max не двигает). ⚠ orz 18515 [Invalid Schedules]. 0 NEW ★/LH.
    ("#69 topk source_weight=1 на всех треках", "eab7fd9", {
        "bos": 14123, "fulfill-A": 23074, "fulfill-B": 70463, "fulfill-C": 9440,
        "iron": 128685, "maze-A":  195, "maze-B":      234, "orz":      18515,
        "rand-A": 19668, "room-A":   822, "room-B":      917,
    }),
    # #70 — S-track сабмит (910902ef, throttle-гибрид + spread orz + rebuild_dp 300ms). НЕ в этой
    # combined-таблице (scored на S-track-леадборде, делит combined max). Разбор — 70-*.md.
    # #71 — combined-сабмит (58680ad, 2026-07-12): kDefaults.planner.type PEPIBTX_LNS → EPIBTX
    # (plain single-thread, mode STEP; запрос юзера — быстрый EPIBTX-база под flip-эксперименты).
    # НЕ флагман: Total 263766 / 9.356 (eval) — заметно ниже #68 (10.023) и #69 (9.909), потому что
    # plain EPIBTX (без портфеля/LNS) просаживает крупные карты vs GoalRows-флагман: iron 123184
    # (vs #68 132433, −7%), bos 13507 (−8.4%), rand-A 14601 (−26%), fulfill-B 59860 (−18%). ЛИДИРУЕТ
    # 0 карт (всё ниже наших LH/конкурента) → НИ ОДИН max не двигает, source current_max остаётся
    # #68. Скор-basis: implied max каждой карты совпал с #68-леадбордом (bos 14746≈14752, iron
    # 132456≈132433, orz 20894≈20899, fulfill-C 19279≈pin 19272 …) — ЛИДЕРБОРД СТАБИЛЕН, конкурент
    # не рос. Назначение — дешёвый быстрый EPIBTX-базис для последующих EPIBTX-сабмитов (flip
    # SYNC_STEP/STEP и т.п.). ⚠ [Invalid Actions] по всем + [Invalid Schedules] на fulfill-A/orz.
    ("#71 EPIBTX plain single-thread STEP (kDefaults PEPIBTX_LNS→EPIBTX)", "58680ad", {
        "bos": 13507, "fulfill-A": 21713, "fulfill-B": 59860, "fulfill-C": 9678,
        "iron": 123184, "maze-A":  185, "maze-B":      230, "orz":      19055,
        "rand-A": 14601, "room-A":   868, "room-B":      885,
    }),
    # #72 — FLIP-эксперимент SYNC_STEP/STEP per-map (09bb950b, planning-43, поверх #71 EPIBTX-базы):
    # малые SYNC→STEP, крупные STEP→SYNC (rand +сброс d4→d3). ТОТАЛЬНЫЙ РЕГРЕСС: Total 95851 / 7.199
    # (eval) — −167915 tasks / −2.16 vs #71, потому что SYNC КАТАСТРОФИЧЕН на больших: iron 2678
    # (−97.8% vs #71 123184 — SYNC не решает iron-масштаб в бюджете), fulfill-B 24239 (−59.5%),
    # fulfill-A 11687 (−46.2%), rand-A 12270 (−16%, +d3), bos −4.2%, orz −2.5%; малые SYNC→STEP
    # чуть вниз (maze-B −10.9%, room-B −4.4%). 🟢 НО ГЛАВНОЕ: **fulfill-C 9678→11368 (+17.5%) —
    # ЕДИНСТВЕННАЯ карта, где SYNC ВЫИГРАЛ на eval**, подтверждает исторический паттерн (#31 STEP
    # 6248 → #32 SYNC 11820 = +89%) и ОПРОВЕРГАЕТ локальный вывод «SYNC мёртв» (local delay слишком
    # мягкий; на eval-жёстком delay SYNC delay-робастнее STEP на fulfill-C). Score fulfill-C
    # 0.502→0.511 (tasks +17.5% съедены конкурентским max 19272→22235 +15.4%). ЛИДИРУЕТ 0 карт →
    # max не двигает. Вывод: SYNC — per-map рычаг ТОЛЬКО для fulfill-C, не глобально. ⚠ [Invalid
    # Actions] по всем + [Invalid Schedules] на fulfill-A/iron/orz.
    ("#72 FLIP SYNC_STEP/STEP per-map (planning-43; SYNC только fulfill-C помог)", "09bb950b", {
        "bos": 12934, "fulfill-A": 11687, "fulfill-B": 24239, "fulfill-C": 11368,
        "iron": 2678, "maze-A":    182, "maze-B":      205, "orz":      18583,
        "rand-A": 12270, "room-A":   859, "room-B":      846,
    }),
    # #73 — combined-сабмит (7cb734f7, 2026-07-13, merge planning-45 «revert SYNC flip»): откат
    # #72-flip к флагманским режимам (крупные STEP, малые SYNC_STEP; rand STEP+d4) на #71
    # EPIBTX-plain-базе + два новых дефолта поверх: predict_delay_prefix −1→−3 (fc274dfc,
    # data-driven позиция delayed-агента в STEP-предикте, ставка [SHIP fulfill-C]) + reassign
    # switch-margin=5 на WAREHOUSE (65afeb90, anti-thrash, гейт get_map_type()==WAREHOUSE).
    # Total 265472 / 9.295 — +1706 tasks / +0.005 vs #71 (263766 / 9.290), НЕ флагман (#68 9.954).
    # Чистый predict-fix A/B на не-warehouse STEP-картах: iron 126999 (+3.1%), bos 13828 (+2.4%),
    # orz 19171 (+0.6%, наш 2-й orz-результат после LH #56), rand-A 14700 (+0.7%). Малые
    # SYNC-карты БАЙТ-В-БАЙТ #71 → числа идентичны (185/230/868/885 — eval детерминирован при
    # идентичном конфиге). 🚨 fulfill-A 20989 / fulfill-B 57882 — оба −3.3% (там predict-fix и
    # switch-margin вместе, вклад не разделить; локальный switch-margin +3.5% НЕ перенёсся).
    # Цель predict-fix — fulfill-C: 9735 (+0.6% vs #71 — В ШУМЕ, ставка не сыграла). ЛИДЕРБОРД
    # СТАБИЛЕН (implied max всех карт = текущие пины) → 0 NEW ★/LH, max не двигает, source=#73
    # (свежий датапойнт). ⚠ [Invalid Actions] по всем + [Invalid Schedules] на orz.
    ("#73 revert SYNC-flip → флагман STEP + predict-fix −3 (planning-45)", "7cb734f7", {
        "bos": 13828, "fulfill-A": 20989, "fulfill-B": 57882, "fulfill-C": 9735,
        "iron": 126999, "maze-A":  185, "maze-B":      230, "orz":      19171,
        "rand-A": 14700, "room-A":   868, "room-B":      885,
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
    # Monotonic floors. Источник #68 (1945bdc, 2026-07-10): 🏆🏆 iron ЗАБРАН У КОНКУРЕНТА —
    # #68 132433/1.000, iron теперь НАШ LH (защита-1 даёт 132433, старый competitor-pin 92095
    # устарел как floor). fulfill-C 9968/0.517→19281 ≈ pin 19272 (в интервале округления, НЕ
    # бампим). bos СТАЛ НАШИМ LH (#68 14752/1.000). fulfill-A/fulfill-B/orz/rand-A/room-A — наши
    # LH (защита-1 покрывает). room-B implied 919/0.907→1013 работает сам.
    "bos":       12261,  # устаревший floor (защита-1 даёт 14752 — #68 🏆; #67 14641)
    "fulfill-A": 23155,  # конкурентный max до нашего LH (защита-1 даёт 23539 — #55 🏆)
    "fulfill-C": 22235,  # 🆕 2026-07-12 КОНКУРЕНТ УЛУЧШИЛ 19272→22235 (+2963, +15.4%; leaderboard-снимок juzer'а); наш best #28 13215 (0.594)
    "iron":      92095,  # устаревший competitor-floor (🏆🏆 iron ЗАБРАН: защита-1 даёт 132433 — #68 LH; наш прежний best #47 81835)
    "room-B":      995,  # устаревший floor (#68 919/0.907 implied 1013 выше — pin неактивен; наш best #50 916)
}

# Самый свежий датапойнт лидерборда (наш resubmit ИЛИ публичная посылка
# конкурента). Эти score'ы отражают текущий лидерборд (max_global по каждой
# карте) и являются единственным источником истины для current_max.
#
# Чтобы получить эти числа: либо пересабмитить старый известный коммит
# (resubmit), либо взять свежие score'ы из публичной посылки конкурента
# (S-track / E-track). Score формула одинакова: tasks/max_global.
#
# Источник 2026-07-13: наш сабмит #73 "revert SYNC-flip → флагман STEP + predict-fix" (7cb734f7).
# ЛИДЕРБОРД СТАБИЛЕН: implied max каждой карты совпал с текущими пинами/LH в пределах округления
# (bos 13828/0.937→14758≈14752 #68 LH; fulfill-A 20989/0.892→23530≈23539 #55 LH; fulfill-B
# 57882/0.796→72716≈72729 #48 LH; fulfill-C 9735/0.438→22226≈pin 22235; iron 126999/0.959→
# 132429≈132433 #68 LH; maze-A 185/0.934→198 ✓; maze-B 230/0.898→256 ✓; orz 19171/0.917→
# 20906≈20899 #56 LH; rand-A 14700/0.738→19919≈19916 #67 LH; room-A 868/0.912→952 ✓; room-B
# 885/0.874→1013 ✓) — конкурент не рос, current_max НЕ изменился vs #68/fulfill-C-апдейта.
#
# Держим LH: **bos #68, iron #68, fulfill-A #55, fulfill-B #48, orz #56, rand-A #67, room-A #45
# = 7 LH** (fulfill-C, maze-A/B, room-B у конкурента). Наши-LH карты — SENTINEL (implied = шум
# округления над нашими LH-tasks, НЕ бампим — мы лидеры через свои сабмиты); конкурентные карты
# берём по score #73 (implied = текущие max, ничего не двигают).
LATEST_RESUBMIT_LABEL = "#73 revert SYNC-flip → флагман STEP + predict-fix (planning-45) 2026-07-13"
LATEST_RESUBMIT_SHA   = "7cb734f7"
LATEST_RESUBMIT_TASKS = {
    "bos":       13828,     # SENTINEL → 14752 (#68 LH; 13828/14752=0.937 = eval ✓)
    "fulfill-A": 20989,     # SENTINEL → 23539 (#55 LH; 20989/23539=0.892 = eval ✓)
    "fulfill-B": 57882,     # SENTINEL → 72729 (#48 LH; 57882/72729=0.796 = eval ✓)
    "fulfill-C": 9735,      # 0.438 → implied 22226 ≈ pin 22235 (округление; конкурент не рос)
    "iron":      126999,    # SENTINEL → 132433 (#68 LH; 126999/132433=0.959 = eval ✓)
    "maze-A":    185,       # 0.934 → max≈198 (конкурент; наш best #68 197)
    "maze-B":    230,       # 0.898 → max=256 (конкурент; наш best #50/#52 237)
    "orz":       19171,     # SENTINEL → 20899 (#56 LH; 19171/20899=0.917 = eval ✓)
    "rand-A":    14700,     # SENTINEL → 19916 (#67 LH; 14700/19916=0.738 = eval ✓)
    "room-A":    868,       # SENTINEL → 952 (#45 LH; 868/952=0.912 = eval ✓)
    "room-B":    885,       # 0.874 → max≈1013 (конкурент; наш best #63 933)
}
LATEST_RESUBMIT_SCORES = {
    # карта: score #73 "revert SYNC-flip → флагман STEP + predict-fix" 2026-07-13 → max = round(tasks/score).
    "bos":       0.0,     # SENTINEL → 14752 (#68 LH; implied 14758 = округление, НЕ бампим)
    "fulfill-A": 0.0,     # SENTINEL → 23539 (#55 LH; implied 23530 < LH)
    "fulfill-B": 0.0,     # SENTINEL → 72729 (#48 LH; implied 72716 < LH)
    "fulfill-C": 0.438,   # implied 22226 < pin 22235 (округление; pin держит max)
    "iron":      0.0,     # SENTINEL → 132433 (#68 LH; implied 132429 < LH)
    "maze-A":    0.934,   # 185 / 0.934 → 198 (= текущий max, конкурент не рос)
    "maze-B":    0.898,   # 230 / 0.898 → 256 (= текущий max)
    "orz":       0.0,     # SENTINEL → 20899 (#56 LH; implied 20906 = округление, НЕ бампим)
    "rand-A":    0.0,     # SENTINEL → 19916 (#67 LH; implied 19919 = округление, НЕ бампим)
    "room-A":    0.0,     # SENTINEL → 952 (#45 LH; implied 951.75→952 ✓)
    "room-B":    0.874,   # 885 / 0.874 → ≈1013 (= текущий max)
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
    "#53 E-track PT max_passes=4 `5b7cf58`",
    "#54 PEPIBTX_LNS+ALNS+PriorityField `f2dee37`",
    "#55 orz/bos/fulfill-C→флагман `e032280`",
    "#56 orz lane-GG + DHM bos `e5e8728`",
    "#57 S-track track=SCHEDULER `ab53fef`",
    "#58 S-track throttle −5пп `2986fc3`",
    "#59 S-track uniform F=0.9 `3e262fe`",
    "#60 S-track uniform F=0.8 `466f321`",
    "#61 S-track uniform F=0.7 `7d3fb36`",
    "#62 S-track uniform F=0.6 `bf285e1`",
    "#63 AgentPriority history-boost `a130391`",
    "#64 S-track uniform F=0.5 `6755e31`",
    "#65 S-track uniform F=0.4 `df3bfdc`",
    "#66 S-track uniform F=0.3 `0f8aa29`",
    "#67 PriorityField зонный TEE=100 `85c36a8`",
    "#68 GoalRows HM iron + user-GG `1945bdc` 🏆iron",
    "#69 topk source_weight=1 `eab7fd9` 🚨регресс",
    "#71 EPIBTX plain STEP `58680ad`",
    "#72 FLIP SYNC/STEP `09bb950b` 🚨регресс",
    "#73 revert flip + predict-fix `7cb734f7`",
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
