# Per-map 実装計画 総合版 (2026-07-03)

出典: 全 6 提出（d5ee15e 6/30 → 85b9bae 7/3）の per-map 軌跡 + 3 計画書（SMALLMAP/GGO-lite v2/S1）
+ 本日までの全 A/B。実装は未着手 — 本書は優先順と gate の確定のみ。

## 0. 提出履歴から確定した横断事実
| 事実 | 根拠 | 帰結 |
|---|---|---|
| **maze-A/B・room-A は 6 提出で bit-identical**（121/152/382） | 軌跡表 | eval A/B が noise-free = アルゴリズム差がそのまま出る。改善は純粋に生成品質でしか得られない |
| **fulfill-A −5.7% / fulfill-B −6.5% の単調漸減** | 16,880→15,925 / 32,619→30,509（fulfill-inert のはずの区間） | 未帰属 regression。**bisect で ~3,000 tasks の無料回収候補** |
| **score は VB 成長で deflate する**（d4ced28: 当時 5.688 → 現表示 5.671） | 提出画面の再表示 | 静止 = 後退。他チームの VB 成長が速い map（fulfill-B/rand）ほど時間価値が高い |
| noise 帯: orz ±15% / bos ±4% / rand ±5% / fulfill ±3%（+漸減）/ iron(capped 時代) ±0.04% | 6 点系列 | gate の seeds 設計と「単発提出で判定しない」規律の定量根拠 |

## 1. 優先順（headroom × 被覆計画 × 実行順）
```
P0: fulfill 漸減 bisect（無料回収 ~3k tasks、SM2.5 の baseline 浄化を兼ねる）
P1: SM0→SM1→SM2（rand-A/room-A/maze = headroom #1・#2 + 決定的 map 群）
P2: SM2.5（fulfill 拡張 = headroom #3、NMS 0.998 の実証済み技術族）
P3: SM3（進捗整合 SA-LNS、相関 gate 前提）→ SM4（room MGGO-lite + cap 撤緩）
P4: orz/bos = GGO-lite G3（生成品質修復後）
P5: iron 残余（harvest-admission 逆仮説 / region-tile oracle / true-scale ladder=AWS A1/A2）
```

## 2. 全 11 instance 詳細（同一列での実装台帳）

| instance | 現状値 | noise 帯 | root cause | 担当計画 | gate | 注意点 |
|---|---:|---|---|---|---|---|
| rand-A | score 0.365 / VB 18,427 vs 6,727 | ±5% | 素 causalPIBT 相当で dense random の生成品質が崩壊。live FW は load-bearing | P1 SM0→SM1→SM2、勝てば P3 SM3 | @3000t seeds 8→12→24、ship は 24→48→96。+10% 級または CI 勝ち | pure-static guidance は負の事前分布。FW 残置 or blend で測る |
| room-A | score 0.401 / VB 952 | 6 提出 bit-identical | 1-wide door と cap=100 の駐機で生成品質と guidance が律速 | P1 SM1、P3/SM4 MGGO-lite + cap density curve | 決定的 dev で cap {100,200,400,uncap} @3000t、eval 構成差を最終確認 | idle_dwell は SM1 後に再測。生成品質前の場最適化は禁止 |
| room-B | score 0.645 / VB 1,002 | 低 noise 想定、A ほど bit-identical 未確定 | room-A と同じ door-local 律速だが headroom は小さい | P1/SM1 の非劣化確認、SM4 cap curve は A とセット | A/B 両方で非劣化、cap 曲線が 100 を超えて伸びること | hidden teamSize 差で A と反転し得るため、単独 ship 判定に使わない |
| fulfill-A | score 0.688 / VB 23,153 | ±3% + 単調漸減 | 未帰属 regression と corridor head-on。lanes/FW 資産は維持対象 | P0 bisect baseline 浄化、P2 SM2.5 | d5ee15e vs HEAD fulfill 2500 @3000t 12 seeds paired、SM2.5 は proxy 2500/dense 7500 CI 勝ち | lanes を guidance 入力に継承。DEFAULT-sched と fraction-cap は無改変 |
| fulfill-B | score 0.419 / VB 72,729 | ±3% + 単調漸減、VB 成長速い | 最大の fulfill headroom。NMS 0.998 実証済みの同技術族が刺さる可能性 | P0 bisect、P2 SM2.5 本命 | A と同じ paired bisect + dense 7500 gate。banked [Knobs] 不変ログ必須 | baseline が汚れたままでは SM2.5 効果を読まない |
| fulfill-C | score 0.545 / VB 18,608 | ±3%、A/B と質的差の疑い | Trzy 0.893 vs NMS 0.512。distance-based task 分布仮説 | P0 後に C 相当 proxy 追加、割当距離分布を比較 | C proxy で scheduler 距離分布と throughput が A/B 型から分離するか | A/B の結論を C に外挿しない |
| maze-A | score 0.611 / VB 198 | 6 提出 bit-identical | lacam_pibt の同一 tick vacate 強制で corridor head-on が詰まる | P1 SM0→SM1 の本命、SM2 へ接続 | micro wait 91%→≤40%、666-cell probe ~96 tasks、e2e LNS-on vs incumbent | 絶対 tasks は小さいが score 単価が高い。score でなく log fields を見る |
| maze-B | score 0.594 / VB 256 | 6 提出 bit-identical | maze-A と同じ corridor head-on。lanes/rot_rank は出荷済み | P1 SM1/SM2 の再現確認 | A と同じ 3 段 gate、ship seeds 24→48→96 | A だけの勝ちで一般化しない |
| orz | score 0.478 / VB 12,015 | ±15% | 大 map exact-table 域。単発提出では判定不能 | P4 GGO-lite G3、S1 後に再評価 | paired seeds を厚くし、orz/bos 両方が fail した時だけ GGO 全体 kill | lanes 手設計は refuted。GGO は別仮説として扱う |
| bos | score 0.554 / VB 12,254 | ±4% | 開放地形で guidance 方向/重みが未最適 | P4 GGO-lite G3、S1 後に追加寄与確認 | hold-out 24 seeds 以上で FW-online baseline 比 CI 勝ち | orz より noise は小さいが、単独で P4 全体を殺さない |
| iron | score 0.615 / VB 91,407 | capped 時代 ±0.04% | cap/ALT は出荷済み、残余は true-scale と harvest-admission 系 | P5 保守、AWS A1/A2 true-scale ladder と region-tile oracle | cap/ALT banner smoke + true-scale ladder。費用見合いで後回し | headroom は大きいが効率で rand/room/fulfill が先 |

## 2.1 各 map 補足

### rand-A（score 0.365、headroom 0.635 = 全 map 最大、VB 18,427 vs 我々 6,727）
- **経路**: 小 map（4,096 cells）。noise ±5%。turn_w は prod 実測で revert 済（帯無重複 −7.2%）
- **root cause 系**: NMS random-32 の序列がそのまま適用可能（PIBT 崩壊 → EPIBT +10x → SA-LNS +37-62%）。
  我々は素 causalPIBT 相当 = 崩壊側の構成
- **既知の制約**: rand は live FW 適応が load-bearing（S0a armZ: 凍結場は空場と同値、FW 喪失 = −4.9%）
  → SM2 の guidance 層は **FW を残す or blend** 構成で測る（pure-static arm は負の事前分布）
- **計画**: SM1（10% 障害物での head-on は maze より少ないが皆無でない）→ **SM2 が本命**（windowed
  探索 + 局所 guidance、w_Φ=20/w_Π=10/m=2 起点）→ SM3
- **gate**: dev A/B @3000t seeds 8→12→24（noise ±5% に対し +10% 級を要求）

### room-A / room-B（0.401 / 0.645、VB 952 / 1,002）
- **経路**: 小 map。**A は 6 提出 bit-identical = 決定的**。cap=100 で大半駐機中（4-seed 旧規律測定の松葉杖
  — NMS は同じ 42 個の 1-wide door で 2.35x）
- **計画**: SM1（door = 1-wide 廊下の head-on が構造的頻発 → deferred vacate の直接対象）→
  SM4（MGGO-lite 方向+重み最適化: 回転削減効果は MGGO が回転モデルで実証）+ **cap density-curve gate**
  （cap ∈ {100,200,400,uncap} @3000t — iron 1750→6000 の再現を狙う）
- **注意**: idle_dwell（never-move 対策、built・OFF）は SM1 後に再測（生成品質が変わると結論が変わる class）
- **gate**: 決定的 map なので dev では seeds 少なめで足りるが、eval との構成差に注意（teamSize hidden）

### fulfill-A / B / C（0.688 / 0.419 / 0.545、VB 23,153 / 72,729 / 18,608）
- **P0 = 漸減 regression bisect（最優先・全計画の前提）**: 6 提出で fA −5.7%/fB −6.5% 単調漸減。
  手順: dev で d5ee15e checkout build（別 worktree）vs HEAD、fulfill 2500 @3000t 12 seeds paired
  → 差が再現したら区間二分（d4ced28 / 0a6b614 / b011819 の 3 点で挟む）。再現しなければ eval-host
  トレンドと結論して closed（その記録も価値）
- **SM2.5**（SMALLMAP_PLAN 追記済み）: 小 map 経路の事実 + NMS 0.998。共存制約 = lanes 場を guidance
  入力に継承 / DEFAULT-sched / fraction-cap 無改変。1-wide 廊下主体 = SM1 の恩恵が最大の map class
- **fulfill-C 固有調査（空白地帯・安価）**: Trzy だけ 0.893（NMS 0.512 を圧倒）— C は A/B と質的に別
  instance（distance-based task 分布の仮説）。調査: C 相当の distance-based proxy を生成器に追加し、
  我々の scheduler（DEFAULT 経路）の割当距離分布を A/B/C 型で比較 → Trzy 系の何か（割当の距離重み？）
  が効く構造かを特定してから建てる
- **gate**: SM2.5 は proxy 2 種（2500/dense 7500）両方で CI 勝ち + banked 資産の log 不変検証

### maze-A / maze-B（0.611 / 0.594、VB 198 / 256）
- **経路**: 小 map・**完全決定的**。構成実測 67% fwd / 17% rot / 15% wait = travel+rotation bound。
  lanes(penalty=10) + rot_rank 出荷済み
- **root cause**: lacam_pibt の同一 tick vacate 強制（SMALLMAP §1、コード行確定済み）— LNS 再有効化の鍵
  は `LORR_LNS_INIT=pibt`（lns_gate.h:390-394 が A/B 用と明記）
- **計画**: **SM0→SM1 の本命 map**（廊下 head-on の密度が最大）。GATE-SM1 の 3 段（micro wait% 91→≤40 /
  666-cell probe ~96 tasks / e2e LNS-on vs incumbent）は SMALLMAP F5 版で確定済み
- **上限の見積もり**: VB 198/256 は小さい絶対数 — score 単価が高い（監査: room/maze は iron の 100-460 倍
  /task）ため、+30-60 tasks で score +0.15-0.25 級

### orz（0.478、VB 12,015）/ bos（0.554、VB 12,254）
- **経路**: 大 map。orz は exact tables 域（+10.4% 済）、noise ±15%（単発判定禁止）。bos ±4%
- **計画**: **GGO-lite G3**（方向+重みの offline 最適化 — MGGO の回転削減が bos の開放地形にも適合）。
  順序原則: SM1/SM2 の生成品質修復後（「飢餓/欠陥 planner に場を最適化しない」）。
  S1（op 決定層）が入れば両 map とも追加で寄与
- **反面教師の記録**: orz/bos lanes は refuted（手設計方向 guidance の限界）— GGO は「throughput 目的の
  探索」なので別仮説クラス（GGO plan v2 §0 の整合論理）

### iron（0.615、VB 91,407）— 当面は保守
- 出荷済み: cap 6000（+90%）+ ALT pin（+10.26%、init_full 修理済・banner 検証付き）
- 保留（優先度降格）: harvest-admission 逆仮説（AB3 −29% の裏面、log 検証で機構特定済み）/
  true-scale cap ladder & ALT 検証（AWS A1/A2、~$10）/ region-tile oracle（S1 と共通部品）
- VB 91k = 天井はまだ 1.6x 上にあるが、headroom 効率で rand/room/fulfill が先

## 3. 横断インフラ（どの map でもない、しかし全 map に効く）
- **agent 数階段 dispatch**（優勝 3 チーム全員の定石、Code-Archive 実証）: cap_requires_custom /
  fraction-cap で機構は実装済み — SM2+ の per-instance pin に流用
- **engagement banner の徹底**（今日 2 回の configure≠build 事故）: 新 knob は必ず「実 build 値」を
  banner に出し、A/B スクリプトが per-arm で採取する（m1_ladder2.sh の engage() が雛形）
- **提出前検証**: cmake 全 target + suite + [Knobs]/banner smoke（default_planner 上書き事故の再発防止）

## 4. 建てないもの（closed 軸、再訪禁止リスト）
共有型並列 SA（NMS 失敗報告）/ landmark 増強・subset（AB1/AB2 null）/ stuck-admission（AB3 −29%）/
凍結 FW 場（S0a 3 probe）/ predict_hold（−75%）/ scheduler 代替（MINCOST −11.5% 等）/
executor 書換（回収 ~4% 上限）/ 窓 score 最適化の refine（反相関 unit-proof + LLLG 追認）
