# rovnou 実装計画 V2（IMPLEMENTATION_PLAN_V2 — 総点検にもとづく全面改訂）

**位置づけ**: 本書は `rovnou/IMPLEMENTATION_PLAN.md`（以下 V1）を置き換える**正本**である。V1 は歴史記録として改変せず残す。V1 と本書が矛盾する場合は本書が正。

**継続して有効な V1 の節**（本書は再掲しない。参照のみ）:
- V1 §1.2–1.7: ディレクトリツリー / CMake 形状 / コアデータ構造 / インターフェース契約 / 決定論ポリシー / **憲法12条**（ただし憲法第8条のみ本書 §5.4 で改訂）
- V1 §2: テレメトリ・計測・ログ（T-0〜T-6）
- V1 §4.2–4.6: 決定論カタログ（SAFE/BANNED）/ 世代付き場 / GPU レーン / ビルド
- V1 §5.0: 測定の宗教、§5.3.3: 提出戦略、§5.4: テスト戦略（t-wada TDD、RED→GREEN）

**本書が置換する節**: V1 の中心テーゼ（§0・§1.0–1.1 の層モデル）、実行意味論の前提（§3.1.2 staged-queue 公理・§3.3–3.4）、並列化の対象（§4.1）、ゲート DAG（§5.1–5.2）、ノブ表（§6.1）、統一ゲート表（§6.2）。

**改訂の根拠**: 2026-07-10 総点検 — live 経路のコード監査（`src/MAPFPlanner.cpp:576` `run_rovnou_branch` 以下全経路）、branch 123 コミットの実測履歴、メモリ台帳、`results/` 最新成果物。本書の数値は**すべて実測**であり、出典（コミット / ログ / 台帳）を併記する。

**規律**: 暦日・工数は書かない。全ゲートに事前定義の kill criterion。判定は frozen-binary paired numTaskFinished + ログのメカニズム指標（スコア単独禁止）。全機能 env-gate default-OFF、incumbent（dp_fork）経路の byte-identical 維持。

---

## §0 テーゼの更新 — 何が間違っていて、何が正しかったか

### 0.1 V1 テーゼの実測判定

V1 テーゼ: 「supply-first の混雑平衡管理。throughput = K*×rate、binding constraint は guide-path 供給。K* コントローラで K を制御し、flow 分解供給で崩壊点を撤去する」

| V1 の主張 | 判定 | 証拠 |
|---|---|---|
| 供給崩壊は実在し観測可能 | **正** | orz 供給率 0.0885@budget2k / 0.357@20k / 1.0@200k（PR-1/2 配線後、dummy-goal 水増し 0.6545→0.424 修正済み） |
| K* 引き上げが取り分 | **死** | orz 5000t cap 掃引: rovnou は**全 cap で負け、cap を下げるほど単調悪化**（cap1200 −60.7 / 1000 −94.7 / 800 −140、勝ち 1/3→0/3→0/3、ノイズ±40）。K* コントローラ e2e KILL。`LORR_CAP` はスケジューラ knob で両レーン共通 |
| 供給が閉じればスコアが閉じる | **誤** | ギャップの実体は ①orientation（move% 48.4 vs 56.4 の全量）②混雑応答の不在（lanes/flow 移植で warehouse 13→57%、random 74→92.5% を実証済み）③Stage1 コミットメント不在（FWkept 70.6 vs 78–79） |
| exec は薄い裁定器として自前実装 | **建設不能** | 実 executor（default_planner/default_executor.cpp）は eval で pristine 上書き＝不可触。W を stage せず、実行開始できない staged action を削除し、逐次 TPG で head しか動かさない |
| within-tick racing はしない | **正** | 維持 |
| 測定が機能に先行 | **正** | 本総点検の根因（orientation / 実行契約 / lanes / flow）は全てこの規律が発見した。維持 |

### 0.2 V2 テーゼ

**「固定された実行契約の上で、(1) orientation-true な距離、(2) reroute 型（edge-cost）混雑フィードバック、(3) 生存する経路コミットメント、の3つを全マップ化する。」**

- **(1)** が move% ギャップの本丸（A1/A2）。9 軸を実測で消去した後の唯一の生存説明。
- **(2)** が「渋滞が溜まる／中心に滲む」ことへの構造的答え（A5/A8）。価格は必ず**距離場（経路全体）**に載せる。step ペナルティ（stall する）とポテンシャル加算（brake する）は墓標。
- **(3)** が dp_fork FW の二重義務（価格 + 艦隊修復 400/cycle）の後継（A6/A7）。ただし着手は (1) の**後**（コミットメント逸脱 39.7%/call の主要因が orientation demote である仮説を先に検証する）。
- 実行契約（W 非 stage・実行不能 action 削除・逐次 TPG）は**不可触の公理**。window の深化は禁止（A3/A4）。EXEC_COMPAT（step0 のみ、default ON）が恒久の適応層。

### 0.3 再建しないもの（V1 §0.2 の全項目に追加）

V1 §0.2（racing / within-run SA / errand look-through / executor rebuild / BTPG / scheduler 単独軸）に加えて:

- **time-window 予約層（旧 M6）**: 墓標。実 executor 不可触のため本番で建設不能、かつ深い staging は**両レーン**で有害（A4: rovnou −17% / dp_fork も同形）。`exec/window_reserve.h` は cleanup（P-1 後）で物理削除。
- **K* 引き上げ**: 墓標（0.1 表）。`admit_state` 機構は「供給悪化時の安全弁」として型だけ残し、制御は既定 OFF。G-K 較正ゲートも同時 park。
- **スカラー Φ 場（旧 M4）/ coarse region price**: 墓標。region price は orz 実測で λ_region 0→0.2→1.0→6.0 = tasks 312→277→181→129 の単調悪化（brake-not-reroute、dispatch から封印済み `src/MAPFPlanner.cpp:192-200`）。
- **naive turn cost / head_only**: 墓標（A2）。回転の課金は h(cell,ori) 以外の形では二度と試みない。

---

## §1 実測公理台帳（A1–A10）

全ゲートはこの台帳を参照する。各項は「これが変わったら計画を見直すべき事実」。

**A1 — orientation が move% ギャップの全量。**
random-64-64-10, 400 agents、共有 executor 経路の per-tick 台帳（両レーン同一定義）:
`pibt_wants=361 → movers_pre=278`（**−22.9%**: PIBT が動かすと決めた者のうち向いている者だけが生存）→ movers=270。move% 48.4 vs dp_fork 56.4。**turn% は同一**（15.3 vs 15.7、向き変更率 0.050 vs 0.051）— 「回りすぎ」ではなく「向く前に決めている」。実装上の根拠: `rovnou/core/pibt.h:66` は後継セルを `h(a,c)`（セルのみ）で採点し、`rovnou/fast/live_pibt.h:331-345` が facing filter で demote する。dp_fork の causalPIBT は (loc,ori) 空間で予約しこの税を払わない。9 軸消去済み（密度=症状 / 価格=null +1.2% / 静的場≠spreader / 回転不安定=refuted / staged 深度=refuted / executor=無罪 / guide commitment=null / FWkept 操作=非因果 / naive turn cost=凍結）。出典: HEAD 7322c6c、memory `project_rovnou_orientation_is_the_gap`。

**A2 — 安直な orientation 対処は両方反証済み。**
`TURN_COST`（回転をセル等価 rot_w=4 に課金）→ stay が回転義務を踏み倒して**艦隊凍結**: random 689→16、maze 147→0、frozen=400。`HEAD_ONLY`（毎 step 実行可能フィルタ）→ FWkept 71→81（dp_fork 79 超え）だが**分子縮小**: maze 147→68。∴ 回転コストは one-step 目的関数では表現不能。**距離そのもの**（h(cell,ori) = 向き付き状態から goal までの最小アクション数）に入れるしかない — stay の h に「未払いの回転」が含まれるため踏み倒せない。

**A3 — 実行契約（フレームワーク executor は不可触）。**
`Simulator.cpp:299 → process_new_plan → staged_actions[i].resize(action_index[i])`: 実行開始できない staged action を**削除**（re-time ではない）。`mcp()` は `tpg[next_cell]` の**先頭が空セルに入る場合のみ** GO。**W は stage されない**。PIBT の同時循環移動（head を持たない）は forward の 100% が削除され livelock（maze 実測: FW_deleted 42/42、empty_queue_after 37/40）。治療 = `LORR_ROVNOU_EXEC_COMPAT`（**step0 のみ**、default ON）: maze 36→147、issued_F 3,617→12,633、empty_queue 78%→48%、random −1.7% / warehouse +2%。horizon 全段への適用は executor より厳しく **−75%**（214→54）。V1 §3.1.2 の公理「executor は re-time のみ / W は温度ヒント」は実環境で**偽**。出典: memory `project_rovnou_executor_contract_mismatch`。

**A4 — 深化（window/commit horizon）は framework 法則として死。**
`LORR_NUM_STEPS`×`LORR_EXEC_WINDOW` 4/8/12: rovnou 688/641/571（empty% 24.9→12.7 だが stop% 11.3→27.5、W 172.8→192.8）、**dp_fork も 753/702/632 と同形**。commit-horizon 4→10 = **−12.52%**（8/8 seeds, p=0.0078）。empty_queue は回収可能な損失ではなく**再協調の頻度**。生きている「window」は `min_plan_steps = min_comm/(action_time×max_counter)+1 ≈ 4`（`src/MAPFPlanner.cpp:845`）の emit と、その step0 実行可能性だけ。

**A5 — 混雑機構の勝敗表（reroute する形だけが勝つ）。**

| 機構 | 形 | 結果 |
|---|---|---|
| LaneField（静的一方向） | 距離場の edge weight | warehouse 109→483（**+343%**、pen10 > pen100 の 438）。lane_biased 0→32,770 で engagement 実証 |
| flow（距離場内の counter-flow 価格） | per-cycle Dijkstra の edge cost | random 564.8→**700.8**（+24.1%、λ=4、dp_fork 比 92.5%）。λ=8 674.6。rand_proxy_1500（37%密度）+37% |
| flow の step ペナルティ版（Stage-1） | PIBT h への一発加算 | **KILL**: random −10%（λ4）→−25%（λ16）。reroute できず stall するだけ。SEALED |
| coarse region price | 距離への ポテンシャル加算 | **refuted**: orz tasks 312→129 単調悪化（brake）。dispatch から封印 |
| portal gate kernel | 1 crossing cell = 1 gate の階層距離 | h/true = **1.0000**（orz 13,801 pairs、全 tile）。goal cache 31,811MiB→**0**、RSS 18.87→0.55GB。orz 5000t を生き残る**唯一**のアーム（1590 tasks）。tile はメモリ knob（8/32/64 → gates 46,524/11,614/5,458） |
| per-portal price（crossing edge cost） | gate 交差コストに占有 EWMA | **建設済み・未検証**（73d81dd、`make remote-rovnou-price-ab`）。h が真のグラフ距離のまま価格が乗るため**構造的に brake 不能**（strict descent assert 済み） |

**A6 — 供給と消費。**
供給並列（PAR-2）: fork-join バースト 11.5s→**1.9s**（T=8、6.1x）、T=1..24 byte-identical、CPU 104→250%。供給率（需要 = dummy-goal 除外後の実 errand 保持者）: orz 0.0885@2k / 0.357@20k / 1.0@200k（+47s CPU）— V1 が引用した incumbent 8–55% 帯を再現。**消費は未変換**: guide_follow は λ 5.76（dp_fork 帯）に改善するが W 18.58 に悪化し tasks **−8%**（lookahead16 は W 15.84 だが λ 改善消失）。コミットメント（PR-H）は平均 **2.5 call しか生存しない**（39.7%/call が逸脱 or re-task）。

**A7 — dp_fork FW の二重義務（rovnou に後継が無い）。**
価格: NOPRICE = **−24.8%**。修復: FW は deviation 順で毎 cycle **400 replan** = 艦隊唯一の guide-path 修復機構（goal-change 機構 25/cycle の 16 倍）、FW-off = −3.0%（ledger 3 アーム、delay_blocked は完全一致=外生、損失は全て混雑チャネル）。

**A8 — 長尺の実像（map 条件付き）。**
- random: rovnou 3000t 単腕（07-09 最新、`results/latest/random.log`）で **moved/window に減衰なし**（序盤 138–274 → 終盤 262–300、parked=0 empty_queue=0 failed_roots=0 一貫）。ただし中心 L=λ·W は **120 vs dp_fork 69**（λ 6.91 vs 5.45 = +26%、W 17.37 vs 12.67）— 「溜まっていく」ように見えるのは**恒常的な高水位**（level）であり slope ではない。密度は非因果（3 反例: 価格 λ4→16 で密度 0.279→0.277 / fw_noprice が最低密度 0.122 で throughput 45%）。
- room: incumbent 実測で**単調劣化**（3000t: FWD 30.7→18.6%、DLY-AMP 0.9→10.0% ×11、QUEUE 1.7→8.4% ×5）。rovnou 未測。
- orz: incumbent 側 EXEC-STOP 6.4→13.7→21.3% の長尺劣化 + **goal-cache メモリ死**（3.73MiB/goal、無制限 default で RSS 18.9GB@800t。LRU 4GB cap は反証済み: 57,625 evict → BFS 再計算嵐で崩壊）。**10,000 tick は portal なしでは走りきれない**。
- 判定プロトコル側の欠陥: AB デフォルトが **TICKS=1000 / SEEDS=6**（`scripts/ab_bench.sh:46-47`）で、蓄積・メモリ死・長尺反転が構造的に不可視だった（random は 1000t 非決定 sd2.4% の実測もある）。

**A9 — 構造 dispatch は機能する。**
choke_density（1-wide 率）: random 0.023 / warehouse 0.703、閾値 0.15 に対し巨大マージン。geometry が実ボトルネックを予測（audit: warehouse stuck の 70% が choke、random 86% dispersed）。e2e: random→flow 693.7（手動 700.8 と同等）、warehouse→lanes 457.5（手動 471.8 と同等）。

**A10 — live 実装の監査で確定したギャップ（2026-07-10 コード監査）。**
1. **deadline 未実装**: `plan_budget_ms` は保存のみで**一度も読まれない**（唯一の予算は PIBT work bound `max(ROVNOU_PIBT_WORK=4000, 32N)`、`rovnou/adapters/rovnou_entry.cpp:82-83` / `core/pibt.h:98`）。超過時はフレームワーク切り捨て任せ → warehouse flow=0 の増幅要因。
2. **ship 経路未実装**: `maps.yaml` の `run:` は codegen されるが**誰も読まない**（`static/map_profiles.h:28` set / 参照ゼロ）。eval は env を積まないため、現状 rovnou は勝っても出荷手段が無い。
3. **死コード**: `exec/window_reserve.h`・`exec/go_stop.h`・`exec/delay_estimator.h`・`slow/slow_loop.h`・`slow/compass.h`・`slow/capacity_estimator.h`・`slow/field_phi.h`・`mid/demand_shaper.h`・`mid/flow_decomposition.h`・`fast/guide_follow.h`・`telemetry/trace.h`・`telemetry/kpi.h`（= 正準 4 KPI は live に存在しない）。層 knob `LORR_ROVNOU_SLOW/_FAST/_EXEC/_WINDOW` は resolve されるが未読。
4. **並列はデフォルトでゼロ**: PIBT 単一スレッド（憲法）、供給バーストは `LORR_ROVNOU_GUIDE` default OFF かつ `LORR_ROVNOU_BURST_THREADS` default **1**、しかも follow なしでは「計測専用」（行動に影響しない）。
5. per-map pin は random（flow λ4）と warehouse（lanes pen10）の 2 枚のみ。orz 系は dispatch で「何も無し」（portal も price も OFF）。

---

## §2 アーキテクチャ V2

### 2.1 層モデルの置換

V1 の 5 層（static/slow/mid/fast/exec）→ V2 の 4 面。「slow 層」「exec 層」は概念ごと削除する。

| 面 | 周期 | 責務 | 現状と V2 での変更 |
|---|---|---|---|
| **static** | preprocess | oracle / portal gates / lanes / dispatch 分類（choke_density） | 現行どおり。O-1b で oriented intra-tile 表を追加 |
| **per-call mid** | planner call 毎 | flow field（距離場内混雑）/ portal price / guide 供給+コミットメント / （安全弁 K*） | C-1 で orz・warehouse に拡張、S-1 で消費を接続 |
| **fast** | call 内 | PIBT（**探索は CELL 空間のまま** — arena 実測 +383% を維持）→ **評価だけ h(cell,ori)** → orientation 分解 → train 解決 → EXEC_COMPAT step0 フィルタ | O-1 が核心改訂 |
| **契約適応** | 出力境界 | 実 executor（不可触）への適合。window は式固定（≈4）。深化禁止 | 旧 exec 層の後継概念。EXEC_COMPAT 恒久化 |

### 2.2 並列化の対象（fork-join within-call、V1 §4.2 カタログ準拠）

V1 の並列 3 箇所（preprocess / 供給バースト / slow field solve)のうち slow は対象ごと消滅。V2 の対象は**価値経路が実在する**次の 4 つ:

1. **oriented 距離場の per-goal 構築**（O-1）— 4× 場のビルドコストを吸収する主対象。goal 単位で disjoint、決定論は per-goal 独立 + 固定順 reduce。
2. **flow の per-goal congestion Dijkstra**（C-1b）— warehouse timeout（70k cells）の直接解。
3. **guide 供給バースト**（PAR-2 済み、6.1x、byte-identical）。
4. **preprocess**（既存 5.25x 方式）。

PIBT 本体は引き続き単一スレッド（変更なし）。「並列化が機能しない」の真因は並列機構ではなく**並列化すべき計算が live の価値経路に無かったこと**（A10-4）— O-1/C-1b がその計算を作る。

### 2.3 deadline と部分コミット（X-1）

V1 §3.5 の設計（work-unit 第一義・壁時計は安全網・conflict-group 単位の部分採用・未採用 agent は前回 staged 継続）は**正しかったが未実装**（A10-1）。V2 で必須化する。注意: 実 executor の append 契約（`default_executor.cpp:144-164`、常に APPEND）の下で「agent 毎に返さない」が可能かは §8-7 の設計質問 — 不可なら「全採用 or 全 stale」の二値に縮退してよい（それでも tasks=0 の崩壊は防げる）。

---

## §3 ゲート DAG V2

```
L-1 長尺計測プロトコル（起点 — 以後の全判定の前提）
 ├→ O-1 orientation kernel（最優先・最大 EV・全マップ共通）
 │     └→ S-1 供給→コミットメント再接続（O-1 の後にのみ意味を持つ）
 ├→ X-1 deadline + 部分コミット ──→ C-1b warehouse: lanes + amortised flow
 ├→ C-1a orz: PORTAL 標準化 + per-portal price 検証（建設済み・未検証）
 ├→ P-1 ship 経路（map_signature pin 読み取り）— 最初の pin flip の前に必須
 └→ (park/墓標) K* 安全弁 / demand shaping / G-K / GPU-A..D / M6 window
```

依存の意味: O-1 と C-1a と X-1 は**相互に独立**（並行可）。C-1b は X-1 の deadline が無いと timeout=0 で判定不能。S-1 は O-1 の機構ゲート（下記 (i)(ii)）通過後。

### L-1 — 長尺計測プロトコル

| 項目 | 内容 |
|---|---|
| entry | なし（起点） |
| 内容 | (a) rovnou 系 Makefile ターゲットの判定デフォルトを TICKS=3000（orz 系は 5000）へ（グローバル `ab_bench.sh` の default は触らない — incumbent lane 互換）。(b) **傾き KPI の常設**: moved/window 系列の前半後半差、`[ROVNOU:HEAT]` L(t)=λ·W(t)（中心 1/3、`telemetry/heat.h`）、RSS 系列。判定は「終値 + 傾き」の 2 変数。(c) `orz-t2000`（作成済み・**未配線**）を `scripts/bench.sh` の problem 表に配線。(d) seeds 6→8（random 1000t 非決定 sd2.4% 対策） |
| exit | 3 マップで新プロトコル run が回り、傾き KPI がログから機械抽出できる。判定 run での HEAT 常設が観測者効果ゲート（8-seed paired p>0.1）を通る |
| kill | HEAT 常設の観測者効果が消えない → HEAT は診断 run 限定に格下げ（counters のみ常設） |
| [Knobs] | 変更なし（HEAT は既存 `LORR_ROVNOU_HEAT`）。bench 側 `--expect` 契約は現行どおり全アーム必須 |

### O-1 — orientation kernel（h(cell,ori)）★V2 の最優先・最大の賭け金

| 項目 | 内容 |
|---|---|
| entry | なし（即時着手可）。L-1 完了前のスクリーニングは可、**判定は L-1 プロトコルで** |
| 設計 | 距離を回転拡張グラフの後ろ向き Dijkstra/BFS に置換: 状態 = (cell, ori)、辺 = 前進 1 アクション / 四半回転 1 アクション（アクションは等価に d tick なのでアクション数 = 時間）。**PIBT の探索空間は CELL のまま**、評価だけ h_ori を読む: 候補 c のスコア = turns(o → dir(u,c)) + 1 + **h_ori(c, dir(u,c))**、stay = **h_ori(u, o)**。stay の h に未払いの回転が含まれるため A2 の凍結機構が構造的に消える。PIBT の優先度順序も distance(cur,goal) → h_ori(cur,ori,goal) に統一。kDistW=4 の重み付けは不要になる（単位が揃う）— タイブレークは tie_seed の安定順を維持。lanes/flow の edge weight とは直交（合成則「w(u,dir) + 回転」をユニットテストで固定）。waypoint（guide_follow）併用時は h_ori の target を waypoint に取る（cache key = target cell） |
| 実装 2 段 | **O-1a 小中マップ**（cells ≤ ~70k）: 素の 4×cells 場。per-goal メモリ 4×cells×2B（warehouse 70k → 560KB/goal、現行の 2 倍で許容）。ビルドは per-goal fork-join（§2.2-1）。**O-1b 大マップ**（orz 級）: portal-gate 版 O(4×gates)（tile64 → 5,458 gates → 状態 21,832、~44KB/goal 級）。intra-tile 表の (entry_ori → exit_ori) 拡張が必要 — §8-1 の設計質問。**O-1a の機構証明が先** |
| exit（3 段の因果チェーン、順に） | (i) **機構**: `pibt_wants == movers_pre`（facing loss ≈ 0。カウンタは実装済み — `live_pibt.h` PR-F1 系）。(ii) **中間**: random の per-tick 台帳で move% ≥ 55（dp_fork 56.4 に −1.5pt 以内）かつ stop%/empty% 非悪化。(iii) **e2e**: random + maze + warehouse の paired ≥ +3%（3000t、8 seeds）。(iii) には **flow λ 再 sweep（λ∈{2,4,8}）を内蔵**する（h の単位が変わると価格の相対重みが変わるため） |
| kill | (i) が成立して (iii) が動かない → orientation は症状であり、**Stage1 コミットメント（S-1）を主レバーへ昇格**（この昇格条項を事前宣言しておく）。O-1b が設計 2 イテレーションで exact にならない → orz は O-1a 素場 + `LORR_ROVNOU_GOAL_CACHE_MB` の再検討ではなく **portal 非 oriented + 現行 rot 項**のまま凍結し、orz の残差は C-1a/S-1 に帰属させる |
| proxy / seeds / ticks | random-400 / maze-example / warehouse。スクリーニング S=4×1000t、確定 8 seeds×3000t |
| [Knobs] | `LORR_ROVNOU_ORI_H`（default OFF）。banner `ori_h=on|off`、expect: facing-loss カウンタ（pibt_wants/movers_pre）出力 + `ori_h=on`。verify_knobs KNOB_MAP 登録 + guard grep（getenv は episode_config のみ）一式 |

### X-1 — deadline + 部分コミット（V1 §3.5 の実装）

| 項目 | 内容 |
|---|---|
| entry | なし（並行可） |
| 内容 | `plan_budget_ms` を実際に読む work-unit deadline（work-unit 第一義、壁時計は安全網 + cut 記録 = replay byte-identical、V1 §1.6 準拠）。超過時は「安全整合が閉じた範囲のみ採用」（conflict-group 単位、不可なら全採用 or 全 stale の二値 — §8-7）。deadline 発火回数・cut・劣化モード中の挙動を counters に常設 |
| exit | warehouse で flow ON でも **tasks=0 が構造的に不可能**（deadline 発火 run が lanes-only 相当へ劣化して完走する）。発火が logs で機械検証できる |
| kill | なし（骨格）。部分コミットの整合バグが 2 回出たら二値縮退で先へ進む |
| [Knobs] | `LORR_ROVNOU_DEADLINE`（default OFF → C-1b 通過後に default ON を再判定）。expect: `deadline_fires` / `deadline_cut` 出力 |

### C-1a — orz: PORTAL 標準化 + per-portal price 検証

| 項目 | 内容 |
|---|---|
| entry | L-1 |
| 内容 | (a) orz 系の測定標準を `PORTAL=1` に（A8 のメモリ死回避。h は exact なので挙動リスクなし — h/true=1.0000）。(b) 建設済み per-portal price（73d81dd: 占有 EWMA → crossing edge cost）を初検証: `make remote-rovnou-price-ab PROBLEM=game TICKS=3000`、λ∈{2,4,8} sweep。(c) 5000t で L(t) 傾き比較（price OFF vs ON） |
| exit | 3000t paired tasks ≥ +2% かつ `[ROVNOU:PPRICE]` の nonzero>0 + **reroute 証拠**（hot portal の占有 p95 低下、`occ_p95_pm`）。5000t で傾き非悪化 |
| kill | fires>0 かつ reroute 証拠ありで tasks が動かない → per-portal price を **SEAL**（fire-but-no-gain、P1 winner-variant と同型）。orz の混雑軸は O-1b + S-1 に一本化 |
| 備考 | exit 後に dispatch へ「large-open → portal(+price)」を追加（A9 の classify 拡張）。portal 標準化だけは price の成否と独立に採用してよい（メモリ安全は無条件の利益） |
| [Knobs] | 既存 `LORR_ROVNOU_PORTAL` / `_PORTAL_PRICE` / `_PORTAL_PRICE_LAMBDA`。expect: `rovnou_portal=on(,rovnou_portal_price=on)` |

### C-1b — warehouse: lanes + amortised flow（timeout の解消）

| 項目 | 内容 |
|---|---|
| entry | X-1（deadline なしでは判定不能） |
| 内容 | `LORR_ROVNOU_FLOW_PERIOD>1`（実装済み 00229c8: 永続 FlowField、rebuild を N call 毎に amortise、新 goal のみ Dijkstra）+ **per-goal congestion Dijkstra の fork-join 並列化**（§2.2-2）+ X-1 deadline。lanes との合成は既に同一 Dijkstra 内（lane weight + λ·counter_flow） |
| exit | lanes+flow > lanes 単独（paired ≥ +2%、3000t、8 seeds）。timeout 起因の 0 tasks が 0 件 |
| kill | 3 設計イテレーションで lanes 単独を超えない → warehouse は lanes-only pin を確定し、残差は O-1 / S-1 に帰属させる（flow の大マップ適用は orz 側 C-1a の portal price に一本化） |
| [Knobs] | 既存 `LORR_ROVNOU_FLOW` / `_FLOW_PERIOD` + `LORR_ROVNOU_FLOW_THREADS`（新設、default 1）。expect: flow 再構築周期と Dijkstra 件数の counters |

### S-1 — 供給→コミットメント再接続（旧 M2 の再定義）

| 項目 | 内容 |
|---|---|
| entry | O-1 の (i)(ii) 通過（e2e (iii) の確定を待たず計測開始可、**採否判定は O-1 確定後**） |
| 仮説（事前登録） | コミットメント逸脱 39.7%/call（生存 2.5 call）の主要因は orientation demote である。O-1 で demote が消えれば、コミットされた guide の生存 call 数が伸び、follow の「λ 改善 ⇔ W 悪化」交換（A6）が解消される |
| 内容 | (a) `[ROVNOU:GUIDE_COMMIT] resupply_deviation` の before/after 比較（O-1 OFF/ON）。(b) 生存が伸びたら guide_follow を再 A/B（lookahead ∈ {8,16,32} sweep）。(c) **M2-R の再定義**: deviation トリガ再供給のスループット ≥ dp_fork FW 修復 400 replan/cycle 相当（A7 の義務継承）。供給並列 6.1x は budget 拡大の根拠（20k→5–10 万 expansions を wall-clock 中立で） |
| exit | FWkept% ≥ 78（dp_fork 帯 78–79）、中心 λ ≤ dp_fork +5%、W 非悪化、paired tasks ≥ +2%（random、3000t）。supply/consume/deviation の 3 カウンタが同時に整合して動くこと |
| kill | O-1 後も生存 call 数が伸びない（逸脱が orientation 起因でない）→ コミットメント粒度を region 中継（portal gate 単位の中間 waypoint）に変えて**1 回だけ**再試行。それも不発なら供給軸は「供給率 KPI の常設」だけ残して park（無限に掘らない — 上限を事前宣言） |
| [Knobs] | 既存 `LORR_ROVNOU_GUIDE` / `_GUIDE_COMMIT` / `_GUIDE_FOLLOW` / `_GUIDE_BUDGET` / `_GUIDE_LOOKAHEAD` / `_BURST_THREADS`。expect: `[ROVNOU:SUPPLY]` ratio + `[ROVNOU:FOLLOW]` raw_goal_fallback_rate |

### P-1 — ship 経路（per-map pin flip の配管）

| 項目 | 内容 |
|---|---|
| entry | なし（最初の pin flip 候補が見える前に完了していること） |
| 内容 | `maps.yaml run:` を実際に読む dispatch を実装（map_signature → run/pin を EpisodeConfig に焼き込み、**env なしで発動**）。`run:false` 全部のとき incumbent バイト同一（off-identity）を CI 化。pin flip の運用手順（box 実測 → 実提出 → 隠し eval 非退行確認 — V1 §5.3.3）を Makefile 化。verify_knobs の semantics を per-map（`"map"`）へ昇格 |
| exit | dev ビルドで run:true 1 マップの env なし発動を確認 + 全 false で actions/paths sha256 同一 |
| kill | なし（配管） |

### park / 墓標（V2 で建てない）

| 軸 | 扱い | 根拠 |
|---|---|---|
| M6 time-window 予約 | **墓標**（cleanup で `exec/window_reserve.h` 削除） | A3/A4: 建設不能 + 両レーン実測有害 |
| M3 K* / G-K | 安全弁のみ（制御既定 OFF）/ park | §0.1: 全 cap 負け、単調悪化 |
| M5 demand shaping | park | fulfill scheduler axis closed。C-1 完了後に choke-saturation 形で entry を再定義する場合のみ再訪（quota 形は再訪しない） |
| 旧 M4 スカラー Φ / region price | 墓標 | A5: brake-not-reroute |
| GPU-A..D | 凍結（V1 §4.4 の entry 条件のまま） | entry 実測なし。O-1/C-1b の CPU fork-join が窓に収まらないと実測されて初めて GPU-A の entry を検討 |
| naive turn cost / head_only | 墓標 | A2 |
| step-penalty flow（Stage-1） | SEALED | A5 |

---

## §4 ノブ表 V2（差分中心 — 完全表は監査結果 `episode_config.h:180-272` が正）

| knob | default | V2 での扱い |
|---|---|---|
| `LORR_ROVNOU` / `_MODE` | OFF / live | 不変（マスターゲート）。ship は P-1 の pin 読み取りへ |
| `LORR_ROVNOU_EXEC_COMPAT` | **ON**（opt-out） | 恒久（契約適応層）。step0 のみ — horizon 適用は禁止（A3） |
| `LORR_ROVNOU_DISPATCH` | 実質 ON（env 未設定時 `default_dispatch()`=true） | 不変。C-1a exit 後に large-open→portal(+price) を追加 |
| `LORR_ROVNOU_ORI_H` | **新設・OFF** | O-1 のゲート。exit 後に per-map pin |
| `LORR_ROVNOU_DEADLINE` | **新設・OFF** | X-1。C-1b 通過後に default ON を再判定 |
| `LORR_ROVNOU_FLOW_THREADS` | **新設・1** | C-1b の per-goal Dijkstra fork-join 幅（≤32、per-map pin） |
| `LORR_ROVNOU_PORTAL` / `_PORTAL_TILE` | OFF / 64 | orz 系の**測定標準を ON に**（C-1a）。tile はメモリ knob |
| `LORR_ROVNOU_PORTAL_PRICE`（+ LAMBDA/MAX/PERIOD/ALPHA） | OFF / 4/8/8/30 | C-1a で初検証 |
| `LORR_ROVNOU_FLOW` / `_FLOW_LAMBDA` / `_FLOW_PERIOD` | pin: random ON λ4 / period 1 | C-1b で warehouse へ拡張。O-1 exit に λ 再 sweep 内蔵 |
| `LORR_ROVNOU_LANES` / `_LANES_PENALTY` | pin: warehouse ON pen10 | 不変（実証済み勝ち） |
| `LORR_ROVNOU_GUIDE` / `_GUIDE_COMMIT` / `_GUIDE_FOLLOW` / `_GUIDE_BUDGET` / `_GUIDE_LOOKAHEAD` / `_BURST_THREADS` | OFF / OFF / OFF / 20000 / 8 / **1** | S-1 で再接続。burst_threads は供給 ON のマップのみ per-map pin（default 1 は default-OFF 原則どおり） |
| `LORR_ROVNOU_MID`（K*） | OFF | 安全弁のみ。制御としては park |
| `LORR_ROVNOU_REGION` 系 | OFF（dispatch から封印済み） | 墓標。削除は cleanup で |
| `LORR_ROVNOU_SLOW/_FAST/_EXEC/_WINDOW` | OFF（**未読の死 knob**） | cleanup で削除（誤解の温床） |
| `LORR_ROVNOU_HEAT` | OFF | L-1 で判定 run 常設（観測者効果ゲート付き） |
| `LORR_ROVNOU_ROT_COMMIT` / `_HEAD_ONLY` / `_TURN_COST` | OFF | 診断遺物。O-1 exit 後に削除（A2 の墓標として commit メッセージに記録） |
| `ROVNOU_PIBT_WORK` | 4000（実効 max(4000, 32N)） | 不変 |
| `LORR_ROVNOU_GOAL_CACHE_MB` | 0（無制限） | 不変 — ただし**大マップは portal が正解**であり LRU cap は反証済み（A8）。portal 標準化後はこの knob に頼らない |

---

## §5 計測・判定規約 V2（V1 §5.0 への追補）

1. **判定 tick**: 3000（orz 系 5000）。1000t 以下はスクリーニング専用（「screening PASS ≠ 判定」を報告に明記）。根拠: A8（1000t は蓄積・メモリ死・長尺反転が不可視、random は 1000t 非決定 sd2.4%）。
2. **傾き KPI**: moved/window の前半後半差、L(t)=λ·W(t) 傾き、RSS 傾き。**終値が勝っていても傾きが有意悪化なら FAIL**（10k tick への外挿を判定に内蔵する）。
3. **供給 KPI の需要定義**: dummy-goal（cap で自セル goal に park された agent）は需要に数えない（A6 の水増し修正を規約化）。
4. **カウンタは executor に届いた量**: `moved` 系は step0 実行分（PR-F1 の修正を規約化）。horizon 全体の前進を数える counter は禁止（4.42x 水増しの実測）。
5. **engagement assert**: 全アーム `--expect`（現行どおり）。ゲート指標が結果と逆に動いたら疑うのは指標の方。
6. **憲法第8条の改訂**（V1 §1.7-8 の「正準 4 KPI」を差し替え）: V2 の正準 KPI セットは {moved/window（実行分）, step0_head_movers/step0_movers, FWkept%（STAGE trace）, empty%, stop%, L(t)=λ·W, supply ratio（需要=実 errand）, facing loss（pibt_wants vs movers_pre）}。agent-time を空ける系・経路を変える系のレバーは、このセットの該当指標が同時に動かない限り NULL と推定する。

---

## §6 リスク台帳 V2（top 8）

| # | リスク | 検出シグナル | 緩和 |
|---|---|---|---|
| 1 | **O-1 が e2e に変換されない**（A1 が症状に過ぎない可能性） | (i) facing loss→0 で (iii) tasks 不動 | kill 条項で S-1（コミットメント）への昇格先を事前宣言。中間ゲート (ii) move% で早期に切り分け |
| 2 | O-1b（portal × oriented）の設計複雑性 | intra-tile 表の組合せ爆発、h/true < 1 | O-1a（素場）で機構を先に証明。O-1b は exact 必須（`assert_strict_descent` 常設）、2 イテレーションで kill |
| 3 | flow λ と h_ori の相互作用 | O-1 ON で random flow アームが退行 | O-1 exit に λ 再 sweep {2,4,8} を内蔵（後出しにしない） |
| 4 | HEAT 常設の観測者効果 | L-1 の p>0.1 ゲート失敗 | 診断 run 限定へ格下げ（L-1 kill） |
| 5 | 供給再接続がまた null | S-1 exit 不成立 | 再試行は region 中継の**1 回のみ**と事前宣言（無限に掘らない） |
| 6 | eval-reversal 税 | box 勝ち → 提出負け | per-map flip 毎に提出ゲート（V1 §5.3.3 継承）。incumbent 同居 default-OFF でスコア下限は常に dp_fork |
| 7 | 3000/5000t でも見えない 10k 固有の蓄積 | 傾き KPI は正だが 10k 実走で崩壊 | L-1 で orz-t2000 を配線し、10k 級 smoke（単発・傾き監視）を flip 前の最終関門に置く |
| 8 | 二レーン並行の repo 競合 | golden 意図せぬ更新、banner 不整合 | 現行どおり: rovnou は `rovnou/` + フック 2 ファイル以外に触れない freeze 規律、golden 更新はレビュー必須 |

---

## §7 V1→V2 ゲート写像（正準）

| V1 gate | V2 での扱い |
|---|---|
| M0 telemetry+harness | **維持**（PASS 済み。off-identity / golden / banner / verify_knobs は全コミットで CI 継続） |
| M1 fast parity | **O-1 に置換**（parity 未達の根因 = orientation と特定済み。±2% parity は O-1 (iii) の e2e ゲートに吸収） |
| E2 exec semantics | **契約適応に再定義**（arena/property 資産は維持。実 executor 契約 A3 を arena の world-model に反映することを cleanup 項目に追加） |
| PAR-1 / PAR-2 | **維持**（PASS 済み。接続先が O-1 / C-1b / S-1 に変わる） |
| M2 supply scale-up | **S-1 に再定義**（flow 分解供給 → bounded per-agent A* 供給 + コミットメント。`mid/flow_decomposition.h` は墓標） |
| M2-R 修復義務 | **S-1 内に継承**（deviation トリガ再供給 ≥ FW 400/cycle 相当） |
| G-K 較正 | **park**（M3 と同時） |
| M3 supply-coupled K* | **安全弁に降格**（制御は park。cap 掃引で全負けの実測） |
| M4 slow field online | **C-1a / C-1b に置換**（スカラー Φ → edge-cost 系: lanes / flow / portal price） |
| M5 demand shaping | **park**（C-1 後に choke-saturation 形でのみ再訪可） |
| M6 window (CONDITIONAL) | **墓標**（削除。§0.3） |
| GPU-A..D | **凍結のまま**（V1 §4.4 の entry 条件を維持） |
| —（V1 に無かった新規） | **L-1**（長尺計測）/ **X-1**（deadline）/ **P-1**（ship 経路）/ **O-1**（orientation — V1 の盲点であり V2 の最優先） |

推奨着手順（暦日なし・依存順）: **L-1 と O-1a を並行着手** → X-1 → C-1a / C-1b → S-1 → P-1 →（全 exit 後）cleanup（死コード削除・診断 knob 撤去）。

---

## §8 未解決の設計質問

1. **O-1b の厳密構成**: portal gate 上の oriented h — intra-tile (entry_ori → exit_ori) 距離表を厳密に持つ（メモリ 4×4 倍）か、tile 内は素の oriented BFS を on-demand で継ぎ足すか。exact 性（h/true=1.0000）を落とさない構成の選定。
2. **h_ori と waypoint の合成**: guide_follow 併用時、h_ori の target を waypoint に取ると「waypoint で向くべき方向」が真 goal と食い違う。waypoint 到達時 ori の扱い（無指定 = min over ori / guide の次区間方向を指定）の決定。
3. **S-1 の region 中継粒度**: コミットメントの kill 後再試行で使う中継点は portal gate 単位が自然だが、gate の無い小マップでの粒度（何 cell 刻みか）。
4. **HEAT 窓の定義**: 中心 1/3（denom=3）固定でよいか。warehouse（choke が門局所）では中心矩形より choke 集合の方が適切ではないか。
5. **orz-t2000 の 10k 変種**: reveal 列・task 列を 10k tick 分に伸ばした変種を作るか（リスク 7 の最終関門用）。
6. **C-1b の flow_cell_cap（20000）撤廃条件**: per-goal Dijkstra 並列化後、cap を上げて orz 級 large-open に flow を試す価値があるか（現状は C-1a portal price に一本化）。
7. **部分コミットの実現可否**（X-1）: 実 executor の append 契約（`default_executor.cpp:144-164`）の下で agent 毎に「返さない」選択が安全か（返さない agent は前回 staged 継続、planner timeout と同型のはず）。不可なら二値縮退。
8. **rot_commit（PR-F4）の再評価**: O-1 導入後、rotation intent commit（idle 窓 422→97、tasks 147→160 の実測）が引き続き必要か、h_ori が包含するか。

---

## 付録: 総点検の一次結論（本書の出発点、再掲）

1. スコアが dp_fork より低いのは、V1 の価値レイヤ（供給→K*→Φ場）が実測ギャップの原因（orientation / 混雑応答 / コミットメント）に当たっていなかったため。混雑応答は移植で大半閉じた（random 92.5% / warehouse 57%）。残る本丸は orientation（−22.9% facing loss）。
2. 「渋滞蓄積」は map 条件付き: random は恒常高水位（L 120 vs 69、slope なし）、orz は goal-cache メモリ死（portal で解決済み・default OFF）+ EXEC-STOP 劣化、room は incumbent 実測で単調劣化。判定 1000t がこれを不可視にしていた。
3. 「並列化・window が機能しない」は正しい観測: window は実行契約上建設不能かつ実測有害（削除）。並列はデフォルト構成でゼロであり、価値経路（oriented 場 / per-goal Dijkstra / 供給→消費）が立って初めて意味を持つ。
