# 小 map（maze/room/random 系）planner 実装計画 (2026-07-03)

出典: 4 並列調査（2026-07 web SOTA / LLLG・MAWPF 精読 / Code-Archive 考古学 / 自コード法医学）を統合。
全て一次資料・コード行・実測数値つき。
**2026-07-03 レビュー反映済（F1-F12）**: コード引用 15 箇所は HEAD 実コードと全数照合済み。
外部論文の数値（NMS/LLLG/MAWPF/GGO/Pikachu）は research-sourced — 各ステージ着工時に原典 spot-check。

**⚠️ 2026-07-03 追記（最新・上位）**: GATE-SM1 の 5-arm アブレーション結果（不通過・敗因は generator の
構造税）を受け、SM2 の generator を incumbent の cell 空間 causalPIBT へ**再基盤化する決定（(b) 主線）**を
§5 に記録した。§2 の SM1/SM2 記述は §5 の再定義を上位として読むこと。

## ⛔ ハードルール（違反即 revert — F8/F9）

- 新規コードは全て `src/dp_fork/` + `tests/`。**default_planner/* は 1 行も編集しない**
  （eval は pristine 上書き — 提出 6a468802 全滅の直接教訓。事前検証 = cmake --build 全 target）
- Code-Archive は**参照のみ**。取り込むならコピー、リンク/include は絶対禁止
- 全ステージ env-gated default-OFF・TDD RED 先行・期間/工数は書かない
- map_config への pin は **pin + unit test + guard test の三点セット**（FW-cap drift → bos −20% の教訓）

## 0. 冒頭の問い「LaCAM 深探索 vs 並列×焼きなまし」への判定

**答え: 二者択一は偽の対立。2025-26 の実証は両陣営とも「horizon 3-10 の局所探索 + 良い guidance + anytime」に収束している。**

| 証拠 | 数値 |
|---|---|
| 深すぎる探索（RHCR/PBS 系）は dense で崩壊 | LLLG 論文: empty-48 で RHCR throughput 3.07 = failed |
| greedy（素 PIBT）も dense で崩壊 | NMS 公式: random-32-32-20 800ag で PIBT 155 tasks (score 0.05) |
| **勝ち筋 1: 回転ネイティブの多動作 op 生成**（EPIBT、op 長 3 が最良） | 同: PIBT 155 → EPIBT 1,651 = **+10x** |
| **勝ち筋 2: 進捗整合 SA-LNS**（destroy-repair、受理 = Σw_op×p_r） | 同: 1,651 → 2,669 = **+37-62%** |
| 勝ち筋 3: 並列 = **racing best-of-N のみ** | 同: 2,669 → 3,050 = +14-37%。**共有型並列 SA は NMS 自身が「did not yield better results」と失敗報告** |
| 勝ち筋 1': windowed LaCAM + 局所 guidance（LLLG, SoCS 2026） | maze-32/random-32 で最上位曲線、PIBT 比 +41-44%、0.2s/step |

→ **主戦線は「生成」**（op 生成 or windowed 探索）で我々の selection-ceiling 証明と整合。
SA は「候補 pick」でなく「進捗整合の destroy-repair」なら勝ち筋（規律 6 の相関 gate を通してから）。
並列は racing 止まり。

## 1. 我々固有の root cause（法医学で確定、コード行つき）

**lacam_pibt.h の「同一 tick vacate 強制」= MAWPF が予言した構造欠陥そのもの:**
- successor は 1 tick 1 action のみ（lacam_grid.h:132-139）。push された agent j の CR/CCR/W は全て vertex conflict で棄却され（lacam_pibt.h:316,322,327）、**j が退避できる唯一の手は「現 ori での FW」**。廊下 head-on では構造的に push 不能
- swap も回転盲目（:294-309、作者コメント自認）、cross-tick intent 記憶なし（regret 毎 tick リセット :124）→ livelock
- **MAWPF Table 1 が定量予言と一致**: 素 PIBT は V_max=2/T_rot=2 の random-64 で |A|=5/10/15/20 → 成功率 0.76/0.20/0.04/**0.00**、multi-step PIBT(L=6) は全て 1.00
- 当時の refute 記録（lns_gate.h:375-389「4 agents 91% wait / 壁除去で 35%」）と完全一致 ⇒ **maze LNS REFUTED は「LaCAM の反証」ではなく「1-step-PIBT-in-(loc,ori) の反証」**
- **（レビュー追加 F4）rollout の priority order は全 window で静的**: `priority_order()` はループ外で 1 回だけ
  計算され（lacam_lns.h:74-75）、中身は「goal から遠い順・id tie」（:190-200）。対称 head-on では
  pusher/pushee の役割が rollout 全体で固定され livelock を強化する第 3 の要因
  （canonical lifelong PIBT は per-step 再計算 + stuck agent の priority boost で役割を入れ替える）

**room 2.35x の正体**: cap=100（4-seed・自 planner 相対の旧規律測定）は iron cap=1750 と同型の松葉杖。
文献 3 系統（GGO/MGGO/LTM）が room-64-64-8 で「guidance 最適化で greedy が深探索に並ぶ」を支持。
MGGO（回転モデル、arXiv:2602.23468）は**方向+重み同時最適化が回転動作を削減**して room/random で PIBT 最高値。
（F10: 「2.35x」= 対 per-map virtual best 比・2026-07-02 ledger 基準 — SM4 着工時に最新 ledger で再計算して定義を固定）

**優勝勢の運用定石**（Code-Archive 3 チーム全て小 map 特別扱い）: agent 数階段で solver/window/重み切替
（Pikachu: n≤600 LNS / >600 LaCAM2、window 20/15）、小 map ほど execution_window=1（毎 tick 再計画）+
長い planning window。NMS も map 別 config 5 枚 + n_agents 階段で .w 切替。

## 2. 実装ステージ（根本から。全て env-gated default-OFF・TDD RED 先行）

### SM0: 構造欠陥を RED で固定（テストが仕様）

**被覆の現状（2026-07-03 コード照合済み）— 欠陥領域（rollout 層の head-on 進捗）の被覆はゼロ:**
- lacam_pibt_test.cpp（3 本）= 1-step 合法性のみ・**全て open grid（壁ゼロ）**。唯一の廊下テストは
  同方向 follow（1 手 vacate が存在する幸福ケース）、hindrance テストも実質は push 連鎖の合法性 assert
- lacam_lns_test.cpp（3 本）も全て open grid（init 合法・improve 単調・frozen 保持のみ）
- **search 層は同位相を被覆済みで GREEN**: lacam_search_test.cpp:110 `test_corridor_pocket_pass` が
  「2x5・pocket 1 個・head-on 交換」を LacamSearch（高位 backtracking）で解けることを assert 済み
  → 欠陥が rollout 層に限定される、という本計画の前提の独立な支持
- winner_lns_test.cpp:65 の 1x4 head-on は**会計 sanity のみ**（コメント自認: one agent waits, conf=0。
  進捗 assert なし。しかも 1x4 pure corridor の head-on は物理的に**解なし位相**）
- 廊下 map は既存 API のみで構築可能（`Grid::set_wall`、lacam_search_test.cpp:115-119 に前例）

**RED テスト群（tests/lacam_pibt_test.cpp に multi-step rollout driver を新設して追加。
位相を 2 クラスに分離 — どの gate がどのテストの GREEN 化義務を負うかを先に固定する — F3）:**

- 【SM1 gate 群】pushee に隣接する escape が存在するクラス:
  - t1 側室付き 1-wide 廊下 head-on・**側室は pushee 側に隣接**: lacam_search_test.cpp:110 の 2x5
    pocket 位相をそのまま rollout 層へ移植（search GREEN / rollout RED の対比 = root cause の直接証明）。
    k step 以内に両者 goal 到達の進捗 assertion（k = 4×(cell 距離+必要回転数) を明示）
  - t2 T 字押し出し: 被 push agent が分岐セル上、「回転→枝へ退避」の 2 手を要するケース
- 【SM1b gate 群】escape が pushee に隣接しないクラス — **SM1 では構造的に未解決が正しい期待値**
  （RED のまま SM1b へ引き継ぐ。GATE-SM1 の対象外であることを明記）:
  - t1' 側室が **pusher 側のみ**（swap=false 固定で従来の swap-reversal 迂回路も閉じるため SM1 では解けない）
  - t3' mid-corridor head-on（escape が 2+ セル先 = 180° 転回 + 多段後退が必要）
- 【共通 assertion】
  - t3 livelock 検査: 同一 (config, intent) の反復検出。⚠️判定基準: 「**解ける位相での無進捗**」のみ RED。
    解なし位相（例: 1x4 pure corridor head-on）は合法 wait 継続が GREEN（livelock と解なしを混同しない）
- 【SM1 の副作用 regression 群】（deferred vacate が新たに壊し得る契約を先に固定）:
  - t4 frozen pushee: defer は frozen agent に発火しない（delay test の 1x4 frozen ブロック位相を defer 有効で再 assert）
  - t5 pinned pushee（LNode 制約で Q_to 事前固定）: 同上
  - t6 連鎖 push（k→i→j）: 中間 agent i は defer 不可（F1 guard の RED 化）
  - t7 intent leak: 同一 LacamPibt インスタンスで**異なる Q_from を交互に** set_new_config
    （木探索 backtrack の模擬）しても intent が発火しない
  - t8 再利用 invariant: set_new_config 後に occupancy/intent 内部状態が復元される
    （defer で状態が増えるため、既存の「instance is reusable」契約を明示テスト化）
- 【計測同梱 — SM1/SM1b 分岐の判定材料（2026-07-03 追記）】rollout driver に stuck-event
  分類カウンタを同梱: agent が全候補棄却で停滞した step ごとに `[STUCK] dist_to_branch /
  opposing_ori` を記録し、「escape 隣接（dist=1 = SM1 が解くクラス）」対「mid-corridor
  （dist≥2 = SM1b の領分）」の比率を測る。**benchmark maze（666-cell 1-wide probe）と
  競技 maze（2-wide+lanes、pibt-init −98% refute の現場）の両方**で走らせ、probe 位相と
  競技位相の残差もここで閉じる（この比率が SM1 を建てるか SM1b 直行かを決める）

### SM1: multi-step vacate（核心・最小修正）

- `lacam_pibt.h:326-332` の push 受理に **deferred vacate**: j が move-now 不能でも rotate 1 手で
  到達する escape（`forward_cell(j.loc, rotate_cw/ccw(j.ori))` のいずれか）が空いていれば
  「j=今 tick 回転 / i=W」で PENDING 受理し、per-agent **PushIntent**（pushed_by / escape State /
  期限 step）を **rollout の step 跨ぎ**で保持して次 step に完成させる
- **実装仕様（レビュー確定 F1/F2/F7）**:
  1. **defer 可否 guard（F1）**: 受理条件 =「pusher i 自身が W 可能 = `occupied_next_[i.loc]` 未請求
     （実質、押し連鎖の根）」。連鎖中間では上流 k が i のセルを先取済み（:322）で i の滞留 3 候補は
     vertex 棄却されるため defer は成立し得ない → 従来どおり fail を返す（t6 が固定）
  2. **intent の scope（F2）**: 寿命は「**同一 rollout 内の次 step**」（「翌 planner-tick」ではない —
     WindowedLns は毎 tick 再構築される: lns_gate.h:349-353 / :404-405）。`PibtConfig` に opt-in flag
     （default false）を追加し init_plan 系 rollout のみ有効化、init_plan 入口で reset。
     **LacamPibt は lacam_search.h:347（木探索 = backtrack で毎回別の仮想 config）と winner_lns.h:89
     でも共有される**ため、木探索文脈では必ず無効（t7 が固定）。planner-tick 境界での intent 消失は
     無害: 回転済み j は翌 tick、push された瞬間「現 ori の FW = escape」が唯一の合法手として自然完成
  3. **専用 intent 表（F7）**: hint_plan API は再利用**しない**（SM2+ の warm-start hint と同一スロット
     衝突）。hint と同型の bonus 項を同じ注入点（:234-255 の key 構築）に追加する独立の per-agent
     intent 表を新設。bonus は load-bearing: priority order 上 j が i より先に計画する step では、
     bonus なしだと j は cost 順位で回転を自発的に巻き戻し rollout 内で振動する（トレース確認済み）
- escape 判定: CR/CCR **両回転**を検査。escape セル条件 = 壁でない ∧ occupied_now/next 未占有 ∧
  pusher の連鎖セルでない。escape を第三者が占有するケースの再帰 defer は SM1 では建てない（SM1b の領分）
- **per-step priority 再計算 + stuck-boost を独立 ablation knob で追加（F4）**: 役割固定を崩す第 3 の
  低コスト機構（canonical PIBT の構成要素）。deferred vacate と独立に A/B 計測できる形で
- 代替設計（SM1b — t1'/t3' クラスの正式 gate）: MAWPF 型 L-step 候補列挙（L=6、BFS + segment 予約 +
  再帰 inherit、division-sort + endpoint pruning）── コスト増と引換えに 0.00→1.00 の実測済み修正
- swap は当面 `cfg_.swap=false` 固定 — **実測裏付け済み**（lns_gate.h:384「swap=false / tie-break
  variants are inert」）。deferred-vacate に一本化
- **GATE-SM1（3 段に明文化 + log fields — F5）**:
  - (a) micro probe: 廊下 4 agents の wait% 91% → ≤35-40%（壁除去 parity 水準、lns_gate.h:379-380 の記録値）
  - (b) 同 666-cell maze probe の tasks ≒ production fork-PIBT ~96 近傍（lns_gate.h:380-381）
  - (c) e2e: LNS-on（`LORR_LNS_INIT=pibt` — lns_gate.h:390-394 が A/B 用と明記済みの鍵）vs
    **incumbent（LNS-off）** @3000t、seeds 8→12→24（gate 探索用）。
    heuristic 設定を pin（2026-07-03 追記）: `LORR_LNS_HEUR` は **raw / gp 両 arm** を走らせる
    （gp = frank_wolfe guide path 距離で rollout を flow/lane 誘導する production 忠実側 —
    lns_gate.h:355-370 / lacam_pibt.h:91-96。lane-blind な raw 距離起因の崩壊分を分離計測）
  - 検証は score でなく log fields: `[PUSHINT] deferred/completed/expired/leaked` カウンタを新設
  - ⚠️期待値管理: maze の LNS 経路は 1/tick 廊下流量 + ~890ms/call（lns_gate.h:387-388）に縛られる
    ため **(a)(b) GREEN でも (c) は負け得る**。その場合 SM1 は「SM2 の部品として成功」と判定して
    SM2 へ進む（e2e ship の gate は SM2 が持つ）
  - **【2026-07-03 実測結果 — §5 参照】**: 予言どおり (c) 不通過（5-arm 最良 129 tasks = incumbent 293 の 44%）。
    ただし敗因は予算/地形でなく **generator の構造税**（W=61% vs incumbent 13.5%）だった。⇒ 「SM1 を SM2 の
    部品として成功と判定し SM2 へ」の当初処方は前提が崩れて**無効化**。§5 の再基盤化決定（(b) 主線）へ差し替え

### SM2: windowed 探索 + 局所 guidance（LLLG の episode-commit 適応）

> **⚠️ 2026-07-03 再基盤化（§5 参照・上位）**: GATE-SM1 アブレーションで lacam (loc,ori) generator の
> 構造税が確定したため、SM2 の generator は **incumbent の cell 空間 causalPIBT** に差し替える。
> 下記の LLLG 移植仕様のうち**探索層（LaCAM 依存）は rewrite トラックへ移管**し、SM2 実態は
> **Guided-PIBT 形**（per-agent 局所参照経路 Φ + tie-break/bonus 注入 + episode 境界 m≥2 refine）に
> 再定義する。第 4 点（(loc,ori) 第 1 キー緩和）は不要化、第 1・2・5 点は生存。以下は §5 を上位として読むこと。

- **探索粒度と commit 粒度の分離が絶対条件**: 内部は rolling（1-step 進行の windowed 探索）、
  出力だけ episode block。根拠 2 本: MAWPF Table 2（L-step macro-commit は成功率 **0.00**、
  rolling は 1.00）+ RT-LaCAM（木を tick 跨ぎで持ち越す rerooting）
- LLLG 移植で**壊れる箇所と対策**（読解報告 §3 の 5 点をそのまま仕様化）:
  1. shift-carry の h=1 前提 → **per-agent 実進捗 index で shift-by-realized**（delay 対応）
  2. 鮮度（m=0 regime に寄る）→ episode 境界で m≥2 refine（小 map は予算莫大: 250-5000ms に対し rollout は ms 級）
  3. goal-changed skip の被覆低下 → 許容（安全側）
  4. (loc,ori) 第 1 キー → 「v.loc==Φ[i][1] OR（loc 不変かつ Φ 方向への回転）」に緩和、CT は action-slot 空間
  5. 全窓 commit 禁止 → 1. の分離で解決
- 部品は既存: hindrance/regret tiebreak（lacam_pibt.h:50-63 port 済）、soft-CT の A*（constraint 系と同型）、
  delay-frozen agent の静的障害物化（delay_state.h、default-OFF、LLLG と同じ洞察）
- パラメタ初期値: w_Φ=20 / w_Π=10 / m=2（LLLG 全 map 共通デフォルト）
- GATE-SM2（F12 修正）: **maze / rand-A = incumbent 比 CI 勝ち必須、room = 非劣化で可**
  （room は door-local 1/tick 律速 — meter refute の実測どおり探索良化の効きが構造的に薄く、
  CI 勝ち必須は false-kill リスク。room の主 lever は SM4 に割当）。
  **執行系（executor）は無改変**（実測 healthy）
- **ship 判定の seeds は 24→48→96 へ escalate（F6）**: maze lanes +2.49% を n=96 / p<.0001 で確定させた
  実績プロトコル。8→12→24 は gate 探索用であって ship 根拠にしない

### SM3: 進捗整合 SA-LNS（NMS 型 destroy-repair）

- 受理指標 = Σ w_op × p_r（p_r = goal 近接度 0-1）、T=0.001×0.999 減衰、op-skip 0.3、修復 = 再帰生成
- ⚠️ 規律 6: 我々の refuted block_score（反相関）とは**別物**（候補 pick でなく解の作り直し）だが、
  着工前提 = [OPGEN_SCORE] 型 rank-correlation gate（受理指標 ↔ 実現 throughput の正相関を dense proxy で確認）
- GATE-SM3: SM2 比 +10% 級（NMS 実測の +37-62% の保守下限）。主対象 = maze/rand（room は非劣化）

### SM4: room の guidance 最適化 + cap 撤緩

- MGGO-lite: **方向+重みの同時 offline 最適化**（回転削減効果は MGGO が回転モデルで実証済み）。
  GGO-lite 計画 (docs/GGO_LITE_PLAN.md v2) の room 適用形。生成品質（SM1/SM2）修復後に実施
  （飢餓/欠陥 planner に場を最適化しない ── S1 と同じ順序原則）
- **場の第一消費者は incumbent 経路**（SM2 が GATE 通過済みなら SM2 planner でも A/B）——
  MGGO-lite の利得測定を SM2 の成否から切り離す（GGO_LITE_PLAN v2 と同じ artifact 契約）（F10）
- 着工 checklist（F10）: arXiv:2602.23468 の実在・数値の原典 spot-check /「room 2.35x」の定義を
  最新 ledger で再計算して固定
- cap=100 再スイープ: **density-curve gate**（cap ∈ {100, 200, 400, uncap} @3000t）── iron の
  1750→6000 (+32%→eval +90%) と同型の撤緩を期待
- GATE-SM4: room-A/B で incumbent 比 CI 勝ち + 曲線が cap=100 を超えて伸びること

### SM5: racing best-of-N（最後・最小利得）

- episode 予算内で独立 config（seed/tiebreak/w_Φ 変種）を race、**no-worse-than-base 選択**
  （既存 restart_racing 骨格再利用 — planner.cpp:988/:1712）。共有型並列 SA は建てない（NMS の失敗報告）
- 小 map は 1 run が ms 級なので racing 幅は十分取れる

### 運用: per-instance dispatch（優勝勢の定石）

- 小 map 経路の分岐は is_large_map（90k cells）で既に存在。SM2+ は map_config に
  `smallmap_planner=true`（maze/room/random 系）+ **agent 数階段**（cap_requires_custom /
  fraction cap と同じ runtime 分岐機構）で pin
- pin は **pin + unit test + guard test の三点セット**で入れる（F8 — 冒頭ハードルール参照）

## 3. リスクと kill

| リスク | 対策 |
|---|---|
| SM1 の PushIntent が別の livelock を生む | SM0-t3 の livelock 検査 + no-worse gate（LNS_INIT=pibt は default-OFF のまま A/B） |
| PushIntent が木探索/winner_lns へ leak | PibtConfig opt-in（default false）+ SM0-t7 leak 検査で固定（F2） |
| 静的 priority の役割固定が SM1 利得を隠す/偽る | F4 knob を独立 A/B（ablation で寄与分離） |
| LLLG 適応の 5 箇所のどれかが利得を消す | 各適応を個別 knob 化し ablation（特に shift-by-realized と m） |
| SM3 が相関 gate を通らない | SM3 のみ kill、SM2 までで ship（NMS 序列でも op 生成が最大寄与） |
| 250ms min_comm 端 | 小 map の rollout は ms 級（実測: room 99% idle compute）→ 構造的に安全、ただし SM2 で [PROF] 実測を gate に含める |
| proxy→eval 反転（前例 2 件） | 提出 A/B を最終 gate、per-map kill switch（env）常備 |

## 4. 最初の一手

SM0 の RED テスト群 — multi-step rollout driver を新設し、t1/t2（SM1 gate）・t1'/t3'（SM1b gate）・
t3 livelock 判定基準（解ける位相のみ RED）・t4-t8 副作用 regression 群を tests/lacam_pibt_test.cpp に固定。
欠陥がテストとして固定された瞬間から、修正は純粋な TDD 作業になる。


---

## SM2.5（2026-07-03 追記・提出履歴分析による拡張）: fulfill を小 map planner の dispatch 対象に追加

**根拠 3 点:**
1. **コード経路の事実**: fulfill = 140×500 = 70,000 cells < is_large_map 閾値 90k ⇒ maze/room/rand と同じ小 map 経路。SM2/SM3 の技術族はコード上そのまま適用可能
2. **headroom**: fulfill-B 0.581（全 map 第 3 位）。小 map 経路の 8 instance（rand/room×2/maze×2/fulfill×3）で全伸び代の 73% を被覆
3. **同技術族の実証**: NMS は EPIBT+SA-LNS（= SM2/SM3 と同族）で fulfill-B score 0.998（VB ほぼ独占）

**共存制約（banked 資産を壊さない — 三点セット pin で保護）:**
- lanes 場（fulfill +405% の主力）は windowed 探索の guidance 入力として**継承**（Φ 構築の space-time A* のコスト項に lanes penalty を合算）— lanes を消す構成は測定しない
- DEFAULT scheduler 経路（banked win）は無改変。SM2.5 は planner/guidance dispatch の拡張であり、scheduler dispatch は触らない
- fraction cap（max(6000, 0.8N)）は無改変。dense fulfill の active-agent 制御を SM2.5 の勝敗に混ぜない
- 1-wide 廊下が主体のため SM1（deferred vacate）の恩恵が最も直接効く map class である可能性が高い（head-on = 廊下遭遇が構造的に頻発）
- GATE-SM2.5: fulfill-proxy（2500 と dense 7500 の両方）@3000t で incumbent 比 CI 勝ち、
  かつ [Knobs] で lanes/DEFAULT-sched/fraction-cap の不変を log 検証

**P0 bisect baseline 浄化（SM2.5 着工前 gate、PERMAP_PLAN §fulfill 参照）**:
6 提出で fA −5.7% / fB −6.5% の単調漸減（コードは fulfill-inert のはずの区間）。
SM2.5 の A/B baseline を汚すため、bisect（dev で d5ee15e binary vs HEAD、fulfill 2500 @3000t
12 seeds）を SM2.5 着工前に実施し、baseline 浄化が終わるまで fulfill dispatch の実装には入らない。


---

## 5. 2026-07-03 GATE-SM1 アブレーション結果と SM2 再基盤化（決定）

### 5.1 5-arm アブレーション実測

欠陥台帳（§1 の 4 欠陥）を段階投入した 5-arm A/B（maze probe / multi-step rollout driver）:

| arm | 構成 | tasks | F% | W% | rot% | 読み |
|---|---|---|---|---|---|---|
| arm0 | incumbent（cell 空間 causalPIBT） | **293** | 69.5 | 13.5 | 17.1 | 強 baseline |
| arm1 | + ori-aware h のみ | 64 | 14.8 | 80.4 | 4.9 | 回転空転 75%→4.9% で消滅 |
| arm2 | + deferred vacate（欠陥1修正） | 124 | 26.2 | 65.0 | — | +94%（複合疾患仮説の発現） |
| arm3 | + stuck-boost | 129 | 28.1 | 61.4 | — | 小幅追加 |
| arm4 | + FWD | 70 | 15.2 | 77.9 | — | ori-aware h と干渉し有害化 |

- **4 欠陥は全て実在・修正は複合で効いた（1 task → 129 = 129x）**。§1「複合疾患」仮説は完全に検証された
- **FWD は stack から除外**: ori-aware h 導入で tie が減った空間では F 偏重が歪みを生み有害化
- **判定**: arm4 まで最良 129 = incumbent 293 の **44% = GATE-SM1(c) 不通過**

### 5.2 敗因の再同定（当初処方の無効化）

W=61% vs incumbent 13.5% が示す残余は **(loc,ori) 空間 1-action PIBT の構造税**:
「回転が joint plan の 1 step を占有して他者を塞ぐ」。incumbent の cell 空間 PIBT は回転を実行層に遅延させ、
事実上「回転と他者の前進が並行」するため構造的に有利。

⇒ GATE-SM1(c) の当初処方（SM1 節末尾「SM1 を SM2 の部品として成功と判定し SM2 へ」）は
**前提が崩れて無効化**。当初処方は敗因を予算/地形（1/tick 廊下 + 890ms/call）と想定していたが、
実測の敗因は generator の構造そのもの。guidance（Φ）は「どこへ行くか」の整形層であり、
per-step の行動意味論（回転が step を占有する）を直せないため、SM2 を素通りして構造税が残る。

**算術による確認**: GATE-SM2 = maze/rand-A で incumbent 比 CI 勝ち必須。lacam 最良 129 から LLLG 文献値
+41-44% をフル適用しても 129×1.44 ≈ 186 < 293。gate 通過には +127%（文献値の 3 倍）が必要 =
**SM2-on-lacam は着工前に敗北確定**。

### 5.3 決定: (b) 主線 = SM2 の generator を incumbent cell 空間 causalPIBT に差し替え

土台を替えるか（b）、土台を多段化するか（a: SM1b の L=6 macro-op）の二択。**(b) を主線とする。**

主根拠は EV 距離ではなく **ポートフォリオ構造（重複禁止 = §ハードルール）**:
- 回転ネイティブ多段 op 生成は **planner-rewrite トラック**（NMS 129-op vocabulary + windowed rollout,
  PLANNER_REWRITE_DESIGN.md）の本体そのもの。SM1b を lacam_pibt 内に別途重量 TDD 建設するのは
  同一技術族の二重建設
- (b) なら SMALLMAP トラックの差別化価値（guidance + episode-commit + per-map dispatch）と
  rewrite トラックの op 生成価値が **独立な 2 本の賭け**になる。(a) は相関した 2 本になる

**⚠️ (a) の天井は過小評価しない**: §0 の NMS 実測 PIBT 155 → EPIBT(op 長 3) 1,651 = **+10x** が示すとおり、
多段 op 化は parity への匍匐でなくジャンプの前例がある。(a) の天井は (b) より高い。それでも (b) を選ぶのは
天井の高さでなく重複回避のため。

### 5.4 fallback の再定義

**(b) の gate 失敗時の控えは「lacam 内に SM1b を新規建設」ではなく
「rewrite トラックの op 生成器を小 map に dispatch できるか評価」**（一度建てて二箇所で消費 = 重複禁止に整合）。
lacam (loc,ori) スタック + SM0 RED テスト群 + PushIntent は **実験室の計器として残置**
（arm1-3 の複合効果・FWD 有害化の知見は rewrite トラック op 設計への直接入力）。

### 5.5 (b) 採用の 4 修正条件（着工前 pin）

1. **EV 校正**: 「293 に +41-44%」は過大。LLLG 文献値の baseline は vanilla PIBT。我々の incumbent は
   guide-A* + lanes（maze +3.19% 出荷済み）+ 静的 guidance を搭載した強 baseline で、GGO 実測でも
   強 baseline 比 marginal は +4.7% まで縮んだ。**(b) の現実的 EV は一桁〜低二桁%**。gate は「CI 勝ち」で
   正しいが +40% 前提の意思決定はしない（GGO_LITE_PLAN.md v2 と同じ校正）

2. **SM2 の実態を Guided-PIBT 形に再定義**: generator を causalPIBT に替えると LLLG の「windowed **探索**」
   （LaCAM 依存）はほぼ落ち、SM2 実態は「per-agent 局所参照経路 Φ + PIBT への tie-break/bonus 注入 +
   episode 境界 m≥2 refine」= Guided-PIBT 形。LLLG 適応 5 点（SM2 節）のうち **第 4 点（(loc,ori) 第 1 キー
   緩和）は不要化**、第 1・2・5 点は生存。探索層の野心は rewrite トラックへ全面移管し plan に明記（SM2 見出しの
   callout に反映済み）

3. **kill criterion を着工前 pin（過去の null との区別）**: 台帳の「LTM/dynamic-guidance 7+ A/B null」と
   「maze は travel/rotation-bound で wait remedy refuted」と (b) が違うと言える機構は
   **per-agent 短 horizon 参照経路 + 混雑/hindrance 応答 refresh**（global heat map ではない）。
   incumbent maze の残余は **rot=17.1%（wait ではない）** ⇒ (b) の勝ち筋は wait 削減でなく
   **回転・deadhead 削減**。**kill: m=2 で rot%/deadhead が log field 上で動かなければ即 kill**

4. **SM2(b) ↔ SM4 の境界を明記**: (b) の回転削減の勝ち筋は SM4 の MGGO-lite（方向+重み最適化 = 回転削減の
   実証, SM4 節）と同族に収束する。SM2(b) = **オンライン Φ**（per-tick 参照経路）、SM4 = **オフライン場**
   （静的最適化 guidance）で役割分離を plan 上に固定し二重建設を防ぐ

### 5.6 副次効果・残作業

- **SM2.5（fulfill dispatch）は (b) で安全化**: base が出荷済み planner そのものになり、lanes/DEFAULT-sched/
  fraction-cap の共存制約（SM2.5 節）がほぼ自明に満たされる（(b) の隠れた加点）
- **SM0/SM1 資産は無駄にならない**: RED テスト群 + PushIntent は lacam 実験室の計器として残置
- **要確認（着工前に閉じる）**: 5-arm は `LORR_LNS_HEUR=gp`（lane/flow 誘導側, GATE-SM1(c)）で走ったか。
  raw のみなら残余ギャップの一部が lane-blind 起因で構造税見積りがやや過大の可能性。判定（2.3x 差）を
  覆す規模ではないが要記録


---

## SM2(b) 改訂（2026-07-03 レビュー承認・修正条件 4 点反映）: Guided-PIBT 形への再定義

### 前提変更の記録（なぜ計画を改訂するか）
5-arm ablation（maze 3000t seed1）が GATE-SM1(c) の敗因前提を無効化した:
incumbent 293 / lacam 最良（h-fix+defer+stuck）129 / FWD は ori-aware h 下で有害化（129→70）。
敗因は予算・地形でなく **(loc,ori) 1-action PIBT の構造税**（回転が joint plan の 1 step を占有、
W 61.4% vs incumbent 13.5%）。SM2-on-lacam は算術的に自 gate を通れない
（129 × 文献値 1.44 ≈ 186 < 293）。→ **SM2 の土台を incumbent の cell 空間 causalPIBT に変更**。

### 修正条件の反映（レビュー本体）
- **R1（EV 校正）**: LLLG 文献値 +41-44% の baseline は vanilla PIBT。我々の incumbent は
  guide-A* + lanes + rot_rank 搭載の強 baseline ⇒ **現実的 EV = 一桁〜低二桁%**。
  gate は「CI 勝ち」のまま、+40% を前提にした意思決定をしない
- **R2（実態の再定義）**: SM2 = 「per-agent 局所参照経路 Φ + causalPIBT への注入 +
  episode 境界 m≥2 refresh」= **Guided-PIBT 形**。LLLG 適応 5 点のうち第 4 点
  （(loc,ori) 第 1 キー緩和）は不要化、第 1（shift-by-realized）・2（鮮度 m≥2）・
  5（探索/commit 分離）は生存。**windowed 探索層の野心は planner-rewrite トラックへ全面移管**
- **R3（fallback 差し替え）**: (b) 失敗時の控えは「lacam 内 SM1b 新規建設」ではなく
  「**rewrite トラックの回転ネイティブ op 生成器を小 map に dispatch できるかの評価**」
  （同一技術族の二重建設禁止。SM0/SM1 資産は lacam 実験室の計器として残置、
  4 欠陥複合 129 倍の知見は rewrite の op 設計へ直接入力）
- **R4（着工前 pin: LTM-null との区別 + kill criterion）**:
  - 区別機構 = per-agent **短 horizon・time-indexed** 参照経路 + 混雑/hindrance 応答 refresh。
    global heat map（LTM 系 7+ null）とは別仮説クラスであることを実装が保証する
    （Φ は agent 固有・episode 毎更新・soft-CT 由来 ── map 静的場を作らない）
  - **kill criterion（先に固定）**: incumbent maze の残余は rot=17.1% / wait=13.5% ⇒
    勝ち筋は wait でなく**回転・deadhead 削減**。[PHI] log fields（rot% / deadhead% / χ）で
    **m=2 にして rot% が動かなければ即 kill**
  - 記録事項: 5-arm ablation は LORR_LNS_HEUR 未指定（raw）で走行 ── 残余 2.3x の一部が
    lane-blind 起因の可能性（判定を覆す規模ではない）。SM2(b) の arm は gp/raw を pin して記録

### SM2(b) 実装仕様
**新規** `src/dp_fork/local_phi.h`（dp_fork 内、default_planner 無改変）:
- `SoftCT`: step-index（action-slot 粒度、tick でなく plan step）× cell の soft 衝突表。
  vertex+edge+goal-hold を件数で返す増分 enroll/clear（LLLG collision_table の cell 空間版）
- `build_phi(agent)`: 窓 w_Φ（default 20 step）の space-time A*。
  cost = 既存 gp_h/dist + α·χ（α default 2.0）。**flow/lanes 場は cost に合算**（lanes 資産の継承）
- `refresh(m rounds)`: episode 境界で agent 逐次 re-solve × m（default 2）
- **LLLGΠ warm-start**: 前 episode の committed plan suffix を per-agent **実進捗 index で
  shift**（delay 対応 = LLLG 読解 §3-1 の仕様）して初期 Φ に。goal 変化 agent は skip
- delay-frozen agent を CT に静的障害物として enroll（`delay_state.h` 連携、独立 arm）
**注入** `src/dp_fork/pibt.cpp`（successor sort、hindrance 保留中と同一箇所）:
- 主 arm: 第 1 キー `Ind[Φ[i].next ≠ v]`（LLLG 準拠、gp_h より上位）
- ablation arm: forward 選好と det-tie の間の第 3 キー（`LORR_PHI_KEY=first|tie`）
**hook** `src/dp_fork/planner.cpp`: guide phase 後・rollout 前に refresh(m)。
  [PHI] cadence ログ: χ 総数 / Φ 一致率 / rot% / deadhead% / warm-start 被覆率
**knobs**: `LORR_PHI=on`（default OFF）、`LORR_PHI_W`、`LORR_PHI_M`、`LORR_PHI_KEY`、
  `LORR_PHI_ALPHA`、`LORR_PHI_FROZEN=ct`。[Knobs] banner に phi= token（engagement 規律）

### RED テスト（tests/local_phi_test.cpp、着工順）
1. SoftCT: vertex/edge/goal-hold の件数、増分 enroll/clear の可逆性
2. build_phi: χ ペナルティで混雑 step を迂回する（合成 2-agent fixture）/ 決定性
3. warm-start: 実進捗 shift（delay で 3/4 step 進行の agent が正しく 3-shift）/ goal 変化 skip
4. refresh 単調性: m=2 が m=1 より χ 非増加（同 fixture）
5. 注入順序: first-key arm で Φ 一致候補が最優先 / tie arm で forward 選好が保持
6. OFF 恒等: LORR_PHI 未設定で successor 順序が現行と一致（S0a と同じ意味論 parity 基準）
7. [PHI] fields の emission gate

### GATE-SM2(b)（R1 校正済み）
- 対象: maze → rand-A（密度 ladder 400/800/1500 — 生成器は本計画と同時に建てる）→ room-A
- 判定: incumbent 比 **CI 勝ち**（一桁%でも CI が 0 を除外すれば通過）、@3000t、seeds 8→12→24
- kill: [PHI] で m=2 の rot% 応答ゼロ（R4）/ 3 map 全て CI 跨ぎ
- 副次 gate: SM2.5（fulfill）は base が出荷 planner そのものになったため共存制約はほぼ自明 ──
  SM2(b) 通過後に dense proxy 2 種で確認のみ
### SM4 との境界（二重建設防止）
- SM2(b) = **オンライン** per-agent Φ（episode 毎、time-indexed、soft-CT 応答）
- SM4 = **オフライン** map 静的な方向+重み場（MGGO-lite、回転削減の実証系譜）
- 双方 rot% を狙うが機構が直交（応答 vs 事前形成）。SM4 は SM2(b) の gate 結果を見てから